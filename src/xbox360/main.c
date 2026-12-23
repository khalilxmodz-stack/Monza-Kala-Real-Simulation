#include "monza/vehicle.h"
#include "physics/track.h"
#include "render/mesh.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "bmw_e30_asset.h"
#include "monza_kala_shaders.h"
#include "xsdk/gpu.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/present.h"
#include "xsdk/shader.h"
#include "xsdk/splash.h"
#include "xsdk/text.h"

enum { BUFFERS=2, SWAP_INTERVAL=1, FRAME_TIMEOUT_MS=5000, CLEAR_ARGB=0xFF101820 };
typedef struct { float m[16]; } Mat4;
typedef struct {
    XsdkShader vertex,pixel;
    XsdkDepthStencilState depth;
    XsdkRasterState raster;
    KixGpuModel car;
    KixGpuMesh road,ground;
} Renderer;
static const XsdkVertexElement layout[]={
    {.usage=XSDK_USAGE_POSITION,.format=XSDK_VERTEX_FLOAT3,.offset_bytes=0},
    {.usage=XSDK_USAGE_NORMAL,.format=XSDK_VERTEX_FLOAT3,.offset_bytes=12},
};
static float clampf0(float x,float lo,float hi){return x<lo?lo:x>hi?hi:x;}
static float stick(int16_t x){int n=x<0?-(int)x:(int)x;return n<6500?0:clampf0((float)x/32768,-1,1);}
static void read_pad(KixVehicleInput*c,bool*quit){
    INPUT_STATE p={0};if(XamInputGetState(0,0,&p)!=ERROR_SUCCESS)return;
    c->steering=stick(p.gamepad.thumb_lx);c->throttle=(float)p.gamepad.right_trigger/255;
    c->brake=(float)p.gamepad.left_trigger/255;c->handbrake=(p.gamepad.buttons&INPUT_GAMEPAD_A)?1:0;
    if(p.gamepad.buttons&INPUT_GAMEPAD_BACK)*quit=true;
}
static Mat4 mul(const Mat4*a,const Mat4*b){
    Mat4 r;for(uint32_t c=0;c<4;c++)for(uint32_t row=0;row<4;row++){
        float v=0;for(uint32_t k=0;k<4;k++)v+=a->m[k*4+row]*b->m[c*4+k];r.m[c*4+row]=v;}return r;
}
static Mat4 transform(float x,float y,float z,float yaw){
    float c=cosf(yaw),s=sinf(yaw);
    Mat4 r={{c,0,-s,0,0,1,0,0,s,0,c,0,x,y,z,1}};return r;
}
static Mat4 rotate_x(float a){float c=cosf(a),s=sinf(a);Mat4 r={{1,0,0,0,0,c,s,0,0,-s,c,0,0,0,0,1}};return r;}
static float dot3(const float*a,const float*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static void cross3(const float*a,const float*b,float*r){r[0]=a[1]*b[2]-a[2]*b[1];r[1]=a[2]*b[0]-a[0]*b[2];r[2]=a[0]*b[1]-a[1]*b[0];}
static void norm3(float*v){float l=sqrtf(dot3(v,v));if(l>1e-5f)for(int i=0;i<3;i++)v[i]/=l;}
static Mat4 look_at(float ex,float ey,float ez,float tx,float ty,float tz){
    float eye[3]={ex,ey,ez},f[3]={tx-ex,ty-ey,tz-ez},up0[3]={0,1,0},side[3],up[3];
    norm3(f);cross3(up0,f,side);norm3(side);cross3(f,side,up);
    Mat4 r={{side[0],up[0],-f[0],0,side[1],up[1],-f[1],0,side[2],up[2],-f[2],0,
        -dot3(side,eye),-dot3(up,eye),dot3(f,eye),1}};return r;
}
static Mat4 projection(float aspect){
    float f=1.0f/tanf(.92f*.5f),near=.15f,far=280.0f,z=far/(near-far);
    Mat4 r={{f/aspect,0,0,0,0,f,0,0,0,0,z,-1,0,0,near*z,0}};return r;
}
static Mat4 chase_camera(const KixVehicleState*c,uint32_t w,uint32_t h){
    float s=sinf(c->yaw_rad),co=cosf(c->yaw_rad);
    Mat4 view=look_at(c->x_m-s*8.2f,c->body_height_m+2.85f,c->z_m-co*8.2f,
        c->x_m+s*1.3f,c->body_height_m-.10f,c->z_m+co*1.3f);
    Mat4 proj=projection((float)w/(float)h);return mul(&proj,&view);
}
static void draw_mesh(const KixGpuMesh*m,const Mat4*vp,const Mat4*model,const float tint[4]){
    Mat4 mvp=mul(vp,model);float constants[36];
    memcpy(constants,mvp.m,64);memcpy(constants+16,model->m,64);memcpy(constants+32,tint,16);
    xsdk_gpu_set_vertex_constants(CAR_VERT_PUSH,constants,CAR_VERT_PUSH_REGISTERS);kix_gpu_mesh_draw(m);
}
static void draw_car(const Renderer*r,const KixVehicleState*c,const KixVehicleConfig*cfg,const Mat4*vp){
    Mat4 body=transform(c->x_m,c->body_height_m-.82f,c->z_m,c->yaw_rad);
    static const float body_tint[4]={.86f,.89f,.94f,1},glass_tint[4]={.12f,.20f,.25f,1},tire_tint[4]={.045f,.05f,.055f,1};
    for(uint32_t i=0;i<r->car.part_count;i++){
        const KixGpuMesh*p=&r->car.parts[i];
        if(!strncmp(p->name,"Wheel_",6)){
            uint32_t wi=0;if(!strncmp(p->name,"Wheel_FR",8))wi=1;else if(!strncmp(p->name,"Wheel_RL",8))wi=2;else if(!strncmp(p->name,"Wheel_RR",8))wi=3;
            float cs=cosf(c->yaw_rad),sn=sinf(c->yaw_rad),lx=p->pivot[0],lz=p->pivot[2];
            float wx=c->x_m+lx*cs+lz*sn,wz=c->z_m-lx*sn+lz*cs;
            float wy=c->wheels[wi].ground_height_m+cfg->tire_radius_m;
            float steer=wi<2?c->wheels[wi].steer_angle_rad:0;
            Mat4 wheel=transform(wx,wy,wz,c->yaw_rad+steer),spin=rotate_x(c->wheels[wi].rotation_rad);
            wheel=mul(&wheel,&spin);draw_mesh(p,vp,&wheel,tire_tint);
        }else{
            const float*tint=!strncmp(p->name,"Glass",5)?glass_tint:body_tint;
            draw_mesh(p,vp,&body,tint);
        }
    }
}
static void hud_text(char*out,size_t cap,const KixVehicleState*c,const KixVehicleInput*i){
    (void)snprintf(out,cap,"MONZA KALA / BMW E30 1985\nSPEED %5.1f KM/H   GEAR %d   RPM %.0f\nTHROTTLE %3.0f%%  BRAKE %3.0f%%  HANDBRAKE %s\nLEFT STICK: STEER  RT: ACCEL  LT: BRAKE  A: HANDBRAKE  BACK: EXIT",
        (double)c->speed_kmh,c->gear,(double)c->engine_rpm,(double)(i->throttle*100),(double)(i->brake*100),i->handbrake>.5f?"ON":"OFF");
}
static bool renderer_init(Renderer*r,const MonzaTrack*t){
    memset(r,0,sizeof(*r));NTSTATUS st=xsdk_shader_load(&r->vertex,car_vert.container,car_vert.container_bytes);
    if(NT_SUCCESS(st))st=xsdk_shader_load(&r->pixel,car_frag.container,car_frag.container_bytes);
    if(NT_SUCCESS(st))st=xsdk_shader_set_vertex_layout(&r->vertex,layout,2,(const uint32_t[]){sizeof(KixMeshVertex)});
    if(!NT_SUCCESS(st)){xsdk_log_write("monza: shader init failed 0x%08X",(unsigned)st);return false;}
    const XsdkDepthStencil d={.depth_test=true,.depth_write=true,.depth_compare=XSDK_COMPARE_LESS_EQUAL};
    xsdk_gpu_depth_stencil_state(&r->depth,&d);
    const XsdkRaster rs={.cull=XSDK_CULL_NONE,.fill=XSDK_FILL_SOLID};xsdk_gpu_raster_state(&r->raster,&rs);
    if(!kix_model_load_kmesh(&r->car,monza_bmw_e30_kmesh,monza_bmw_e30_kmesh_size))return false;
    if(!kix_gpu_mesh_create(&r->road,t->road_vertices,MONZA_TRACK_SEGMENTS*2,t->road_indices,MONZA_TRACK_SEGMENTS*6))return false;
    if(!kix_gpu_mesh_create(&r->ground,t->ground_vertices,4,t->ground_indices,6))return false;
    xsdk_built_shader_set_literals(&car_vert);xsdk_built_shader_set_literals(&car_frag);return true;
}
static void renderer_free(Renderer*r){
    kix_gpu_mesh_destroy(&r->ground);kix_gpu_mesh_destroy(&r->road);kix_model_destroy(&r->car);
    xsdk_shader_free(&r->pixel);xsdk_shader_free(&r->vertex);
}
int main(void){
    KixVehicleConfig cfg;KixVehicleState car;KixVehicleInput input={0};MonzaTrack track;Renderer renderer;
    bool quit=false,gpu=false,text=false,present=false;uint32_t width=0,height=0,frames=0;char hud[320];
    kix_vehicle_default_config(&cfg);kix_vehicle_reset(&car,&cfg);car.x_m=66;car.z_m=0;
    monza_track_build(&track);xsdk_log_write("monza: booting 3D BMW E30 track prototype");
    NTSTATUS st=xsdk_splash_show(900);if(!NT_SUCCESS(st))xsdk_log_write("monza: splash unavailable");
    st=xsdk_gpu_open();if(!NT_SUCCESS(st))return 1;gpu=true;
    if(!renderer_init(&renderer,&track))goto done;
    st=xsdk_text_open();if(!NT_SUCCESS(st))goto done;text=true;
    st=xsdk_present_open(XSDK_DISPLAY_720P,BUFFERS,SWAP_INTERVAL,&width,&height);if(!NT_SUCCESS(st))goto done;present=true;
    xsdk_log_write("monza: display %ux%u; model parts %u",(unsigned)width,(unsigned)height,(unsigned)renderer.car.part_count);
    while(!quit){
        read_pad(&input,&quit);if(quit)break;
        kix_vehicle_step(&car,&cfg,&input,1.0f/60.0f,monza_track_height_at,&track);
        uint32_t address=0;st=xsdk_present_begin(&address,FRAME_TIMEOUT_MS);if(!NT_SUCCESS(st))break;
        Mat4 vp=chase_camera(&car,width,height);
        static const Mat4 world={{1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1}};
        static const float grass[4]={.11f,.28f,.15f,1},road[4]={.16f,.17f,.19f,1};
        xsdk_gpu_set_target(width,height);xsdk_gpu_set_depth_stencil(&renderer.depth);
        xsdk_gpu_set_raster(&renderer.raster);xsdk_gpu_set_shaders(&renderer.vertex,&renderer.pixel);
        xsdk_built_shader_set_literals(&car_vert);xsdk_built_shader_set_literals(&car_frag);
        draw_mesh(&renderer.ground,&vp,&world,grass);draw_mesh(&renderer.road,&vp,&world,road);
        draw_car(&renderer,&car,&cfg,&vp);hud_text(hud,sizeof(hud),&car,&input);
        xsdk_text_draw(22,20,1,0xFFF0F3F7,hud);xsdk_gpu_resolve(address,width,height,CLEAR_ARGB);xsdk_present_end();
        if(++frames%600u==0)xsdk_log_write("monza: %u frames %.1f km/h gear %d",(unsigned)frames,(double)car.speed_kmh,car.gear);
    }
done:
    if(present)xsdk_present_close();if(text)xsdk_text_close();
    if(gpu){renderer_free(&renderer);st=xsdk_gpu_close();if(!NT_SUCCESS(st))xsdk_log_write("monza: gpu close failed");}
    xsdk_log_write("monza: exit after %u frames",(unsigned)frames);return 0;
}
