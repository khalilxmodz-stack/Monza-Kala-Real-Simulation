#include "track.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>
#define PI 3.14159265358979323846f
#define RX 66.0f
#define RZ 44.0f
#define HALF_WIDTH 5.0f
#define GROUND_Y (-0.35f)
static void setv(KixMeshVertex*v,float x,float y,float z,float u,float t){
    v->position[0]=x;v->position[1]=y;v->position[2]=z;
    v->normal[0]=0;v->normal[1]=1;v->normal[2]=0;v->uv[0]=u;v->uv[1]=t;
}
void monza_track_build(MonzaTrack*t){
    if (!t) return;
    memset(t, 0, sizeof(*t));
    for(uint32_t i=0;i<MONZA_TRACK_SEGMENTS;i++){
        float a=2*PI*(float)i/(float)MONZA_TRACK_SEGMENTS,cx=RX*cosf(a),cz=RZ*sinf(a);
        float nx=cosf(a)/RX,nz=sinf(a)/RZ,l=sqrtf(nx*nx+nz*nz);nx/=l;nz/=l;
        float y=0.10f*sinf(a*3.0f);
        setv(&t->road_vertices[i*2],cx+nx*HALF_WIDTH,y,cz+nz*HALF_WIDTH,(float)i/MONZA_TRACK_SEGMENTS,0);
        setv(&t->road_vertices[i*2+1],cx-nx*HALF_WIDTH,y,cz-nz*HALF_WIDTH,(float)i/MONZA_TRACK_SEGMENTS,1);
        uint16_t base=(uint16_t)(i*2),next=(uint16_t)(((i+1)%MONZA_TRACK_SEGMENTS)*2);
        uint16_t q[6]={base,(uint16_t)(base+1),next,next,(uint16_t)(base+1),(uint16_t)(next+1)};
        memcpy(&t->road_indices[i*6],q,sizeof(q));
    }
    setv(&t->ground_vertices[0],-120,GROUND_Y,-90,0,0);
    setv(&t->ground_vertices[1],-120,GROUND_Y,90,0,1);
    setv(&t->ground_vertices[2],120,GROUND_Y,-90,1,0);
    setv(&t->ground_vertices[3],120,GROUND_Y,90,1,1);
    const uint16_t g[6]={0,1,2,1,3,2};memcpy(t->ground_indices,g,sizeof(g));
}
static bool hit_triangle(float x,float z,const KixMeshVertex*a,const KixMeshVertex*b,const KixMeshVertex*c,float*h){
    float den=(b->position[2]-c->position[2])*(a->position[0]-c->position[0])+
        (c->position[0]-b->position[0])*(a->position[2]-c->position[2]);
    if(fabsf(den)<1e-6f)return false;
    float u=((b->position[2]-c->position[2])*(x-c->position[0])+(c->position[0]-b->position[0])*(z-c->position[2]))/den;
    float v=((c->position[2]-a->position[2])*(x-c->position[0])+(a->position[0]-c->position[0])*(z-c->position[2]))/den;
    float w=1-u-v;if(u<-1e-5f||v<-1e-5f||w<-1e-5f)return false;
    *h=u*a->position[1]+v*b->position[1]+w*c->position[1];return true;
}
static bool mesh_height(float x,float z,const KixMeshVertex*v,const uint16_t*ix,uint32_t count,float*h){
    bool found=false;for(uint32_t i=0;i+2<count;i+=3){float y;
        if(hit_triangle(x,z,&v[ix[i]],&v[ix[i+1]],&v[ix[i+2]],&y)){if(!found||y>*h)*h=y;found=true;}}
    return found;
}
float monza_track_height_at(float x,float z,void*user){
    const MonzaTrack*t=(const MonzaTrack*)user;if(!t)return GROUND_Y;float h=-100;
    bool ground=mesh_height(x,z,t->ground_vertices,t->ground_indices,6,&h);
    bool road=mesh_height(x,z,t->road_vertices,t->road_indices,MONZA_TRACK_SEGMENTS*6,&h);
    return (ground||road)?h:-2.0f;
}
