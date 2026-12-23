#include "mesh.h"
#include <stdlib.h>
#include <string.h>
#include "xsdk/gpu.h"
#define KMSH_HEADER_BYTES 12u
#define KMSH_PART_BYTES 60u
#define KMSH_VERTEX_BYTES 32u
static uint16_t u16le(const uint8_t*p){return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}
static uint32_t u32le(const uint8_t*p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static float f32le(const uint8_t*p){union{uint32_t u;float f;}v;v.u=u32le(p);return v.f;}
static void gpu_write(volatile uint32_t*m,const void*src,uint32_t bytes){
    const uint8_t*p=(const uint8_t*)src;
    for(uint32_t i=0;i<bytes/4u;i++){uint32_t word;memcpy(&word,p+i*4u,4);m[i]=word;}
    xsdk_gpu_invalidate(xsdk_gpu_address(m),bytes);
}
bool kix_gpu_mesh_create(KixGpuMesh*m,const KixMeshVertex*v,uint32_t vc,const uint16_t*ix,uint32_t ic){
    if(!m||!v||!ix||!vc||!ic||ic>65535u)return false;
    memset(m,0,sizeof(*m));m->vertex_count=vc;m->index_count=ic;
    m->vertex_bytes=vc*(uint32_t)sizeof(KixMeshVertex);m->index_bytes=(ic*2u+3u)&~3u;
    m->vertex_memory=xsdk_gpu_alloc(m->vertex_bytes);m->index_memory=xsdk_gpu_alloc(m->index_bytes);
    if(!m->vertex_memory||!m->index_memory){kix_gpu_mesh_destroy(m);return false;}
    uint8_t*p=(uint8_t*)calloc(1,m->index_bytes);if(!p){kix_gpu_mesh_destroy(m);return false;}
    memcpy(p,ix,ic*2u);gpu_write(m->vertex_memory,v,m->vertex_bytes);gpu_write(m->index_memory,p,m->index_bytes);free(p);return true;
}
void kix_gpu_mesh_destroy(KixGpuMesh*m){if(!m)return;if(m->index_memory)xsdk_gpu_free(m->index_memory);if(m->vertex_memory)xsdk_gpu_free(m->vertex_memory);memset(m,0,sizeof(*m));}
void kix_gpu_mesh_draw(const KixGpuMesh*m){
    if(!m||!m->vertex_memory||!m->index_memory||!m->index_count)return;
    xsdk_gpu_set_vertices(0,xsdk_gpu_address(m->vertex_memory),m->vertex_bytes);
    xsdk_gpu_draw_indexed(XSDK_PRIMITIVE_TRIANGLE_LIST,xsdk_gpu_address(m->index_memory),m->index_count,false);
}
bool kix_model_load_kmesh(KixGpuModel*model,const uint8_t*data,size_t size){
    if (!model || !data || size < KMSH_HEADER_BYTES) return false;
    memset(model, 0, sizeof(*model));
    if(memcmp(data,"KMSH",4)||u16le(data+4)!=1)return false;
    uint16_t count=u16le(data+6);uint32_t table=u32le(data+8);
    if(!count||count>KIX_MODEL_MAX_PARTS||table>size||(size_t)count*KMSH_PART_BYTES>size-table)return false;
    for(uint32_t i=0;i<count;i++){
        const uint8_t*h=data+table+i*KMSH_PART_BYTES;
        uint32_t mat=u32le(h+16),vc=u32le(h+20),ic=u32le(h+24),vo=u32le(h+28),io=u32le(h+32),vb=u32le(h+36),ib=u32le(h+40);
        if(!vc||!ic||ic>65535u||vb!=vc*KMSH_VERTEX_BYTES||ib!=ic*2u||vo>size||vb>size-vo||io>size||ib>size-io)goto fail;
        KixMeshVertex*v=(KixMeshVertex*)malloc(vc*sizeof(*v));uint16_t*ix=(uint16_t*)malloc(ic*sizeof(*ix));
        if(!v||!ix){free(v);free(ix);goto fail;}
        for(uint32_t j=0;j<vc;j++){const uint8_t*p=data+vo+j*KMSH_VERTEX_BYTES;float a[8];for(uint32_t k=0;k<8;k++)a[k]=f32le(p+k*4u);
            memcpy(v[j].position,a,12);memcpy(v[j].normal,a+3,12);memcpy(v[j].uv,a+6,8);}
        for(uint32_t j=0;j<ic;j++)ix[j]=u16le(data+io+j*2u);
        KixGpuMesh*part=&model->parts[i];if(!kix_gpu_mesh_create(part,v,vc,ix,ic)){free(v);free(ix);goto fail;}
        memcpy(part->name,h,16);part->material_id=mat;part->pivot[0]=f32le(h+48);part->pivot[1]=f32le(h+52);part->pivot[2]=f32le(h+56);
        free(v);free(ix);model->part_count++;
    }return true;
fail:kix_model_destroy(model);return false;
}
void kix_model_destroy(KixGpuModel*m){if(!m)return;for(uint32_t i=0;i<m->part_count;i++)kix_gpu_mesh_destroy(&m->parts[i]);memset(m,0,sizeof(*m));}
