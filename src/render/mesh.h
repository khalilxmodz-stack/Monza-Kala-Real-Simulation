#ifndef MONZA_RENDER_MESH_H
#define MONZA_RENDER_MESH_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
typedef struct { float position[3]; float normal[3]; float uv[2]; } KixMeshVertex;
typedef struct {
    char name[16]; uint32_t material_id,vertex_count,index_count,vertex_bytes,index_bytes;
    float pivot[3]; volatile uint32_t *vertex_memory,*index_memory;
} KixGpuMesh;
#define KIX_MODEL_MAX_PARTS 12
typedef struct { KixGpuMesh parts[KIX_MODEL_MAX_PARTS]; uint32_t part_count; } KixGpuModel;
bool kix_gpu_mesh_create(KixGpuMesh*,const KixMeshVertex*,uint32_t,const uint16_t*,uint32_t);
void kix_gpu_mesh_destroy(KixGpuMesh*);
void kix_gpu_mesh_draw(const KixGpuMesh*);
bool kix_model_load_kmesh(KixGpuModel*,const uint8_t*,size_t);
void kix_model_destroy(KixGpuModel*);
#endif
