#ifndef MONZA_PHYSICS_TRACK_H
#define MONZA_PHYSICS_TRACK_H
#include "render/mesh.h"
#define MONZA_TRACK_SEGMENTS 96u
typedef struct {
    KixMeshVertex road_vertices[MONZA_TRACK_SEGMENTS*2u];
    uint16_t road_indices[MONZA_TRACK_SEGMENTS*6u];
    KixMeshVertex ground_vertices[4];
    uint16_t ground_indices[6];
} MonzaTrack;
void monza_track_build(MonzaTrack*);
float monza_track_height_at(float world_x,float world_z,void*user);
#endif
