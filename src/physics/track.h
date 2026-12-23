#ifndef MONZA_PHYSICS_TRACK_H
#define MONZA_PHYSICS_TRACK_H

#include "render/mesh.h"
#include <stdbool.h>

#define MONZA_TRACK_SEGMENTS 96u
#define MONZA_TRACK_COLLISION_TRIANGLES (MONZA_TRACK_SEGMENTS * 4u)

typedef struct {
    float a[3];
    float b[3];
    float c[3];
    float normal[3];
} MonzaCollisionTriangle;

typedef struct {
    KixMeshVertex road_vertices[MONZA_TRACK_SEGMENTS * 2u];
    uint16_t road_indices[MONZA_TRACK_SEGMENTS * 6u];
    KixMeshVertex ground_vertices[4];
    uint16_t ground_indices[6];
    MonzaCollisionTriangle barriers[MONZA_TRACK_COLLISION_TRIANGLES];
    uint32_t barrier_triangle_count;
} MonzaTrack;

void monza_track_build(MonzaTrack *track);
float monza_track_height_at(float world_x, float world_z, void *user);
bool monza_track_sweep_sphere(
    float from_x, float from_z,
    float to_x, float to_z,
    float center_y, float radius,
    void *user,
    float *hit_fraction, float *normal_x, float *normal_z,
    float *penetration_m);

#endif
