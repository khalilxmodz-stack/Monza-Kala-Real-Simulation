#ifndef MONZA_PHYSICS_TRACK_H
#define MONZA_PHYSICS_TRACK_H

#include <stdbool.h>

typedef struct {
    float origin_x;
    float origin_z;
    float cell_x;
    float cell_z;
    float min_x;
    float max_x;
    float min_z;
    float max_z;
} MonzaTrack;

void monza_track_build(MonzaTrack *track);
float monza_track_height_at(float world_x, float world_z, void *user);
bool monza_track_spawn(const MonzaTrack *track, float *world_x, float *world_z);
bool monza_track_sweep_sphere(
    float from_x, float from_z,
    float to_x, float to_z,
    float center_y, float radius,
    void *user,
    float *hit_fraction, float *normal_x, float *normal_z,
    float *penetration_m);

#endif
