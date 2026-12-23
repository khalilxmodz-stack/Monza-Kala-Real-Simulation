#include "physics/track.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "map_collision.h"

#define MONZA_NO_SURFACE (-900.0f)

static float height_sample(uint32_t x, uint32_t z)
{
    return monza_map_height_samples[z * MONZA_MAP_GRID_W + x];
}

void monza_track_build(MonzaTrack *track)
{
    if (track == NULL) {
        return;
    }
    track->origin_x = MONZA_MAP_ORIGIN_X;
    track->origin_z = MONZA_MAP_ORIGIN_Z;
    track->cell_x = MONZA_MAP_CELL_X;
    track->cell_z = MONZA_MAP_CELL_Z;
    track->min_x = track->origin_x;
    track->min_z = track->origin_z;
    track->max_x = track->origin_x + track->cell_x * (float)(MONZA_MAP_GRID_W - 1u);
    track->max_z = track->origin_z + track->cell_z * (float)(MONZA_MAP_GRID_H - 1u);
}

float monza_track_height_at(float world_x, float world_z, void *user)
{
    const MonzaTrack *track = (const MonzaTrack *)user;
    if (track == NULL || !isfinite(world_x) || !isfinite(world_z)
        || world_x < track->min_x || world_x > track->max_x
        || world_z < track->min_z || world_z > track->max_z) {
        return -2.0f;
    }

    const float grid_x = (world_x - track->origin_x) / track->cell_x;
    const float grid_z = (world_z - track->origin_z) / track->cell_z;
    const uint32_t x0 = (uint32_t)floorf(grid_x);
    const uint32_t z0 = (uint32_t)floorf(grid_z);
    const uint32_t x1 = x0 + 1u < MONZA_MAP_GRID_W ? x0 + 1u : x0;
    const uint32_t z1 = z0 + 1u < MONZA_MAP_GRID_H ? z0 + 1u : z0;
    const float tx = grid_x - (float)x0;
    const float tz = grid_z - (float)z0;
    const float samples[4] = {
        height_sample(x0, z0), height_sample(x1, z0),
        height_sample(x0, z1), height_sample(x1, z1)
    };
    const float weights[4] = {
        (1.0f - tx) * (1.0f - tz), tx * (1.0f - tz),
        (1.0f - tx) * tz, tx * tz
    };

    float weighted_height = 0.0f;
    float total_weight = 0.0f;
    for (uint32_t i = 0; i < 4u; ++i) {
        if (samples[i] > MONZA_NO_SURFACE) {
            weighted_height += samples[i] * weights[i];
            total_weight += weights[i];
        }
    }
    if (total_weight > 1e-5f) {
        return weighted_height / total_weight;
    }

    /* A small nearest-cell fallback avoids suspension popping at scanned-mesh holes. */
    float nearest_height = MONZA_NO_SURFACE;
    float nearest_distance = 1000000.0f;
    const int32_t base_x = (int32_t)lroundf(grid_x);
    const int32_t base_z = (int32_t)lroundf(grid_z);
    for (int32_t radius = 1; radius <= 3; ++radius) {
        for (int32_t dz = -radius; dz <= radius; ++dz) {
            for (int32_t dx = -radius; dx <= radius; ++dx) {
                const int32_t sx = base_x + dx;
                const int32_t sz = base_z + dz;
                if (sx < 0 || sz < 0 || sx >= (int32_t)MONZA_MAP_GRID_W
                    || sz >= (int32_t)MONZA_MAP_GRID_H) {
                    continue;
                }
                const float sample = height_sample((uint32_t)sx, (uint32_t)sz);
                if (sample <= MONZA_NO_SURFACE) {
                    continue;
                }
                const float distance = (float)(dx * dx + dz * dz);
                if (distance < nearest_distance) {
                    nearest_distance = distance;
                    nearest_height = sample;
                }
            }
        }
        if (nearest_height > MONZA_NO_SURFACE) {
            return nearest_height;
        }
    }
    return -2.0f;
}

bool monza_track_spawn(const MonzaTrack *track, float *world_x, float *world_z)
{
    if (track == NULL || world_x == NULL || world_z == NULL) {
        return false;
    }
    const int32_t center_x = (int32_t)(MONZA_MAP_GRID_W / 2u);
    const int32_t center_z = (int32_t)(MONZA_MAP_GRID_H / 2u);
    float best_distance = 1000000.0f;
    int32_t best_x = -1;
    int32_t best_z = -1;
    for (uint32_t z = 0; z < MONZA_MAP_GRID_H; ++z) {
        for (uint32_t x = 0; x < MONZA_MAP_GRID_W; ++x) {
            if (height_sample(x, z) <= MONZA_NO_SURFACE) {
                continue;
            }
            const float dx = (float)((int32_t)x - center_x);
            const float dz = (float)((int32_t)z - center_z);
            const float distance = dx * dx + dz * dz;
            if (distance < best_distance) {
                best_distance = distance;
                best_x = (int32_t)x;
                best_z = (int32_t)z;
            }
        }
    }
    if (best_x < 0) {
        return false;
    }
    *world_x = track->origin_x + track->cell_x * (float)best_x;
    *world_z = track->origin_z + track->cell_z * (float)best_z;
    return true;
}

static bool sweep_plane(
    float from_value,
    float to_value,
    float safe_boundary,
    float normal_sign,
    float *fraction,
    float *penetration)
{
    const float from_distance = (from_value - safe_boundary) * normal_sign;
    const float to_distance = (to_value - safe_boundary) * normal_sign;
    if (from_distance <= 0.0f) {
        *fraction = 0.0f;
        *penetration = -from_distance;
        return true;
    }
    if (to_distance <= 0.0f && to_distance < from_distance) {
        *fraction = from_distance / (from_distance - to_distance);
        *penetration = 0.0f;
        return true;
    }
    return false;
}

bool monza_track_sweep_sphere(
    float from_x, float from_z,
    float to_x, float to_z,
    float center_y, float radius,
    void *user,
    float *hit_fraction, float *normal_x, float *normal_z,
    float *penetration_m)
{
    (void)center_y;
    const MonzaTrack *track = (const MonzaTrack *)user;
    if (track == NULL || hit_fraction == NULL || normal_x == NULL
        || normal_z == NULL || penetration_m == NULL || radius <= 0.0f) {
        return false;
    }

    const float limits[4] = {
        track->min_x + radius, track->max_x - radius,
        track->min_z + radius, track->max_z - radius
    };
    const float start[4] = { from_x, from_x, from_z, from_z };
    const float end[4] = { to_x, to_x, to_z, to_z };
    const float signs[4] = { 1.0f, -1.0f, 1.0f, -1.0f };
    const float nx[4] = { 1.0f, -1.0f, 0.0f, 0.0f };
    const float nz[4] = { 0.0f, 0.0f, 1.0f, -1.0f };
    bool collided = false;
    float earliest = 1.0f;
    float best_penetration = 0.0f;
    float best_nx = 0.0f;
    float best_nz = 0.0f;

    for (uint32_t plane = 0; plane < 4u; ++plane) {
        float fraction = 1.0f;
        float penetration = 0.0f;
        if (sweep_plane(start[plane], end[plane], limits[plane],
                        signs[plane], &fraction, &penetration)
            && fraction <= earliest) {
            collided = true;
            earliest = fraction;
            best_penetration = penetration;
            best_nx = nx[plane];
            best_nz = nz[plane];
        }
    }

    if (!collided) {
        return false;
    }
    *hit_fraction = earliest;
    *normal_x = best_nx;
    *normal_z = best_nz;
    *penetration_m = best_penetration;
    return true;
}
