#include "physics/track.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failures;
static int checks;

static void check(const char *name, int ok)
{
    ++checks;
    printf("%s: %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}

int main(void)
{
    MonzaTrack track;
    monza_track_build(&track);

    float spawn_x = 0.0f;
    float spawn_z = 0.0f;
    const bool has_spawn = monza_track_spawn(&track, &spawn_x, &spawn_z);
    const float spawn_height = has_spawn
        ? monza_track_height_at(spawn_x, spawn_z, &track) : -2.0f;
    const float outside = monza_track_height_at(
        track.max_x + 8.0f, spawn_z, &track);

    check("new Ahvenisto map builds a valid collision grid", track.cell_x > 0.0f
        && track.cell_z > 0.0f && track.max_x > track.min_x
        && track.max_z > track.min_z);
    check("map provides a valid vehicle spawn location",
        has_spawn && isfinite(spawn_x) && isfinite(spawn_z));
    check("heightfield returns finite terrain height at spawn",
        has_spawn && isfinite(spawn_height) && spawn_height > -1.0f);
    check("outside the scanned terrain returns no invented floor", outside < -1.0f);

    float hit = 1.0f;
    float nx = 0.0f;
    float nz = 0.0f;
    float penetration = 0.0f;
    const float wall = track.max_x - 0.92f;
    const bool wall_hit = monza_track_sweep_sphere(
        wall - 1.0f, spawn_z, wall + 2.0f, spawn_z,
        spawn_height + 0.82f, 0.92f, &track,
        &hit, &nx, &nz, &penetration);
    check("swept chassis sphere stops at the map boundary",
        wall_hit && hit > 0.0f && hit < 1.0f && nx < -0.9f
            && fabsf(nz) < 0.1f && penetration < 0.001f);

    hit = 1.0f;
    nx = 0.0f;
    nz = 0.0f;
    penetration = 0.0f;
    const bool safe_path = monza_track_sweep_sphere(
        spawn_x, spawn_z, spawn_x + 1.0f, spawn_z + 0.5f,
        spawn_height + 0.82f, 0.72f, &track,
        &hit, &nx, &nz, &penetration);
    check("normal movement inside the track is not blocked", !safe_path);

    printf("track checks: %d passed, %d failed\n", checks - failures, failures);
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
