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
    if (!ok)
        ++failures;
}

int main(void)
{
    MonzaTrack track;
    monza_track_build(&track);

    const float road = monza_track_height_at(66.0f, 0.0f, &track);
    const float inside = monza_track_height_at(0.0f, 0.0f, &track);
    const float grass = monza_track_height_at(80.0f, 0.0f, &track);
    const float outside = monza_track_height_at(180.0f, 0.0f, &track);

    check(
        "96 road segments form a closed indexed mesh",
        track.road_indices[MONZA_TRACK_SEGMENTS * 6u - 1u] < MONZA_TRACK_SEGMENTS * 2u);
    check(
        "triangle query hits road surface",
        isfinite(road) && road > -0.05f && road < 0.15f);
    check("triangle query hits infield ground", fabsf(inside + 0.35f) < 0.001f);
    check("triangle query hits grass outside asphalt", fabsf(grass + 0.35f) < 0.001f);
    check("outside the ground mesh returns no invented floor", outside < -1.0f);
    check(
        "outer and inner safety rails are built from 384 collision triangles",
        track.barrier_triangle_count == MONZA_TRACK_COLLISION_TRIANGLES);

    float hit = 1.0f;
    float nx = 0.0f;
    float nz = 0.0f;
    float penetration = 0.0f;
    const bool wall_hit = monza_track_sweep_sphere(
        66.0f, 0.0f, 82.0f, 0.0f, 0.82f, 0.92f,
        &track, &hit, &nx, &nz, &penetration);
    printf("DEBUG wall=%d t=%.4f n=(%.4f,%.4f) pen=%.4f tri0 a=(%.3f,%.3f,%.3f) b=(%.3f,%.3f,%.3f) n=(%.3f,%.3f)\\n",
        wall_hit, hit, nx, nz, penetration,
        track.barriers[0].a[0], track.barriers[0].a[1], track.barriers[0].a[2],
        track.barriers[0].b[0], track.barriers[0].b[1], track.barriers[0].b[2],
        track.barriers[0].normal[0], track.barriers[0].normal[2]);
    check(
        "swept sphere detects a wall crossing at high speed",
        wall_hit && hit > 0.0f && hit < 1.0f && nx < -0.8f && fabsf(nz) < 0.2f);
    check(
        "swept wall collision does not report penetration from a safe starting point",
        wall_hit && penetration < 0.001f);

    hit = 1.0f;
    nx = 0.0f;
    nz = 0.0f;
    penetration = 0.0f;
    const bool clear_path = monza_track_sweep_sphere(
        66.0f, 0.0f, 66.0f, 3.0f, 0.82f, 0.92f,
        &track, &hit, &nx, &nz, &penetration);
    printf("DEBUG clear=%d t=%.4f n=(%.4f,%.4f)\\n", clear_path, hit, nx, nz);
    check("normal driving inside the lane does not hit a rail", !clear_path);

    printf("track checks: %d passed, %d failed\n", checks - failures, failures);
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
