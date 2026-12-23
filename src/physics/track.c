#include "track.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#define PI 3.14159265358979323846f
#define RX 66.0f
#define RZ 44.0f
#define HALF_WIDTH 5.0f
#define GROUND_Y (-0.35f)
#define WALL_TOP_Y 1.45f

static void setv(
    KixMeshVertex *vertex,
    float x, float y, float z,
    float u, float v)
{
    vertex->position[0] = x;
    vertex->position[1] = y;
    vertex->position[2] = z;
    vertex->normal[0] = 0.0f;
    vertex->normal[1] = 1.0f;
    vertex->normal[2] = 0.0f;
    vertex->uv[0] = u;
    vertex->uv[1] = v;
}

static void add_barrier_quad(
    MonzaTrack *track,
    const KixMeshVertex *edge_a,
    const KixMeshVertex *edge_b,
    float center_x,
    float center_z)
{
    if (track->barrier_triangle_count + 2u > MONZA_TRACK_COLLISION_TRIANGLES)
        return;

    const float edge_x = edge_b->position[0] - edge_a->position[0];
    const float edge_z = edge_b->position[2] - edge_a->position[2];
    const float edge_length = sqrtf(edge_x * edge_x + edge_z * edge_z);
    if (edge_length < 0.0001f)
        return;

    /* The wall normal is perpendicular to its real triangle edge, then oriented inward. */
    float normal_x = edge_z / edge_length;
    float normal_z = -edge_x / edge_length;
    const float toward_center_x = center_x - edge_a->position[0];
    const float toward_center_z = center_z - edge_a->position[2];
    if (normal_x * toward_center_x + normal_z * toward_center_z < 0.0f) {
        normal_x = -normal_x;
        normal_z = -normal_z;
    }

    float a[3] = { edge_a->position[0], GROUND_Y, edge_a->position[2] };
    float b[3] = { edge_b->position[0], GROUND_Y, edge_b->position[2] };
    float c[3] = { edge_b->position[0], WALL_TOP_Y, edge_b->position[2] };
    float d[3] = { edge_a->position[0], WALL_TOP_Y, edge_a->position[2] };

    MonzaCollisionTriangle *first =
        &track->barriers[track->barrier_triangle_count++];
    memcpy(first->a, a, sizeof(a));
    memcpy(first->b, b, sizeof(b));
    memcpy(first->c, c, sizeof(c));
    first->normal[0] = normal_x;
    first->normal[1] = 0.0f;
    first->normal[2] = normal_z;

    MonzaCollisionTriangle *second =
        &track->barriers[track->barrier_triangle_count++];
    memcpy(second->a, a, sizeof(a));
    memcpy(second->b, c, sizeof(c));
    memcpy(second->c, d, sizeof(d));
    second->normal[0] = normal_x;
    second->normal[1] = 0.0f;
    second->normal[2] = normal_z;
}

void monza_track_build(MonzaTrack *track)
{
    if (track == NULL)
        return;
    memset(track, 0, sizeof(*track));

    for (uint32_t i = 0; i < MONZA_TRACK_SEGMENTS; ++i) {
        const float angle = 2.0f * PI * (float)i / (float)MONZA_TRACK_SEGMENTS;
        const float center_x = RX * cosf(angle);
        const float center_z = RZ * sinf(angle);
        float normal_x = cosf(angle) / RX;
        float normal_z = sinf(angle) / RZ;
        const float normal_length = sqrtf(normal_x * normal_x + normal_z * normal_z);
        normal_x /= normal_length;
        normal_z /= normal_length;
        const float y = 0.10f * sinf(angle * 3.0f);

        setv(
            &track->road_vertices[i * 2u],
            center_x + normal_x * HALF_WIDTH, y,
            center_z + normal_z * HALF_WIDTH,
            (float)i / (float)MONZA_TRACK_SEGMENTS, 0.0f);
        setv(
            &track->road_vertices[i * 2u + 1u],
            center_x - normal_x * HALF_WIDTH, y,
            center_z - normal_z * HALF_WIDTH,
            (float)i / (float)MONZA_TRACK_SEGMENTS, 1.0f);

        const uint16_t base = (uint16_t)(i * 2u);
        const uint16_t next =
            (uint16_t)(((i + 1u) % MONZA_TRACK_SEGMENTS) * 2u);
        const uint16_t road_triangles[6] = {
            base, (uint16_t)(base + 1u), next,
            next, (uint16_t)(base + 1u), (uint16_t)(next + 1u)
        };
        memcpy(&track->road_indices[i * 6u], road_triangles, sizeof(road_triangles));

    }

    /* Build rails only after every road vertex, including the wrapped next segment, exists. */
    for (uint32_t i = 0; i < MONZA_TRACK_SEGMENTS; ++i) {
        const float angle = 2.0f * PI * (float)i / (float)MONZA_TRACK_SEGMENTS;
        const float center_x = RX * cosf(angle);
        const float center_z = RZ * sinf(angle);
        const uint32_t next_i = (i + 1u) % MONZA_TRACK_SEGMENTS;
        add_barrier_quad(
            track,
            &track->road_vertices[i * 2u],
            &track->road_vertices[next_i * 2u],
            center_x, center_z);
        add_barrier_quad(
            track,
            &track->road_vertices[i * 2u + 1u],
            &track->road_vertices[next_i * 2u + 1u],
            center_x, center_z);
    }

    setv(&track->ground_vertices[0], -120.0f, GROUND_Y, -90.0f, 0.0f, 0.0f);
    setv(&track->ground_vertices[1], -120.0f, GROUND_Y, 90.0f, 0.0f, 1.0f);
    setv(&track->ground_vertices[2], 120.0f, GROUND_Y, -90.0f, 1.0f, 0.0f);
    setv(&track->ground_vertices[3], 120.0f, GROUND_Y, 90.0f, 1.0f, 1.0f);
    const uint16_t ground_triangles[6] = { 0, 1, 2, 1, 3, 2 };
    memcpy(track->ground_indices, ground_triangles, sizeof(ground_triangles));
}

static bool hit_triangle(
    float x, float z,
    const KixMeshVertex *a,
    const KixMeshVertex *b,
    const KixMeshVertex *c,
    float *height)
{
    const float denominator =
        (b->position[2] - c->position[2]) * (a->position[0] - c->position[0])
        + (c->position[0] - b->position[0]) * (a->position[2] - c->position[2]);
    if (fabsf(denominator) < 1e-6f)
        return false;

    const float u =
        ((b->position[2] - c->position[2]) * (x - c->position[0])
         + (c->position[0] - b->position[0]) * (z - c->position[2])) / denominator;
    const float v =
        ((c->position[2] - a->position[2]) * (x - c->position[0])
         + (a->position[0] - c->position[0]) * (z - c->position[2])) / denominator;
    const float w = 1.0f - u - v;
    if (u < -1e-5f || v < -1e-5f || w < -1e-5f)
        return false;

    *height = u * a->position[1] + v * b->position[1] + w * c->position[1];
    return true;
}

static bool mesh_height(
    float x, float z,
    const KixMeshVertex *vertices,
    const uint16_t *indices,
    uint32_t index_count,
    float *height)
{
    bool found = false;
    for (uint32_t i = 0; i + 2u < index_count; i += 3u) {
        float candidate;
        if (hit_triangle(
                x, z, &vertices[indices[i]], &vertices[indices[i + 1u]],
                &vertices[indices[i + 2u]], &candidate)) {
            if (!found || candidate > *height)
                *height = candidate;
            found = true;
        }
    }
    return found;
}

float monza_track_height_at(float x, float z, void *user)
{
    const MonzaTrack *track = (const MonzaTrack *)user;
    if (track == NULL)
        return GROUND_Y;

    float height = -100.0f;
    const bool ground = mesh_height(
        x, z, track->ground_vertices, track->ground_indices, 6u, &height);
    const bool road = mesh_height(
        x, z, track->road_vertices, track->road_indices,
        MONZA_TRACK_SEGMENTS * 6u, &height);
    return (ground || road) ? height : -2.0f;
}

static bool point_in_triangle_3d(
    const float p[3],
    const float a[3],
    const float b[3],
    const float c[3])
{
    float v0[3], v1[3], v2[3];
    for (int i = 0; i < 3; ++i) {
        v0[i] = c[i] - a[i];
        v1[i] = b[i] - a[i];
        v2[i] = p[i] - a[i];
    }
    const float dot00 = v0[0] * v0[0] + v0[1] * v0[1] + v0[2] * v0[2];
    const float dot01 = v0[0] * v1[0] + v0[1] * v1[1] + v0[2] * v1[2];
    const float dot02 = v0[0] * v2[0] + v0[1] * v2[1] + v0[2] * v2[2];
    const float dot11 = v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2];
    const float dot12 = v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2];
    const float denominator = dot00 * dot11 - dot01 * dot01;
    if (fabsf(denominator) < 1e-8f)
        return false;

    const float inverse = 1.0f / denominator;
    const float u = (dot11 * dot02 - dot01 * dot12) * inverse;
    const float v = (dot00 * dot12 - dot01 * dot02) * inverse;
    return u >= -1e-4f && v >= -1e-4f && u + v <= 1.0001f;
}

bool monza_track_sweep_sphere(
    float from_x, float from_z,
    float to_x, float to_z,
    float center_y, float radius,
    void *user,
    float *hit_fraction, float *normal_x, float *normal_z,
    float *penetration_m)
{
    const MonzaTrack *track = (const MonzaTrack *)user;
    if (track == NULL || hit_fraction == NULL || normal_x == NULL
        || normal_z == NULL || penetration_m == NULL
        || !isfinite(radius) || radius <= 0.0f)
        return false;

    const float dx = to_x - from_x;
    const float dz = to_z - from_z;
    bool found = false;
    float earliest = 2.0f;
    float best_push = 0.0f;
    float best_nx = 0.0f;
    float best_nz = 0.0f;

    for (uint32_t i = 0; i < track->barrier_triangle_count; ++i) {
        const MonzaCollisionTriangle *triangle = &track->barriers[i];
        const float nx = triangle->normal[0];
        const float ny = triangle->normal[1];
        const float nz = triangle->normal[2];
        const float d0 =
            (from_x - triangle->a[0]) * nx
            + (center_y - triangle->a[1]) * ny
            + (from_z - triangle->a[2]) * nz;
        const float d1 =
            (to_x - triangle->a[0]) * nx
            + (center_y - triangle->a[1]) * ny
            + (to_z - triangle->a[2]) * nz;

        float t;
        float push = 0.0f;
        if (d0 <= radius) {
            t = 0.0f;
            push = radius - d0;
        } else if (d1 <= radius && d1 < d0) {
            t = (d0 - radius) / (d0 - d1);
        } else {
            continue;
        }

        const float center_x = from_x + dx * t;
        const float center_z = from_z + dz * t;
        const float contact[3] = {
            center_x - nx * radius,
            center_y - ny * radius,
            center_z - nz * radius
        };
        if (!point_in_triangle_3d(
                contact, triangle->a, triangle->b, triangle->c))
            continue;

        if (!found || t < earliest) {
            found = true;
            earliest = t;
            best_push = push;
            best_nx = nx;
            best_nz = nz;
        }
    }

    if (!found)
        return false;
    *hit_fraction = earliest;
    *normal_x = best_nx;
    *normal_z = best_nz;
    *penetration_m = best_push;
    return true;
}
