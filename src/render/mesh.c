#include "mesh.h"

#include <stdlib.h>
#include <string.h>

#include "xsdk/gpu.h"

#define KMSH_HEADER_BYTES 12u
#define KMSH_PART_BYTES 60u
#define KMSH_VERTEX_BYTES 32u
#define KMSH_DRAW_INDEX_LIMIT 65532u

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0]
        | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16)
        | ((uint32_t)p[3] << 24);
}

static float read_f32_le(const uint8_t *p)
{
    union {
        uint32_t u;
        float f;
    } value;
    value.u = read_u32_le(p);
    return value.f;
}

static void gpu_write(
    volatile uint32_t *memory,
    const void *source_data,
    uint32_t size_bytes)
{
    const uint8_t *source = (const uint8_t *)source_data;
    for (uint32_t i = 0; i < size_bytes / 4u; ++i) {
        uint32_t word;
        memcpy(&word, source + i * 4u, sizeof(word));
        memory[i] = word;
    }
    xsdk_gpu_invalidate(xsdk_gpu_address(memory), size_bytes);
}

bool kix_gpu_mesh_create(
    KixGpuMesh *mesh,
    const KixMeshVertex *vertices,
    uint32_t vertex_count,
    const uint16_t *indices,
    uint32_t index_count)
{
    if (mesh == NULL || vertices == NULL || indices == NULL
        || vertex_count == 0 || vertex_count > 65535u
        || index_count == 0 || index_count % 3u != 0u) {
        return false;
    }

    const uint64_t vertex_size = (uint64_t)vertex_count * sizeof(KixMeshVertex);
    const uint64_t index_size = (uint64_t)index_count * sizeof(uint16_t);
    if (vertex_size > UINT32_MAX || index_size > UINT32_MAX - 3u) {
        return false;
    }
    for (uint32_t i = 0; i < index_count; ++i) {
        if (indices[i] >= vertex_count) {
            return false;
        }
    }

    memset(mesh, 0, sizeof(*mesh));
    mesh->vertex_count = vertex_count;
    mesh->index_count = index_count;
    mesh->vertex_bytes = (uint32_t)vertex_size;
    mesh->index_bytes = ((uint32_t)index_size + 3u) & ~3u;

    mesh->vertex_memory = xsdk_gpu_alloc(mesh->vertex_bytes);
    mesh->index_memory = xsdk_gpu_alloc(mesh->index_bytes);
    if (mesh->vertex_memory == NULL || mesh->index_memory == NULL) {
        kix_gpu_mesh_destroy(mesh);
        return false;
    }

    uint8_t *padded_indices = (uint8_t *)calloc(1, mesh->index_bytes);
    if (padded_indices == NULL) {
        kix_gpu_mesh_destroy(mesh);
        return false;
    }

    memcpy(padded_indices, indices, (size_t)index_size);
    gpu_write(mesh->vertex_memory, vertices, mesh->vertex_bytes);
    gpu_write(mesh->index_memory, padded_indices, mesh->index_bytes);
    free(padded_indices);
    return true;
}

void kix_gpu_mesh_destroy(KixGpuMesh *mesh)
{
    if (mesh == NULL) {
        return;
    }
    if (mesh->index_memory != NULL) {
        xsdk_gpu_free(mesh->index_memory);
    }
    if (mesh->vertex_memory != NULL) {
        xsdk_gpu_free(mesh->vertex_memory);
    }
    memset(mesh, 0, sizeof(*mesh));
}

void kix_gpu_mesh_draw(const KixGpuMesh *mesh)
{
    if (mesh == NULL || mesh->vertex_memory == NULL
        || mesh->index_memory == NULL || mesh->index_count == 0) {
        return;
    }

    xsdk_gpu_set_vertices(
        0, xsdk_gpu_address(mesh->vertex_memory), mesh->vertex_bytes);
    const uint32_t index_address = xsdk_gpu_address(mesh->index_memory);
    for (uint32_t first = 0; first < mesh->index_count;) {
        uint32_t count = mesh->index_count - first;
        if (count > KMSH_DRAW_INDEX_LIMIT) {
            count = KMSH_DRAW_INDEX_LIMIT;
        }
        count -= count % 3u;
        if (count == 0u) {
            return;
        }
        xsdk_gpu_draw_indexed(
            XSDK_PRIMITIVE_TRIANGLE_LIST,
            index_address + first * (uint32_t)sizeof(uint16_t),
            count,
            false);
        first += count;
    }
}

bool kix_model_load_kmesh(
    KixGpuModel *model, const uint8_t *data, size_t size)
{
    if (model == NULL || data == NULL || size < KMSH_HEADER_BYTES) {
        return false;
    }
    memset(model, 0, sizeof(*model));

    if (memcmp(data, "KMSH", 4) != 0 || read_u16_le(data + 4) != 1u) {
        return false;
    }

    const uint16_t part_count = read_u16_le(data + 6);
    const uint32_t table_offset = read_u32_le(data + 8);
    if (part_count == 0 || part_count > KIX_MODEL_MAX_PARTS
        || table_offset > size
        || (size_t)part_count * KMSH_PART_BYTES > size - table_offset) {
        return false;
    }

    for (uint32_t part_index = 0; part_index < part_count; ++part_index) {
        const uint8_t *header =
            data + table_offset + part_index * KMSH_PART_BYTES;
        const uint32_t material = read_u32_le(header + 16);
        const uint32_t vertex_count = read_u32_le(header + 20);
        const uint32_t index_count = read_u32_le(header + 24);
        const uint32_t vertex_offset = read_u32_le(header + 28);
        const uint32_t index_offset = read_u32_le(header + 32);
        const uint32_t vertex_bytes = read_u32_le(header + 36);
        const uint32_t index_bytes = read_u32_le(header + 40);

        if (vertex_count == 0 || vertex_count > 65535u
            || index_count == 0 || index_count % 3u != 0u
            || vertex_bytes != vertex_count * KMSH_VERTEX_BYTES
            || (uint64_t)index_bytes != (uint64_t)index_count * 2u
            || vertex_offset > size || vertex_bytes > size - vertex_offset
            || index_offset > size || index_bytes > size - index_offset) {
            goto fail;
        }

        KixMeshVertex *vertices =
            (KixMeshVertex *)malloc(vertex_count * sizeof(KixMeshVertex));
        uint16_t *indices =
            (uint16_t *)malloc((size_t)index_count * sizeof(uint16_t));
        if (vertices == NULL || indices == NULL) {
            free(vertices);
            free(indices);
            goto fail;
        }

        for (uint32_t i = 0; i < vertex_count; ++i) {
            const uint8_t *source =
                data + vertex_offset + i * KMSH_VERTEX_BYTES;
            float values[8];
            for (uint32_t j = 0; j < 8; ++j) {
                values[j] = read_f32_le(source + j * 4u);
            }
            memcpy(vertices[i].position, values, 3u * sizeof(float));
            memcpy(vertices[i].normal, values + 3, 3u * sizeof(float));
            memcpy(vertices[i].uv, values + 6, 2u * sizeof(float));
        }

        bool indices_valid = true;
        for (uint32_t i = 0; i < index_count; ++i) {
            indices[i] = read_u16_le(data + index_offset + i * 2u);
            if (indices[i] >= vertex_count) {
                indices_valid = false;
                break;
            }
        }
        if (!indices_valid) {
            free(vertices);
            free(indices);
            goto fail;
        }

        KixGpuMesh *part = &model->parts[part_index];
        if (!kix_gpu_mesh_create(
                part, vertices, vertex_count, indices, index_count)) {
            free(vertices);
            free(indices);
            goto fail;
        }

        memcpy(part->name, header, sizeof(part->name));
        part->material_id = material;
        part->pivot[0] = read_f32_le(header + 48);
        part->pivot[1] = read_f32_le(header + 52);
        part->pivot[2] = read_f32_le(header + 56);
        free(vertices);
        free(indices);
        model->part_count++;
    }
    return true;

fail:
    kix_model_destroy(model);
    return false;
}

void kix_model_destroy(KixGpuModel *model)
{
    if (model == NULL) {
        return;
    }
    for (uint32_t i = 0; i < model->part_count; ++i) {
        kix_gpu_mesh_destroy(&model->parts[i]);
    }
    memset(model, 0, sizeof(*model));
}
