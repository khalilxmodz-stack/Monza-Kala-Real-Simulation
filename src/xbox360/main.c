#include "monza/vehicle.h"
#include "physics/track.h"
#include "render/mesh.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bmw_e30_asset.h"
#include "monza_kala_shaders.h"
#include "xsdk/gpu.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/present.h"
#include "xsdk/shader.h"
#include "xsdk/splash.h"
#include "xsdk/text.h"

enum {
    PRESENT_BUFFERS = 2,
    SWAP_INTERVAL = 1,
    FRAME_TIMEOUT_MS = 5000,
    CLEAR_ARGB = 0xFF101820
};

typedef struct {
    float m[16];
} Mat4;

typedef struct {
    XsdkShader vertex;
    XsdkShader pixel;
    XsdkDepthStencilState depth;
    XsdkRasterState raster;
    KixGpuModel car;
    KixGpuMesh road;
    KixGpuMesh ground;
} Renderer;

typedef struct {
    bool initialized;
    float yaw;
    float x;
    float y;
    float z;
} ChaseCameraState;

/* GLSL location 0 maps to POSITION and location 1 maps to COLOR in XSDK.
   The second stream element contains normal vectors, stored in the COLOR semantic slot. */
static const XsdkVertexElement vertex_layout[] = {
    { .usage = XSDK_USAGE_POSITION, .format = XSDK_VERTEX_FLOAT3, .offset_bytes = 0 },
    { .usage = XSDK_USAGE_COLOR, .format = XSDK_VERTEX_FLOAT3, .offset_bytes = 12 },
};

static float clampf_local(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float normalized_stick(int16_t value)
{
    const int magnitude = value < 0 ? -(int)value : (int)value;
    if (magnitude < 6500) return 0.0f;
    return clampf_local((float)value / 32768.0f, -1.0f, 1.0f);
}

static void read_player_one(KixVehicleInput *controls, bool *quit)
{
    INPUT_STATE pad = { 0 };
    if (XamInputGetState(0, 0, &pad) != ERROR_SUCCESS) {
        return;
    }

    controls->steering = normalized_stick(pad.gamepad.thumb_lx);
    controls->throttle = (float)pad.gamepad.right_trigger / 255.0f;
    controls->brake = (float)pad.gamepad.left_trigger / 255.0f;
    controls->handbrake =
        (pad.gamepad.buttons & INPUT_GAMEPAD_A) != 0 ? 1.0f : 0.0f;

    if ((pad.gamepad.buttons & INPUT_GAMEPAD_BACK) != 0) {
        *quit = true;
    }
}

static Mat4 matrix_multiply(const Mat4 *left, const Mat4 *right)
{
    Mat4 result;
    for (uint32_t column = 0; column < 4; ++column) {
        for (uint32_t row = 0; row < 4; ++row) {
            float value = 0.0f;
            for (uint32_t k = 0; k < 4; ++k) {
                value += left->m[k * 4u + row] * right->m[column * 4u + k];
            }
            result.m[column * 4u + row] = value;
        }
    }
    return result;
}

static Mat4 matrix_transform(float x, float y, float z, float yaw)
{
    const float cosine = cosf(yaw);
    const float sine = sinf(yaw);
    const Mat4 result = { {
        cosine, 0, -sine, 0,
        0, 1, 0, 0,
        sine, 0, cosine, 0,
        x, y, z, 1
    } };
    return result;
}

static Mat4 matrix_rotate_x(float angle)
{
    const float cosine = cosf(angle);
    const float sine = sinf(angle);
    const Mat4 result = { {
        1, 0, 0, 0,
        0, cosine, sine, 0,
        0, -sine, cosine, 0,
        0, 0, 0, 1
    } };
    return result;
}

static Mat4 matrix_rotate_z(float angle)
{
    const float cosine = cosf(angle);
    const float sine = sinf(angle);
    const Mat4 result = { {
        cosine, sine, 0, 0,
        -sine, cosine, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    } };
    return result;
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static void cross3(const float a[3], const float b[3], float output[3])
{
    output[0] = a[1] * b[2] - a[2] * b[1];
    output[1] = a[2] * b[0] - a[0] * b[2];
    output[2] = a[0] * b[1] - a[1] * b[0];
}

static void normalize3(float value[3])
{
    const float length = sqrtf(dot3(value, value));
    if (length > 0.00001f) {
        value[0] /= length;
        value[1] /= length;
        value[2] /= length;
    }
}

static Mat4 matrix_look_at(
    float eye_x, float eye_y, float eye_z,
    float target_x, float target_y, float target_z)
{
    const float eye[3] = { eye_x, eye_y, eye_z };
    float forward[3] = {
        target_x - eye_x, target_y - eye_y, target_z - eye_z
    };
    const float world_up[3] = { 0.0f, 1.0f, 0.0f };
    float side[3];
    float up[3];

    normalize3(forward);
    cross3(world_up, forward, side);
    normalize3(side);
    cross3(forward, side, up);

    const Mat4 result = { {
        side[0], up[0], -forward[0], 0,
        side[1], up[1], -forward[1], 0,
        side[2], up[2], -forward[2], 0,
        -dot3(side, eye), -dot3(up, eye), dot3(forward, eye), 1
    } };
    return result;
}

static Mat4 matrix_perspective(float aspect)
{
    const float field_of_view = 0.92f;
    const float near_plane = 0.15f;
    const float far_plane = 280.0f;
    const float scale = 1.0f / tanf(field_of_view * 0.5f);
    const float depth_scale = far_plane / (near_plane - far_plane);
    const Mat4 result = { {
        scale / aspect, 0, 0, 0,
        0, scale, 0, 0,
        0, 0, depth_scale, -1,
        0, 0, near_plane * depth_scale, 0
    } };
    return result;
}

static float angle_delta(float from, float to)
{
    return atan2f(sinf(to - from), cosf(to - from));
}

static Mat4 chase_camera(
    ChaseCameraState *camera,
    const KixVehicleState *car,
    uint32_t width,
    uint32_t height,
    float dt,
    float eye_position[3])
{
    if (!camera->initialized) {
        camera->yaw = car->yaw_rad;
        camera->x = car->x_m - sinf(camera->yaw) * 8.2f;
        camera->y = car->body_height_m + 2.85f;
        camera->z = car->z_m - cosf(camera->yaw) * 8.2f;
        camera->initialized = true;
    }

    /* The view rotates behind the car with inertia, so steering does not spin the horizon instantly. */
    const float yaw_blend = 1.0f - expf(-3.2f * dt);
    camera->yaw += angle_delta(camera->yaw, car->yaw_rad) * yaw_blend;

    const float desired_x = car->x_m - sinf(camera->yaw) * 8.2f;
    const float desired_y = car->body_height_m + 2.85f;
    const float desired_z = car->z_m - cosf(camera->yaw) * 8.2f;
    const float position_blend = 1.0f - expf(-4.4f * dt);
    camera->x += (desired_x - camera->x) * position_blend;
    camera->y += (desired_y - camera->y) * position_blend;
    camera->z += (desired_z - camera->z) * position_blend;

    eye_position[0] = camera->x;
    eye_position[1] = camera->y;
    eye_position[2] = camera->z;

    const Mat4 view = matrix_look_at(
        camera->x, camera->y, camera->z,
        car->x_m + sinf(camera->yaw) * 1.15f,
        car->body_height_m - 0.08f,
        car->z_m + cosf(camera->yaw) * 1.15f);
    const Mat4 projection =
        matrix_perspective((float)width / (float)height);
    return matrix_multiply(&projection, &view);
}
static void draw_mesh(
    const KixGpuMesh *mesh,
    const Mat4 *view_projection,
    const Mat4 *model,
    const float tint[4])
{
    const Mat4 mvp = matrix_multiply(view_projection, model);
    float constants[36];

    memcpy(constants, mvp.m, sizeof(mvp.m));
    memcpy(constants + 16, model->m, sizeof(model->m));
    memcpy(constants + 32, tint, sizeof(float) * 4u);
    xsdk_gpu_set_vertex_constants(
        CAR_VERT_PUSH, constants, CAR_VERT_PUSH_REGISTERS);
    kix_gpu_mesh_draw(mesh);
}

static void draw_car(
    const Renderer *renderer,
    const KixVehicleState *car,
    const KixVehicleConfig *config,
    const Mat4 *view_projection)
{
    Mat4 body_model = matrix_transform(
        car->x_m, car->body_height_m - 0.82f, car->z_m, car->yaw_rad);
    const Mat4 body_pitch = matrix_rotate_x(car->pitch_rad);
    const Mat4 body_roll = matrix_rotate_z(-car->roll_rad);
    body_model = matrix_multiply(&body_model, &body_pitch);
    body_model = matrix_multiply(&body_model, &body_roll);
    /* Alpha stores the material's environment-reflection strength for the pixel shader. */
    static const float body_tint[4] = { 0.72f, 0.78f, 0.86f, 0.90f };
    static const float glass_tint[4] = { 0.10f, 0.19f, 0.24f, 0.58f };
    static const float tire_tint[4] = { 0.025f, 0.030f, 0.035f, 0.04f };

    for (uint32_t i = 0; i < renderer->car.part_count; ++i) {
        const KixGpuMesh *part = &renderer->car.parts[i];

        if (strncmp(part->name, "Wheel_", 6) == 0) {
            uint32_t wheel_index = 0;
            if (strncmp(part->name, "Wheel_FR", 8) == 0) {
                wheel_index = 1;
            } else if (strncmp(part->name, "Wheel_RL", 8) == 0) {
                wheel_index = 2;
            } else if (strncmp(part->name, "Wheel_RR", 8) == 0) {
                wheel_index = 3;
            }

            const float cosine = cosf(car->yaw_rad);
            const float sine = sinf(car->yaw_rad);
            const float local_x = part->pivot[0];
            const float local_z = part->pivot[2];
            const float world_x =
                car->x_m + local_x * cosine + local_z * sine;
            const float world_z =
                car->z_m - local_x * sine + local_z * cosine;
            const float world_y =
                car->wheels[wheel_index].ground_height_m + config->tire_radius_m;
            const float steer = wheel_index < 2u
                ? car->wheels[wheel_index].steer_angle_rad : 0.0f;

            Mat4 wheel_model = matrix_transform(
                world_x, world_y, world_z, car->yaw_rad + steer);
            const Mat4 spin =
                matrix_rotate_x(car->wheels[wheel_index].rotation_rad);
            wheel_model = matrix_multiply(&wheel_model, &spin);
            draw_mesh(part, view_projection, &wheel_model, tire_tint);
        } else {
            const float *tint =
                strncmp(part->name, "Glass", 5) == 0 ? glass_tint : body_tint;
            draw_mesh(part, view_projection, &body_model, tint);
        }
    }
}

static void build_hud(
    char *buffer,
    size_t capacity,
    const KixVehicleState *car,
    const KixVehicleInput *input,
    float fps)
{
    (void)snprintf(
        buffer, capacity,
        "MONZA KALA / BMW E30 1985\n"
        "SPEED %5.1f KM/H   GEAR %d   RPM %.0f   FPS %4.1f\n"
        "THROTTLE %3.0f%%  BRAKE %3.0f%%  HANDBRAKE %s\n"
        "LEFT STICK: STEER  RT: ACCEL  LT: BRAKE  A: HANDBRAKE  BACK: EXIT",
        (double)car->speed_kmh,
        car->gear,
        (double)car->engine_rpm,
        (double)fps,
        (double)(input->throttle * 100.0f),
        (double)(input->brake * 100.0f),
        input->handbrake > 0.5f ? "ON" : "OFF");
}

static bool renderer_init(Renderer *renderer, const MonzaTrack *track)
{
    memset(renderer, 0, sizeof(*renderer));

    NTSTATUS status = xsdk_shader_load(
        &renderer->vertex, car_vert.container, car_vert.container_bytes);
    if (NT_SUCCESS(status)) {
        status = xsdk_shader_load(
            &renderer->pixel, car_frag.container, car_frag.container_bytes);
    }
    if (NT_SUCCESS(status)) {
        status = xsdk_shader_set_vertex_layout(
            &renderer->vertex,
            vertex_layout,
            sizeof(vertex_layout) / sizeof(vertex_layout[0]),
            (const uint32_t[]){ sizeof(KixMeshVertex) });
    }
    if (!NT_SUCCESS(status)) {
        xsdk_log_write("monza: shader initialization failed 0x%08X",
            (unsigned)status);
        return false;
    }

    const XsdkDepthStencil depth = {
        .depth_test = true,
        .depth_write = true,
        .depth_compare = XSDK_COMPARE_LESS_EQUAL
    };
    xsdk_gpu_depth_stencil_state(&renderer->depth, &depth);

    const XsdkRaster raster = {
        .cull = XSDK_CULL_NONE,
        .fill = XSDK_FILL_SOLID
    };
    xsdk_gpu_raster_state(&renderer->raster, &raster);

    if (!kix_model_load_kmesh(
            &renderer->car,
            monza_bmw_e30_kmesh,
            monza_bmw_e30_kmesh_size)) {
        xsdk_log_write("monza: KMSH model loading failed");
        return false;
    }

    if (!kix_gpu_mesh_create(
            &renderer->road,
            track->road_vertices,
            MONZA_TRACK_SEGMENTS * 2u,
            track->road_indices,
            MONZA_TRACK_SEGMENTS * 6u)) {
        xsdk_log_write("monza: road mesh allocation failed");
        return false;
    }

    if (!kix_gpu_mesh_create(
            &renderer->ground,
            track->ground_vertices,
            4u,
            track->ground_indices,
            6u)) {
        xsdk_log_write("monza: ground mesh allocation failed");
        return false;
    }

    return true;
}

static void renderer_destroy(Renderer *renderer)
{
    kix_gpu_mesh_destroy(&renderer->ground);
    kix_gpu_mesh_destroy(&renderer->road);
    kix_model_destroy(&renderer->car);
    xsdk_shader_free(&renderer->pixel);
    xsdk_shader_free(&renderer->vertex);
}

int main(void)
{
    KixVehicleConfig config;
    KixVehicleState car;
    KixVehicleInput controls = { 0 };
    MonzaTrack track;
    Renderer renderer;
    bool quit = false;
    bool gpu_open = false;
    bool text_open = false;
    bool present_open = false;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t frames = 0;
    uint32_t fps_frames = 0;
    float fps = 60.0f;
    uint64_t fps_window_start = 0;
    uint64_t previous_frame_time = 0;
    ChaseCameraState camera = { 0 };
    char hud[320];

    kix_vehicle_default_config(&config);
    kix_vehicle_reset(&car, &config);
    car.x_m = 66.0f;
    car.z_m = 0.0f;
    monza_track_build(&track);
    xsdk_log_write("monza: booting 3D BMW E30 track prototype");

    NTSTATUS status = xsdk_splash_show(900);
    if (!NT_SUCCESS(status)) {
        xsdk_log_write("monza: splash unavailable");
    }

    status = xsdk_gpu_open();
    if (!NT_SUCCESS(status)) {
        return 1;
    }
    gpu_open = true;

    if (!renderer_init(&renderer, &track)) {
        goto cleanup;
    }

    status = xsdk_text_open();
    if (!NT_SUCCESS(status)) {
        goto cleanup;
    }
    text_open = true;

    status = xsdk_present_open(
        XSDK_DISPLAY_720P, PRESENT_BUFFERS, SWAP_INTERVAL, &width, &height);
    if (!NT_SUCCESS(status)) {
        goto cleanup;
    }
    present_open = true;

    xsdk_log_write(
        "monza: display %ux%u; model parts %u",
        (unsigned)width, (unsigned)height, (unsigned)renderer.car.part_count);
    KeQuerySystemTime(&fps_window_start);
    previous_frame_time = fps_window_start;

    while (!quit) {
        uint64_t frame_time = previous_frame_time;
        KeQuerySystemTime(&frame_time);
        float frame_dt = frame_time > previous_frame_time
            ? (float)(frame_time - previous_frame_time) * 0.0000001f
            : 1.0f / 60.0f;
        previous_frame_time = frame_time;
        frame_dt = clampf_local(frame_dt, 1.0f / 240.0f, 0.05f);

        read_player_one(&controls, &quit);
        if (quit) {
            break;
        }

        kix_vehicle_step_ex(
            &car, &config, &controls, frame_dt,
            monza_track_height_at, &track,
            monza_track_sweep_sphere, &track);

        uint32_t address = 0;
        status = xsdk_present_begin(&address, FRAME_TIMEOUT_MS);
        if (!NT_SUCCESS(status)) {
            break;
        }

        float camera_position[3];
        const Mat4 view_projection = chase_camera(
            &camera, &car, width, height, frame_dt, camera_position);
        static const Mat4 world = { {
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1
        } };
        static const float grass_tint[4] = { 0.11f, 0.28f, 0.15f, 0.015f };
        static const float road_tint[4] = { 0.16f, 0.17f, 0.19f, 0.13f };
        static const float sun_direction[3] = { -0.35f, 0.82f, 0.44f };
        static const float sun_color[3] = { 1.18f, 1.08f, 0.92f };

        xsdk_gpu_set_target(width, height);
        xsdk_gpu_set_depth_stencil(&renderer.depth);
        xsdk_gpu_set_raster(&renderer.raster);
        xsdk_gpu_set_shaders(&renderer.vertex, &renderer.pixel);
        xsdk_built_shader_set_literals(&car_vert);
        xsdk_built_shader_set_literals(&car_frag);

        const float lighting_constants[12] = {
            camera_position[0], camera_position[1], camera_position[2], 1.0f,
            sun_direction[0], sun_direction[1], sun_direction[2], 0.0f,
            sun_color[0], sun_color[1], sun_color[2], 1.0f
        };
        xsdk_gpu_set_pixel_constants(
            CAR_FRAG_PUSH, lighting_constants, CAR_FRAG_PUSH_REGISTERS);

        draw_mesh(&renderer.ground, &view_projection, &world, grass_tint);
        draw_mesh(&renderer.road, &view_projection, &world, road_tint);
        draw_car(&renderer, &car, &config, &view_projection);

        build_hud(hud, sizeof(hud), &car, &controls, fps);
        xsdk_text_draw(22, 20, 1, 0xFFF0F3F7, hud);
        xsdk_gpu_resolve(address, width, height, CLEAR_ARGB);
        xsdk_present_end();

        ++frames;
        ++fps_frames;
        uint64_t fps_now = frame_time;
        KeQuerySystemTime(&fps_now);
        const uint64_t fps_elapsed = fps_now - fps_window_start;
        if (fps_elapsed >= 10000000ull) {
            fps = (float)fps_frames * 10000000.0f / (float)fps_elapsed;
            fps_window_start = fps_now;
            fps_frames = 0;
        }

        if (frames % 600u == 0u) {
            xsdk_log_write(
                "monza: %u frames %.1f km/h gear %d",
                (unsigned)frames, (double)car.speed_kmh, car.gear);
        }
    }

cleanup:
    if (present_open) {
        xsdk_present_close();
    }
    if (text_open) {
        xsdk_text_close();
    }
    if (gpu_open) {
        renderer_destroy(&renderer);
        status = xsdk_gpu_close();
        if (!NT_SUCCESS(status)) {
            xsdk_log_write("monza: GPU close failed");
        }
    }
    xsdk_log_write("monza: exit after %u frames", (unsigned)frames);
    return 0;
}
