#include "monza/vehicle.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "xsdk/gpu.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/present.h"
#include "xsdk/splash.h"
#include "xsdk/text.h"

enum {
    PRESENT_BUFFERS = 2,
    SWAP_INTERVAL = 1,
    FRAME_TIMEOUT_MS = 5000,
    BACKGROUND_ARGB = 0xFF101820
};

static float normalized_stick(int16_t value)
{
    const int magnitude = value < 0 ? -(int)value : (int)value;
    if (magnitude < 6500) return 0.0f;
    return (float)value / 32768.0f;
}

static void read_player_one(KixVehicleInput *controls, bool *quit)
{
    INPUT_STATE pad = { 0 };
    if (XamInputGetState(0, 0, &pad) != ERROR_SUCCESS)
        return;

    controls->steering = normalized_stick(pad.gamepad.thumb_lx);
    controls->throttle = (float)pad.gamepad.right_trigger / 255.0f;
    controls->brake = (float)pad.gamepad.left_trigger / 255.0f;
    controls->handbrake = (pad.gamepad.buttons & INPUT_GAMEPAD_A) ? 1.0f : 0.0f;
    if ((pad.gamepad.buttons & INPUT_GAMEPAD_BACK) != 0)
        *quit = true;
}

static void build_hud(char *buffer, size_t capacity,
    const KixVehicleState *car, const KixVehicleInput *controls)
{
    (void)snprintf(buffer, capacity,
        "MONZA KALA  /  REAL SIMULATION\n"
        "BMW E30 1985  -  PHYSICS PROTOTYPE\n"
        "------------------------------------\n"
        "SPEED  %6.1f KM/H\n"
        "ENGINE %6.0f RPM       GEAR %d\n"
        "THROTTLE %3.0f%%       BRAKE %3.0f%%\n"
        "STEERING %+.2f        HANDBRAKE %s\n"
        "FRONT SUSP  L %+.3f  R %+.3f M\n"
        "REAR  SUSP  L %+.3f  R %+.3f M\n"
        "ODOMETER %7.1f M\n"
        "\n"
        "P1: LEFT STICK / RT ACCEL / LT BRAKE\n"
        "A: HANDBRAKE             BACK: EXIT\n"
        "NEXT: GLB MESH RENDER + TRACK + SPLIT SCREEN",
        (double)car->speed_kmh, (double)car->engine_rpm, car->gear,
        (double)(controls->throttle * 100.0f), (double)(controls->brake * 100.0f),
        (double)controls->steering, controls->handbrake > 0.5f ? "ON" : "OFF",
        (double)car->wheels[0].suspension_compression_m,
        (double)car->wheels[1].suspension_compression_m,
        (double)car->wheels[2].suspension_compression_m,
        (double)car->wheels[3].suspension_compression_m,
        (double)car->odometer_m);
}

int main(void)
{
    KixVehicleConfig config;
    KixVehicleState car;
    KixVehicleInput controls = { 0 };
    bool quit = false;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t frame = 0;
    char hud[640];

    kix_vehicle_default_config(&config);
    kix_vehicle_reset(&car, &config);
    xsdk_log_write("monza-kala: booting Xbox 360 simulation prototype");

    NTSTATUS status = xsdk_splash_show(900);
    if (!NT_SUCCESS(status))
        xsdk_log_write("monza-kala: splash unavailable: 0x%08X", (unsigned)status);

    status = xsdk_gpu_open();
    if (!NT_SUCCESS(status)) {
        xsdk_log_write("monza-kala: xsdk_gpu_open failed: 0x%08X", (unsigned)status);
        return 1;
    }

    status = xsdk_text_open();
    if (!NT_SUCCESS(status)) {
        xsdk_log_write("monza-kala: xsdk_text_open failed: 0x%08X", (unsigned)status);
        return 1;
    }

    status = xsdk_present_open(XSDK_DISPLAY_720P, PRESENT_BUFFERS,
        SWAP_INTERVAL, &width, &height);
    if (!NT_SUCCESS(status)) {
        xsdk_log_write("monza-kala: xsdk_present_open failed: 0x%08X", (unsigned)status);
        return 1;
    }

    xsdk_log_write("monza-kala: display %ux%u", (unsigned)width, (unsigned)height);

    while (!quit) {
        read_player_one(&controls, &quit);
        if (quit) break;

        /* One rendered refresh; the physics module subdivides this into 120 Hz steps. */
        kix_vehicle_step(&car, &config, &controls, 1.0f / 60.0f, NULL, NULL);

        uint32_t address = 0;
        status = xsdk_present_begin(&address, FRAME_TIMEOUT_MS);
        if (!NT_SUCCESS(status)) {
            xsdk_log_write("monza-kala: present_begin failed: 0x%08X", (unsigned)status);
            break;
        }

        xsdk_gpu_set_target(width, height);
        build_hud(hud, sizeof(hud), &car, &controls);
        /* Keep one colour and one text batch per frame for the current XSDK text path. */
        xsdk_text_draw(42, 38, 2, 0xFFE8EEF5, hud);
        xsdk_gpu_resolve(address, width, height, BACKGROUND_ARGB);
        xsdk_present_end();

        if (++frame % 600u == 0u)
            xsdk_log_write("monza-kala: %u frames, %.1f km/h, gear %d",
                (unsigned)frame, (double)car.speed_kmh, car.gear);
    }

    xsdk_present_close();
    xsdk_text_close();
    status = xsdk_gpu_close();
    if (!NT_SUCCESS(status))
        xsdk_log_write("monza-kala: xsdk_gpu_close failed: 0x%08X", (unsigned)status);
    xsdk_log_write("monza-kala: clean exit after %u frames", (unsigned)frame);
    return 0;
}
