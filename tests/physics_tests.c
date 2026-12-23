#include "monza/vehicle.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int failures;
static int checks;

static void check(const char *name, int condition)
{
    ++checks;
    printf("%s: %s\n", condition ? "PASS" : "FAIL", name);
    if (!condition) failures++;
}

static void simulate(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    KixVehicleInput input,
    float seconds)
{
    const int frames = (int)(seconds * 60.0f);
    for (int i = 0; i < frames; ++i)
        kix_vehicle_step(state, config, &input, 1.0f / 60.0f, NULL, NULL);
}

static int finite_state(const KixVehicleState *state)
{
    if (!isfinite(state->x_m) || !isfinite(state->z_m) || !isfinite(state->yaw_rad)
        || !isfinite(state->speed_kmh) || !isfinite(state->engine_rpm)
        || !isfinite(state->body_height_m))
        return 0;
    for (int i = 0; i < KIX_VEHICLE_WHEELS; ++i) {
        const KixWheelState *wheel = &state->wheels[i];
        if (!isfinite(wheel->angular_speed_rad_s)
            || !isfinite(wheel->normal_load_n)
            || !isfinite(wheel->slip_ratio)
            || !isfinite(wheel->slip_angle_rad))
            return 0;
    }
    return 1;
}

int main(void)
{
    KixVehicleConfig config;
    KixVehicleState car;
    KixVehicleInput controls = { 0 };

    kix_vehicle_default_config(&config);
    kix_vehicle_reset(&car, &config);
    simulate(&car, &config, controls, 4.0f);
    check("stationary car remains stable on flat ground", car.speed_kmh < 0.5f);
    check("four suspension corners carry the car",
        car.wheels[0].normal_load_n > 1000.0f && car.wheels[1].normal_load_n > 1000.0f
        && car.wheels[2].normal_load_n > 1000.0f && car.wheels[3].normal_load_n > 1000.0f);

    KixVehicleState transfer_car;
    KixVehicleInput transfer_input = { 0 };
    const float static_front_load = config.mass_kg * config.gravity_m_s2
        * config.front_weight_fraction;
    const float static_rear_load = config.mass_kg * config.gravity_m_s2
        * (1.0f - config.front_weight_fraction);
    kix_vehicle_reset(&transfer_car, &config);
    transfer_input.throttle = 1.0f;
    simulate(&transfer_car, &config, transfer_input, 1.0f);
    printf(
        "DEBUG acceleration %.3f m/s2 front %.1f rear %.1f static-front %.1f static-rear %.1f speed %.1f km/h\\n",
        (double)transfer_car.longitudinal_acceleration_m_s2,
        (double)(transfer_car.wheels[0].normal_load_n + transfer_car.wheels[1].normal_load_n),
        (double)(transfer_car.wheels[2].normal_load_n + transfer_car.wheels[3].normal_load_n),
        (double)static_front_load, (double)static_rear_load,
        (double)transfer_car.speed_kmh);
    check(
        "rear axle gains load above static distribution during acceleration",
        transfer_car.wheels[2].normal_load_n + transfer_car.wheels[3].normal_load_n
            > static_rear_load + 40.0f);
    check(
        "front axle unloads during acceleration",
        transfer_car.wheels[0].normal_load_n + transfer_car.wheels[1].normal_load_n
            < static_front_load - 40.0f);

    transfer_input.throttle = 0.0f;
    transfer_input.brake = 1.0f;
    simulate(&transfer_car, &config, transfer_input, 0.35f);
    check(
        "front axle gains load above static distribution during braking",
        transfer_car.wheels[0].normal_load_n + transfer_car.wheels[1].normal_load_n
            > static_front_load + 40.0f);

    controls.throttle = 1.0f;
    simulate(&car, &config, controls, 5.0f);
    check("rear-wheel drive accelerates the car", car.speed_kmh > 18.0f);
    check("automatic gearbox changes up from first gear", car.gear >= 2);
    check("engine RPM stays in its configured range",
        car.engine_rpm >= config.engine_idle_rpm && car.engine_rpm <= config.engine_redline_rpm);

    controls.steering = 0.65f;
    simulate(&car, &config, controls, 2.5f);
    check("front steering creates a yaw response", fabsf(car.yaw_rad) > 0.03f);
    check("Ackermann steering angles differ across the front axle",
        fabsf(car.wheels[0].steer_angle_rad - car.wheels[1].steer_angle_rad) > 0.001f);

    const float speed_before_braking = car.speed_kmh;
    controls.throttle = 0.0f;
    controls.steering = 0.0f;
    controls.brake = 1.0f;
    simulate(&car, &config, controls, 2.0f);
    check("service brakes reduce vehicle speed", car.speed_kmh < speed_before_braking * 0.70f);
    check(
        "all four wheels retain separate contact and spring states",
        car.wheels[0].in_contact && car.wheels[1].in_contact
            && car.wheels[2].in_contact && car.wheels[3].in_contact);
    check("simulation state remains finite", finite_state(&car));

    printf("physics checks: %d passed, %d failed\n", checks - failures, failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
