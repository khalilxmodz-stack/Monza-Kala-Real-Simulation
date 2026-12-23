#include "monza/vehicle.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define KIX_PI 3.14159265358979323846f
#define KIX_HALF_PI 1.57079632679489661923f
#define KIX_FIXED_STEP (1.0f / 120.0f)
#define KIX_MAX_FRAME_DT 0.10f
#define KIX_EPSILON 0.001f

enum {
    WHEEL_FRONT_LEFT = 0,
    WHEEL_FRONT_RIGHT = 1,
    WHEEL_REAR_LEFT = 2,
    WHEEL_REAR_RIGHT = 3
};

static float clampf_local(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static float signf_local(float value)
{
    return (value > 0.0f) - (value < 0.0f);
}

static float squaref_local(float value)
{
    return value * value;
}

static void wheel_position_local(
    const KixVehicleConfig *config, int wheel, float *x, float *z)
{
    const float front_x = config->front_track_m * 0.5f;
    const float rear_x = config->rear_track_m * 0.5f;
    const float front_z = config->wheelbase_m * (1.0f - config->front_weight_fraction);
    const float rear_z = config->wheelbase_m * config->front_weight_fraction;

    switch (wheel) {
    case WHEEL_FRONT_LEFT:  *x = -front_x; *z = front_z; break;
    case WHEEL_FRONT_RIGHT: *x =  front_x; *z = front_z; break;
    case WHEEL_REAR_LEFT:   *x = -rear_x;  *z = -rear_z; break;
    default:               *x =  rear_x;  *z = -rear_z; break;
    }
}

static float engine_torque_at_rpm(const KixVehicleConfig *config, float rpm)
{
    const float fraction = clampf_local(rpm / config->engine_redline_rpm, 0.0f, 1.0f);
    /* A deliberately smooth naturally-aspirated torque curve for the first drivetrain pass. */
    return config->engine_peak_torque_nm * (0.78f + 0.22f * sinf(fraction * KIX_HALF_PI));
}

void kix_vehicle_default_config(KixVehicleConfig *config)
{
    if (config == NULL) return;
    memset(config, 0, sizeof(*config));

    /* Tuned around the larger, scaled off-road buggy that replaces the E30. */
    config->mass_kg = 1480.0f;
    config->wheelbase_m = 3.28f;
    config->front_track_m = 2.55f;
    config->rear_track_m = 2.55f;
    config->tire_radius_m = 0.40f;
    config->wheel_inertia = 1.80f;

    config->suspension_rest_m = 0.42f;
    config->spring_rate_n_m = 38000.0f;
    config->damper_n_s_m = 4300.0f;
    config->suspension_static_compression_m = config->suspension_rest_m
        - ((0.82f - 0.15f) - config->tire_radius_m);
    config->center_of_gravity_height_m = 0.68f;
    config->front_weight_fraction = 0.50f;
    config->suspension_max_compression_m = 0.22f;
    config->suspension_max_droop_m = 0.18f;

    config->engine_peak_torque_nm = 280.0f;
    config->engine_idle_rpm = 900.0f;
    config->engine_redline_rpm = 6200.0f;
    config->shift_up_rpm = 5800.0f;
    config->shift_down_rpm = 1800.0f;
    config->final_drive = 4.10f;
    config->drivetrain_efficiency = 0.88f;
    config->max_brake_torque_nm = 2400.0f;

    config->tire_mu = 1.16f;
    config->tire_longitudinal_stiffness = 26000.0f;
    config->tire_lateral_stiffness = 39000.0f;
    config->rolling_resistance = 0.018f;
    config->drag_area_m2 = 0.92f;
    config->max_steer_rad = 0.52f;
    config->gravity_m_s2 = 9.81f;

    config->gear_ratios[0] = 3.42f;
    config->gear_ratios[1] = 2.14f;
    config->gear_ratios[2] = 1.46f;
    config->gear_ratios[3] = 1.00f;
    config->gear_ratios[4] = 0.83f;
}

void kix_vehicle_reset(KixVehicleState *state, const KixVehicleConfig *config)
{
    if (state == NULL || config == NULL) return;
    memset(state, 0, sizeof(*state));
    state->body_height_m = 0.82f;
    state->gear = 1;
    state->engine_rpm = config->engine_idle_rpm;
    const float initial_compression = config->suspension_rest_m
        - ((state->body_height_m - 0.15f) - config->tire_radius_m);
    for (int i = 0; i < KIX_VEHICLE_WHEELS; ++i) {
        const bool front = i == WHEEL_FRONT_LEFT || i == WHEEL_FRONT_RIGHT;
        state->wheels[i].ground_height_m = 0.0f;
        state->wheels[i].in_contact = true;
        state->wheels[i].suspension_compression_m = initial_compression;
        state->wheels[i].normal_load_n = config->mass_kg
            * config->gravity_m_s2
            * (front ? config->front_weight_fraction
                     : 1.0f - config->front_weight_fraction) * 0.5f;
    }
}

static void update_suspension(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    float dt,
    KixGroundHeightFn ground_height,
    void *ground_user,
    float wheel_x[KIX_VEHICLE_WHEELS],
    float wheel_z[KIX_VEHICLE_WHEELS])
{
    const float total_weight = config->mass_kg * config->gravity_m_s2;
    float total_load = 0.0f;

    const float front_z =
        config->wheelbase_m * (1.0f - config->front_weight_fraction);
    const float rear_z = config->wheelbase_m * config->front_weight_fraction;
    const float half_front_track = config->front_track_m * 0.5f;
    const float half_rear_track = config->rear_track_m * 0.5f;

    /* A sprung-mass pitch/roll oscillator follows acceleration, resisted by all four springs. */
    const float pitch_stiffness = 2.0f * config->spring_rate_n_m
        * (squaref_local(front_z) + squaref_local(rear_z));
    const float roll_stiffness = 2.0f * config->spring_rate_n_m
        * (squaref_local(half_front_track) + squaref_local(half_rear_track));
    const float pitch_target = clampf_local(
        total_weight * state->longitudinal_acceleration_m_s2
            * config->center_of_gravity_height_m / fmaxf(pitch_stiffness, 1.0f),
        -0.25f, 0.25f);
    const float roll_target = clampf_local(
        -total_weight * state->lateral_acceleration_m_s2
            * config->center_of_gravity_height_m / fmaxf(roll_stiffness, 1.0f),
        -0.25f, 0.25f);

    const float pitch_accel = (pitch_target - state->pitch_rad) * 34.0f
        - state->pitch_rate_rad_s * 11.5f;
    const float roll_accel = (roll_target - state->roll_rad) * 38.0f
        - state->roll_rate_rad_s * 12.5f;
    state->pitch_rate_rad_s += pitch_accel * dt;
    state->roll_rate_rad_s += roll_accel * dt;
    state->pitch_rad += state->pitch_rate_rad_s * dt;
    state->roll_rad += state->roll_rate_rad_s * dt;
    state->pitch_rad = clampf_local(state->pitch_rad, -0.30f, 0.30f);
    state->roll_rad = clampf_local(state->roll_rad, -0.30f, 0.30f);

    for (int i = 0; i < KIX_VEHICLE_WHEELS; ++i) {
        float local_x, local_z;
        wheel_position_local(config, i, &local_x, &local_z);
        wheel_x[i] = state->x_m + local_x * cosf(state->yaw_rad)
            + local_z * sinf(state->yaw_rad);
        wheel_z[i] = state->z_m - local_x * sinf(state->yaw_rad)
            + local_z * cosf(state->yaw_rad);

        float ground = ground_height != NULL
            ? ground_height(wheel_x[i], wheel_z[i], ground_user)
            : 0.0f;
        if (!isfinite(ground))
            ground = -2.0f;

        KixWheelState *wheel = &state->wheels[i];
        wheel->ground_height_m = ground;
        if (ground < -1.0f) {
            wheel->in_contact = false;
            wheel->suspension_velocity_m_s = 0.0f;
            wheel->suspension_compression_m = -config->suspension_max_droop_m;
            wheel->normal_load_n = 0.0f;
            wheel->longitudinal_force_n = 0.0f;
            wheel->lateral_force_n = 0.0f;
            continue;
        }

        wheel->in_contact = true;
        const float anchor_y = state->body_height_m - 0.15f
            + state->pitch_rad * local_z - state->roll_rad * local_x;
        const float spring_length =
            anchor_y - (ground + config->tire_radius_m);
        const float compression = clampf_local(
            config->suspension_rest_m - spring_length,
            -config->suspension_max_droop_m,
            config->suspension_max_compression_m);
        const float compression_velocity =
            (compression - wheel->suspension_compression_m) / dt;
        wheel->suspension_velocity_m_s = compression_velocity;
        wheel->suspension_compression_m = compression;

        const bool front_axle =
            i == WHEEL_FRONT_LEFT || i == WHEEL_FRONT_RIGHT;
        const float axle_fraction = front_axle
            ? config->front_weight_fraction : 1.0f - config->front_weight_fraction;
        const float static_corner_load = total_weight * axle_fraction * 0.5f;

        /* Spring load is measured from static ride-height compression, not added twice. */
        const float spring_force = config->spring_rate_n_m
            * (compression - config->suspension_static_compression_m);
        const float damper_force = config->damper_n_s_m * compression_velocity;
        const float load = static_corner_load + spring_force + damper_force;
        wheel->normal_load_n = clampf_local(
            load, 0.0f, total_weight * 1.7f);
        total_load += wheel->normal_load_n;
    }

    state->vertical_velocity_m_s +=
        (total_load - total_weight) / config->mass_kg * dt;
    state->body_height_m += state->vertical_velocity_m_s * dt;
}
static void step_subframe(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    const KixVehicleInput *input,
    float dt,
    KixGroundHeightFn ground_height,
    void *ground_user,
    KixVehicleSweepSphereFn sweep_sphere,
    void *collision_user)
{
    static const float air_density = 1.225f;
    float wheel_world_x[KIX_VEHICLE_WHEELS];
    float wheel_world_z[KIX_VEHICLE_WHEELS];
    float total_force_x = 0.0f;
    float total_force_z = 0.0f;
    float yaw_moment = 0.0f;
    float driven_speed = 0.0f;
    const float previous_x = state->x_m;
    const float previous_z = state->z_m;

    update_suspension(
        state, config, dt, ground_height, ground_user, wheel_world_x, wheel_world_z);

    /* Rear-wheel drive, as the baseline E30 configuration. */
    driven_speed = 0.5f * (
        state->wheels[WHEEL_REAR_LEFT].angular_speed_rad_s
        + state->wheels[WHEEL_REAR_RIGHT].angular_speed_rad_s);
    const int gear_index = (state->gear >= 1 && state->gear <= KIX_VEHICLE_GEARS)
        ? state->gear - 1 : 0;
    float ratio = config->gear_ratios[gear_index];
    float engine_rpm = fabsf(driven_speed) * ratio * config->final_drive
        * 60.0f / (2.0f * KIX_PI);
    if (engine_rpm < config->engine_idle_rpm) engine_rpm = config->engine_idle_rpm;
    state->engine_rpm = clampf_local(engine_rpm, config->engine_idle_rpm, config->engine_redline_rpm);

    if (state->engine_rpm > config->shift_up_rpm && state->gear < KIX_VEHICLE_GEARS) {
        state->gear++;
    } else if (state->engine_rpm < config->shift_down_rpm && state->gear > 1) {
        state->gear--;
    }
    ratio = config->gear_ratios[state->gear - 1];

    const float engine_torque = engine_torque_at_rpm(config, state->engine_rpm)
        * input->throttle;
    const float axle_torque = engine_torque * ratio * config->final_drive
        * config->drivetrain_efficiency;
    const float drive_torque = axle_torque * 0.5f;

    const float speed = sqrtf(
        squaref_local(state->velocity_lateral_m_s) + squaref_local(state->velocity_forward_m_s));
    const float steer_limit = config->max_steer_rad / (1.0f + speed * 0.035f);
    const float requested_steer = input->steering * steer_limit;
    const float abs_steer = fabsf(requested_steer);
    const float tangent = tanf(abs_steer);
    float inner_angle = abs_steer;
    float outer_angle = abs_steer;
    if (tangent > 0.001f) {
        const float radius = config->wheelbase_m / tangent;
        const float half_track = config->front_track_m * 0.5f;
        inner_angle = atanf(config->wheelbase_m / fmaxf(0.20f, radius - half_track));
        outer_angle = atanf(config->wheelbase_m / (radius + half_track));
    }

    for (int i = 0; i < KIX_VEHICLE_WHEELS; ++i) {
        KixWheelState *wheel = &state->wheels[i];
        float local_x, local_z;
        wheel_position_local(config, i, &local_x, &local_z);

        float steer = 0.0f;
        if (i == WHEEL_FRONT_LEFT) steer = requested_steer < 0.0f ? -inner_angle : outer_angle;
        if (i == WHEEL_FRONT_RIGHT) steer = requested_steer > 0.0f ? inner_angle : -outer_angle;
        wheel->steer_angle_rad = steer;

        /* Velocity at each contact patch includes yaw motion about the body centre. */
        const float point_vx = state->velocity_lateral_m_s + state->yaw_rate_rad_s * local_z;
        const float point_vz = state->velocity_forward_m_s - state->yaw_rate_rad_s * local_x;
        const float wheel_forward_speed =
            point_vx * sinf(steer) + point_vz * cosf(steer);
        const float wheel_lateral_speed =
            point_vx * cosf(steer) - point_vz * sinf(steer);

        const bool rear_driven = (i == WHEEL_REAR_LEFT || i == WHEEL_REAR_RIGHT);
        const float drive = rear_driven ? drive_torque : 0.0f;
        float brake_fraction = input->brake * (rear_driven ? 0.38f : 0.62f);
        if (rear_driven) brake_fraction += input->handbrake * 0.85f;
        brake_fraction = clampf_local(brake_fraction, 0.0f, 1.0f);
        const float brake_torque = brake_fraction * config->max_brake_torque_nm;
        const float direction = fabsf(wheel->angular_speed_rad_s) > 0.05f
            ? signf_local(wheel->angular_speed_rad_s)
            : signf_local(wheel_forward_speed);

        /* Predict wheel speed before calculating slip, avoiding a locked-wheel launch frame. */
        const float predicted_omega = wheel->angular_speed_rad_s
            + (drive - direction * brake_torque) / config->wheel_inertia * dt;
        const float denominator = fmaxf(fabsf(wheel_forward_speed), 1.5f);
        const float slip_ratio = clampf_local(
            (predicted_omega * config->tire_radius_m - wheel_forward_speed) / denominator,
            -3.0f, 3.0f);
        const float slip_angle = atan2f(
            wheel_lateral_speed, fabsf(wheel_forward_speed) + 0.75f);

        const bool front_axle =
            i == WHEEL_FRONT_LEFT || i == WHEEL_FRONT_RIGHT;
        const float static_axle_fraction = front_axle
            ? config->front_weight_fraction : 1.0f - config->front_weight_fraction;
        const float static_corner_load = config->mass_kg
            * config->gravity_m_s2 * static_axle_fraction * 0.5f;
        const float load_ratio = clampf_local(
            wheel->normal_load_n / fmaxf(static_corner_load, 1.0f), 0.35f, 1.8f);
        /* Real tyres are load-sensitive: doubling vertical load gives less than double grip. */
        const float load_sensitive_mu = config->tire_mu * powf(load_ratio, -0.08f);
        float mu_long = load_sensitive_mu;
        float mu_lat = load_sensitive_mu;
        if (rear_driven && input->handbrake > 0.01f)
            mu_lat *= 1.0f - 0.60f * input->handbrake;

        const float max_long = mu_long * wheel->normal_load_n;
        const float max_lat = mu_lat * wheel->normal_load_n;
        float force_long = clampf_local(
            config->tire_longitudinal_stiffness * slip_ratio, -max_long, max_long);
        float force_lat = clampf_local(
            -config->tire_lateral_stiffness * slip_angle, -max_lat, max_lat);

        /* Combined-slip friction ellipse: longitudinal and cornering forces share grip. */
        const float ellipse = sqrtf(
            squaref_local(force_long / fmaxf(max_long, 1.0f))
            + squaref_local(force_lat / fmaxf(max_lat, 1.0f)));
        if (ellipse > 1.0f) {
            force_long /= ellipse;
            force_lat /= ellipse;
        }

        const float body_force_x = force_lat * cosf(steer) + force_long * sinf(steer);
        const float body_force_z = force_long * cosf(steer) - force_lat * sinf(steer);
        total_force_x += body_force_x;
        total_force_z += body_force_z;
        yaw_moment += local_z * body_force_x - local_x * body_force_z;
        /* A small pneumatic trail makes the front tyres self-align instead of letting yaw build forever. */
        if (!rear_driven)
            yaw_moment -= force_lat * 0.055f;

        wheel->longitudinal_force_n = force_long;
        wheel->lateral_force_n = force_lat;
        wheel->slip_ratio = slip_ratio;
        wheel->slip_angle_rad = slip_angle;

        const float brake_sign = fabsf(predicted_omega) > 0.05f
            ? signf_local(predicted_omega) : direction;
        wheel->angular_speed_rad_s = predicted_omega
            - force_long * config->tire_radius_m / config->wheel_inertia * dt;
        if (brake_fraction > 0.0f && fabsf(wheel->angular_speed_rad_s) < 0.4f
            && fabsf(wheel_forward_speed) < 0.25f) {
            wheel->angular_speed_rad_s = 0.0f;
        } else {
            wheel->angular_speed_rad_s -=
                brake_sign * brake_torque / config->wheel_inertia * dt;
        }
        wheel->rotation_rad = fmodf(
            wheel->rotation_rad + wheel->angular_speed_rad_s * dt, 2.0f * KIX_PI);
    }

    /* Aerodynamic drag and rolling resistance act against motion in the body frame. */
    const float drag = 0.5f * air_density * config->drag_area_m2 * speed * speed;
    const float rolling = config->mass_kg * config->gravity_m_s2 * config->rolling_resistance;
    const float drag_x = speed > KIX_EPSILON
        ? (drag + rolling) * state->velocity_lateral_m_s / speed : 0.0f;
    const float drag_z = speed > KIX_EPSILON
        ? (drag + rolling) * state->velocity_forward_m_s / speed : 0.0f;

    const float net_force_x = total_force_x - drag_x;
    const float net_force_z = total_force_z - drag_z;
    state->lateral_acceleration_m_s2 = clampf_local(
        net_force_x / config->mass_kg, -30.0f, 30.0f);
    state->longitudinal_acceleration_m_s2 = clampf_local(
        net_force_z / config->mass_kg, -30.0f, 30.0f);
    /* Convert inertial acceleration into the rotating vehicle-local frame (Coriolis terms). */
    state->velocity_lateral_m_s +=
        (net_force_x / config->mass_kg
         + state->yaw_rate_rad_s * state->velocity_forward_m_s) * dt;
    state->velocity_forward_m_s +=
        (net_force_z / config->mass_kg
         - state->yaw_rate_rad_s * state->velocity_lateral_m_s) * dt;

    const float yaw_inertia = config->mass_kg
        * (squaref_local(config->wheelbase_m) + squaref_local(config->front_track_m)) / 12.0f;
    state->yaw_rate_rad_s += yaw_moment / fmaxf(yaw_inertia, 1.0f) * dt;
    state->yaw_rate_rad_s *= expf(-1.15f * dt);
    state->yaw_rate_rad_s = clampf_local(state->yaw_rate_rad_s, -2.8f, 2.8f);
    state->yaw_rad += state->yaw_rate_rad_s * dt;

    const float cy = cosf(state->yaw_rad);
    const float sy = sinf(state->yaw_rad);
    const float world_vx = state->velocity_lateral_m_s * cy
        + state->velocity_forward_m_s * sy;
    const float world_vz = -state->velocity_lateral_m_s * sy
        + state->velocity_forward_m_s * cy;
    state->x_m += world_vx * dt;
    state->z_m += world_vz * dt;

    if (sweep_sphere != NULL) {
        /* Three overlapping swept spheres approximate the full chassis length, not just its centre. */
        static const float body_offsets[3] = { -1.78f, 0.0f, 1.78f };
        const float previous_yaw = state->yaw_rad - state->yaw_rate_rad_s * dt;
        const float previous_sine = sinf(previous_yaw);
        const float previous_cosine = cosf(previous_yaw);
        const float current_sine = sinf(state->yaw_rad);
        const float current_cosine = cosf(state->yaw_rad);
        float earliest_hit = 1.0f;
        float hit_normal_x = 0.0f;
        float hit_normal_z = 0.0f;
        float hit_penetration = 0.0f;
        bool collided = false;

        for (int sample = 0; sample < 3; ++sample) {
            const float offset = body_offsets[sample];
            const float from_x = previous_x + previous_sine * offset;
            const float from_z = previous_z + previous_cosine * offset;
            const float to_x = state->x_m + current_sine * offset;
            const float to_z = state->z_m + current_cosine * offset;
            float hit_fraction = 1.0f;
            float normal_x = 0.0f;
            float normal_z = 0.0f;
            float penetration = 0.0f;
            if (sweep_sphere(
                    from_x, from_z, to_x, to_z,
                    state->body_height_m, 0.84f, collision_user,
                    &hit_fraction, &normal_x, &normal_z, &penetration)
                && hit_fraction <= earliest_hit) {
                collided = true;
                earliest_hit = clampf_local(hit_fraction, 0.0f, 1.0f);
                hit_normal_x = normal_x;
                hit_normal_z = normal_z;
                hit_penetration = penetration;
            }
        }

        if (collided) {
            state->x_m = previous_x
                + (state->x_m - previous_x) * earliest_hit
                + hit_normal_x * (hit_penetration + 0.025f);
            state->z_m = previous_z
                + (state->z_m - previous_z) * earliest_hit
                + hit_normal_z * (hit_penetration + 0.025f);

            /* Resolve the impact in world space, then return to the car's local frame. */
            const float yaw_cos = cosf(state->yaw_rad);
            const float yaw_sin = sinf(state->yaw_rad);
            float velocity_x = state->velocity_lateral_m_s * yaw_cos
                + state->velocity_forward_m_s * yaw_sin;
            float velocity_z = -state->velocity_lateral_m_s * yaw_sin
                + state->velocity_forward_m_s * yaw_cos;
            const float normal_speed =
                velocity_x * hit_normal_x + velocity_z * hit_normal_z;
            if (normal_speed < 0.0f) {
                const float tangent_x = velocity_x - normal_speed * hit_normal_x;
                const float tangent_z = velocity_z - normal_speed * hit_normal_z;
                velocity_x = -0.06f * normal_speed * hit_normal_x + 0.82f * tangent_x;
                velocity_z = -0.06f * normal_speed * hit_normal_z + 0.82f * tangent_z;
                state->velocity_lateral_m_s =
                    velocity_x * yaw_cos - velocity_z * yaw_sin;
                state->velocity_forward_m_s =
                    velocity_x * yaw_sin + velocity_z * yaw_cos;
                state->yaw_rate_rad_s *= 0.58f;
            }
        }
    }

    /* The chassis floor follows the sampled triangle surface and cannot cross it. */
    if (ground_height != NULL) {
        const float floor = ground_height(state->x_m, state->z_m, ground_user);
        if (isfinite(floor) && floor > -1.0f
            && state->body_height_m - 0.82f < floor) {
            state->body_height_m = floor + 0.82f;
            if (state->vertical_velocity_m_s < 0.0f)
                state->vertical_velocity_m_s = 0.0f;
        }
    }
    /* Terrain elevation is world-space; do not clamp the chassis to a flat 1.5 m band. */
    state->body_height_m = clampf_local(state->body_height_m, -100.0f, 250.0f);
    state->odometer_m += speed * dt;
    state->speed_kmh = sqrtf(
        squaref_local(state->velocity_lateral_m_s)
        + squaref_local(state->velocity_forward_m_s)) * 3.6f;
}

void kix_vehicle_step(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    const KixVehicleInput *input,
    float frame_dt_s,
    KixGroundHeightFn ground_height,
    void *ground_user)
{
    kix_vehicle_step_ex(
        state, config, input, frame_dt_s,
        ground_height, ground_user, NULL, NULL);
}

void kix_vehicle_step_ex(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    const KixVehicleInput *input,
    float frame_dt_s,
    KixGroundHeightFn ground_height,
    void *ground_user,
    KixVehicleSweepSphereFn sweep_sphere,
    void *collision_user)
{
    if (state == NULL || config == NULL || input == NULL
        || !isfinite(frame_dt_s) || frame_dt_s <= 0.0f)
        return;

    KixVehicleInput safe = *input;
    safe.throttle = clampf_local(safe.throttle, 0.0f, 1.0f);
    safe.brake = clampf_local(safe.brake, 0.0f, 1.0f);
    safe.handbrake = clampf_local(safe.handbrake, 0.0f, 1.0f);
    safe.steering = clampf_local(safe.steering, -1.0f, 1.0f);

    const float frame_dt = clampf_local(frame_dt_s, 0.0f, KIX_MAX_FRAME_DT);
    int steps = (int)ceilf(frame_dt / KIX_FIXED_STEP);
    if (steps < 1) steps = 1;
    if (steps > 16) steps = 16;
    const float dt = frame_dt / (float)steps;

    for (int i = 0; i < steps; ++i)
        step_subframe(
            state, config, &safe, dt, ground_height, ground_user,
            sweep_sphere, collision_user);
}
