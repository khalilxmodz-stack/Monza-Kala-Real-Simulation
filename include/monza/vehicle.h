#ifndef MONZA_VEHICLE_H
#define MONZA_VEHICLE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KIX_VEHICLE_WHEELS 4
#define KIX_VEHICLE_GEARS 5

typedef struct {
    float throttle;   /* 0..1 */
    float brake;      /* 0..1 */
    float handbrake;  /* 0..1 */
    float steering;   /* -1..1, negative = left */
} KixVehicleInput;

typedef float (*KixGroundHeightFn)(float world_x, float world_z, void *user);

typedef struct {
    float mass_kg;
    float wheelbase_m;
    float front_track_m;
    float rear_track_m;
    float tire_radius_m;
    float wheel_inertia;
    float suspension_rest_m;
    float spring_rate_n_m;
    float damper_n_s_m;
    float suspension_static_compression_m;
    float center_of_gravity_height_m;
    float front_weight_fraction;
    float suspension_max_compression_m;
    float suspension_max_droop_m;
    float engine_peak_torque_nm;
    float engine_idle_rpm;
    float engine_redline_rpm;
    float shift_up_rpm;
    float shift_down_rpm;
    float final_drive;
    float drivetrain_efficiency;
    float max_brake_torque_nm;
    float tire_mu;
    float tire_longitudinal_stiffness;
    float tire_lateral_stiffness;
    float rolling_resistance;
    float drag_area_m2;
    float max_steer_rad;
    float gravity_m_s2;
    float gear_ratios[KIX_VEHICLE_GEARS];
} KixVehicleConfig;

typedef struct {
    float angular_speed_rad_s;
    float rotation_rad;
    float steer_angle_rad;
    float suspension_compression_m;
    float suspension_velocity_m_s;
    float normal_load_n;
    float slip_ratio;
    float slip_angle_rad;
    float longitudinal_force_n;
    float lateral_force_n;
    float ground_height_m;
    bool in_contact;
} KixWheelState;

typedef struct {
    /* World position in metres; body velocities are in the vehicle's local frame. */
    float x_m;
    float z_m;
    float yaw_rad;
    float velocity_lateral_m_s;
    float velocity_forward_m_s;
    float yaw_rate_rad_s;
    float longitudinal_acceleration_m_s2;
    float lateral_acceleration_m_s2;

    /* Independent vertical body/suspension motion. */
    float body_height_m;
    float vertical_velocity_m_s;
    float pitch_rad;
    float roll_rad;
    float pitch_rate_rad_s;
    float roll_rate_rad_s;

    float engine_rpm;
    float speed_kmh;
    float odometer_m;
    int gear;
    KixWheelState wheels[KIX_VEHICLE_WHEELS];
} KixVehicleState;

void kix_vehicle_default_config(KixVehicleConfig *config);
void kix_vehicle_reset(KixVehicleState *state, const KixVehicleConfig *config);
typedef bool (*KixVehicleSweepSphereFn)(
    float from_x, float from_z,
    float to_x, float to_z,
    float center_y, float radius,
    void *user,
    float *hit_fraction, float *normal_x, float *normal_z,
    float *penetration_m);

void kix_vehicle_step_ex(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    const KixVehicleInput *input,
    float frame_dt_s,
    KixGroundHeightFn ground_height,
    void *ground_user,
    KixVehicleSweepSphereFn sweep_sphere,
    void *collision_user);

void kix_vehicle_step(
    KixVehicleState *state,
    const KixVehicleConfig *config,
    const KixVehicleInput *input,
    float frame_dt_s,
    KixGroundHeightFn ground_height,
    void *ground_user);

#ifdef __cplusplus
}
#endif

#endif
