#pragma once

#include "domain/messages.hpp"
#include "simulation/environments/warehouse.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace uav::sim {

// Ground-truth kinematic and inertial state of the simulated micro-UAV.
struct GroundTruthState {
    domain::TimeUs time_us{0};
    domain::Vec3f pos_ned{};
    domain::Vec3f vel_ned{};
    domain::Vec3f acc_ned{};
    domain::Vec3f accel_body_sf{0.0f, 0.0f, -domain::kGravity}; // Specific force measured by ideal IMU
    float roll{0.0f};
    float pitch{0.0f};
    float yaw{0.0f};
    domain::Vec3f gyro_body_rps{};
    float true_agl_m{0.0f};
    bool airborne{false};
    bool collided{false};
};

// Lightweight deterministic 3D Quad-X rigid-body plant for host SIL simulation.
//
// Physical model and intentional simplifications (non-certification SIL plant):
//  1. Rigid-body point-mass translation with linear aerodynamic drag (-0.6/s horizontal,
//     -1.4/s vertical) and small-angle horizontal thrust projection.
//  2. First-order damped angular rate dynamics around Quad-X torque axes (roll/pitch/yaw)
//     matching M07's motor allocation convention; no gyroscopic coupling or blade flapping.
//  3. Hover collective normalized to 0.50 with symmetric linear thrust scaling (22.0 m/s^2
//     per unit collective delta); no motor lag, rotor downwash, ground effect, or battery sag.
//  4. Ground contact normal force applied at env.floor_elevation_ned(x, y) cancels downward
//     acceleration while resting on floor/pallet so an ideal IMU reads (0, 0, -g).
//  5. Specific force accel_body_sf uses the small-angle yaw-aligned body frame convention
//     matching M02's kinematic propagation; disarmed mid-air states freeze motion rather than
//     simulating uncontrolled ballistic impact.
class QuadrotorPlant {
public:
    static constexpr float kHoverCollective   = 0.50f;
    static constexpr float kThrustGainMps2    = 22.0f;
    static constexpr float kVerticalDragS     = 1.4f;
    static constexpr float kHorizontalDragS   = 0.6f;
    static constexpr float kCollisionRadiusM  = 0.20f;
    static constexpr float kMinAglM           = 0.05f;

    QuadrotorPlant() noexcept = default;

    void reset(const domain::Vec3f& pos_ned = {0.0f, 0.0f, 0.0f},
               float yaw_rad = 0.0f) noexcept {
        truth_ = GroundTruthState{};
        truth_.pos_ned = pos_ned;
        truth_.yaw = domain::wrap_pi(yaw_rad);
        truth_.accel_body_sf = {0.0f, 0.0f, -domain::kGravity};
        truth_.true_agl_m = std::max(kMinAglM, -pos_ned.z);
        truth_.airborne = (pos_ned.z < -0.02f);
        truth_.collided = false;
    }

    void step(const domain::ControlStatus& ctrl,
              float dt_s,
              const WarehouseEnvironment& env,
              domain::TimeUs now_us) noexcept {
        truth_.time_us = now_us;

        const float floor_z = env.floor_elevation_ned(truth_.pos_ned.x, truth_.pos_ned.y);
        if (dt_s <= 0.0f || !std::isfinite(dt_s)) {
            truth_.true_agl_m = std::max(kMinAglM, floor_z - truth_.pos_ned.z);
            return;
        }

        if (ctrl.armed_output_active == 0u) {
            truth_.vel_ned = {};
            truth_.acc_ned = {};
            truth_.gyro_body_rps = {};
            truth_.accel_body_sf = {0.0f, 0.0f, -domain::kGravity};
            if (truth_.pos_ned.z >= (floor_z - 0.02f)) {
                truth_.pos_ned.z = floor_z;
                truth_.roll = 0.0f;
                truth_.pitch = 0.0f;
                truth_.airborne = false;
                truth_.collided = false;
            }
            truth_.true_agl_m = std::max(kMinAglM, floor_z - truth_.pos_ned.z);
            return;
        }

        const float m0 = domain::clampf(ctrl.motor_cmd[0], 0.0f, 1.0f);
        const float m1 = domain::clampf(ctrl.motor_cmd[1], 0.0f, 1.0f);
        const float m2 = domain::clampf(ctrl.motor_cmd[2], 0.0f, 1.0f);
        const float m3 = domain::clampf(ctrl.motor_cmd[3], 0.0f, 1.0f);

        // Inverse Quad-X mixer matching M07 control allocation
        const float t_avg = 0.25f * (m0 + m1 + m2 + m3);
        const float tx    = (-m0 + m1 + m2 - m3);
        const float ty    = ( m0 - m1 + m2 - m3);
        const float tz    = (-m0 - m1 + m2 + m3);

        // Damped angular-rate dynamics
        truth_.gyro_body_rps.x = domain::clampf(
            truth_.gyro_body_rps.x + (tx * 22.0f - truth_.gyro_body_rps.x * 8.0f) * dt_s,
            -4.0f, 4.0f);
        truth_.gyro_body_rps.y = domain::clampf(
            truth_.gyro_body_rps.y + (ty * 22.0f - truth_.gyro_body_rps.y * 8.0f) * dt_s,
            -4.0f, 4.0f);
        truth_.gyro_body_rps.z = domain::clampf(
            truth_.gyro_body_rps.z + (tz * 14.0f - truth_.gyro_body_rps.z * 6.0f) * dt_s,
            -3.0f, 3.0f);

        truth_.roll  = domain::clampf(truth_.roll  + truth_.gyro_body_rps.x * dt_s, -0.55f, 0.55f);
        truth_.pitch = domain::clampf(truth_.pitch + truth_.gyro_body_rps.y * dt_s, -0.55f, 0.55f);
        truth_.yaw   = domain::wrap_pi(truth_.yaw  + truth_.gyro_body_rps.z * dt_s);

        // Translational acceleration in Local NED (hover collective = 0.50)
        float az_ned = -(t_avg - kHoverCollective) * kThrustGainMps2 -
                       truth_.vel_ned.z * kVerticalDragS;
        const float ax_b = -std::sin(truth_.pitch) * domain::kGravity;
        const float ay_b =  std::sin(truth_.roll)  * domain::kGravity;
        const float cy = std::cos(truth_.yaw);
        const float sy = std::sin(truth_.yaw);
        float ax_ned = (ax_b * cy - ay_b * sy) - truth_.vel_ned.x * kHorizontalDragS;
        float ay_ned = (ax_b * sy + ay_b * cy) - truth_.vel_ned.y * kHorizontalDragS;

        // Ground normal force cancels downward acceleration while resting on floor/pallet
        if (truth_.pos_ned.z >= floor_z && az_ned > 0.0f && truth_.vel_ned.z >= 0.0f) {
            az_ned = 0.0f;
            if (!truth_.airborne) {
                ax_ned = 0.0f;
                ay_ned = 0.0f;
                truth_.vel_ned.x = 0.0f;
                truth_.vel_ned.y = 0.0f;
            }
        }

        truth_.acc_ned = {ax_ned, ay_ned, az_ned};
        truth_.vel_ned.x += ax_ned * dt_s;
        truth_.vel_ned.y += ay_ned * dt_s;
        truth_.vel_ned.z += az_ned * dt_s;
        truth_.pos_ned.x += truth_.vel_ned.x * dt_s;
        truth_.pos_ned.y += truth_.vel_ned.y * dt_s;
        truth_.pos_ned.z += truth_.vel_ned.z * dt_s;

        const float floor_z_after = env.floor_elevation_ned(truth_.pos_ned.x, truth_.pos_ned.y);
        if (truth_.pos_ned.z >= floor_z_after) {
            truth_.pos_ned.z = floor_z_after;
            if (truth_.vel_ned.z > 0.0f) {
                truth_.vel_ned.z = 0.0f;
            }
            if (t_avg < 0.48f) {
                truth_.airborne = false;
            }
        } else {
            truth_.airborne = true;
        }

        truth_.true_agl_m = std::max(kMinAglM, floor_z_after - truth_.pos_ned.z);

        // Rotate NED specific force (a_ned - g_ned) into yaw-aligned small-angle body frame
        truth_.accel_body_sf = {
            ax_ned * cy + ay_ned * sy,
            -ax_ned * sy + ay_ned * cy,
            az_ned - domain::kGravity
        };

        // Collision against non-pallet obstacles, room walls, and ceiling while airborne
        // (floor landing surface is handled by ground contact normal force above).
        truth_.collided = truth_.airborne &&
                          (env.min_hazard_clearance(truth_.pos_ned) < kCollisionRadiusM);
    }

    const GroundTruthState& truth() const noexcept { return truth_; }

private:
    GroundTruthState truth_{};
};

} // namespace uav::sim
