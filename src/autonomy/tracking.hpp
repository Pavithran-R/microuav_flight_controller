#pragma once

#include "domain/messages.hpp"

#include <cmath>
#include <cstdint>

namespace uav::autonomy {

// ---------------------------------------------------------------------------
// M06: Cascaded Trajectory Tracker (50 Hz, Guidance task after M08)
//
// Implements cascaded P-position -> PI-velocity tracking with M07 actuator
// saturation anti-windup (ctrl_status.saturated_axes), safe 160 ms level-hover
// epoch-transition handoff on entering Inspection while slower 10 Hz Mission /
// 25 Hz Avoidance refresh to the new mode_epoch, and strict inherited expiry
// propagation into the coherent GuidanceBundle.
// ---------------------------------------------------------------------------

class TrajectoryTracker {
public:
    static constexpr domain::TimeUs kGuidanceLeaseUs = 40'000u;  // 40 ms @ 50 Hz
    static constexpr domain::TimeUs kHandoffWindowUs = 160'000u; // 160 ms epoch handoff
    static constexpr float kStepDtS                  = 0.02f;    // 50 Hz

    void reset() noexcept {
        vel_int_          = {};
        mode_enter_us_    = 0u;
        last_mode_epoch_  = 0u;
        last_reset_epoch_ = 0u;
        seq_              = 0u;
    }

    domain::GuidanceBundle update(const domain::LocalReference& local_ref,
                                  const domain::VehicleState& state,
                                  const domain::ModeDirective& mode,
                                  const domain::ControlStatus& ctrl_status,
                                  domain::TimeUs now_us) noexcept {
        domain::GuidanceBundle out{};
        out.ref.header.publish_time_us = now_us;
        out.ref.header.sequence        = ++seq_;
        out.ref.header.frame_id        = domain::FrameId::BodyFrd;
        out.ref.header.source_id       = domain::SourceId::M06Tracking;
        out.ref.mode_epoch             = mode.mode_epoch;
        out.ref.state_reset_epoch      = state.state_reset_epoch;
        out.capabilities               = mode.capabilities;
        out.mode                       = mode.mode;
        out.armed_permitted            = mode.armed_permitted;

        // Reset velocity integrator and mode-entry timestamp on epoch transitions
        if (mode.mode_epoch != last_mode_epoch_ ||
            state.state_reset_epoch != last_reset_epoch_) {
            vel_int_          = {};
            mode_enter_us_    = now_us;
            last_mode_epoch_  = mode.mode_epoch;
            last_reset_epoch_ = state.state_reset_epoch;
        }

        if (mode.armed_permitted == 0u ||
            mode.mode == domain::FlightMode::Disarmed ||
            mode.mode == domain::FlightMode::Initializing ||
            mode.mode == domain::FlightMode::FaultLatched) {
            out.thrust_norm = 0.0f;
            return out;
        }

        if ((state.header.validity_flags & domain::kValid) == 0u ||
            !domain::is_finite_vec3(state.pos_ned_m) ||
            !domain::is_finite_vec3(state.vel_ned_mps)) {
            return out;
        }

        // Armed on ground: low idle spin, level attitude
        if (mode.mode == domain::FlightMode::Armed) {
            out.ref.header.sample_time_us = state.header.sample_time_us;
            out.ref.header.validity_flags = domain::kValid;
            out.ref.valid_until_us        = now_us + kGuidanceLeaseUs;
            out.att_sp                    = domain::euler_to_quat(0.0f, 0.0f, 0.0f);
            out.thrust_norm               = 0.12f;
            return out;
        }

        // Takeoff / Hold / Landing / Degraded generate local vertical/level demands
        if (mode.mode == domain::FlightMode::Takeoff ||
            mode.mode == domain::FlightMode::Landing ||
            mode.mode == domain::FlightMode::Hold ||
            mode.mode == domain::FlightMode::Degraded) {
            float vz_sp = 0.0f;
            if (mode.mode == domain::FlightMode::Takeoff) {
                vz_sp = -0.6f; // Climb in NED (-Z)
            } else if (mode.mode == domain::FlightMode::Landing ||
                       mode.mode == domain::FlightMode::Degraded) {
                vz_sp = 0.45f; // Controlled descent (+Z)
            }
            const float az_cmd = domain::clampf((vz_sp - state.vel_ned_mps.z) * 2.5f, -3.0f, 3.0f);
            float vx_cmd       = 0.0f;
            float vy_cmd       = 0.0f;
            if (mode.mode == domain::FlightMode::Hold &&
                (state.capabilities & domain::cap::kHorizVel) != 0u) {
                vx_cmd = domain::clampf(-state.vel_ned_mps.x * 1.5f, -2.0f, 2.0f);
                vy_cmd = domain::clampf(-state.vel_ned_mps.y * 1.5f, -2.0f, 2.0f);
            }
            out.ref.header.sample_time_us = state.header.sample_time_us;
            out.ref.header.validity_flags = domain::kValid;
            out.ref.valid_until_us        = now_us + kGuidanceLeaseUs;
            out.att_sp                    = accel_to_att(vx_cmd, vy_cmd, 0.0f);
            out.thrust_norm               = domain::clampf(0.50f - az_cmd * 0.045f, 0.15f, 0.85f);
            return out;
        }

        // Inspection mode requires valid, non-expired LocalReference with matching epochs.
        // During the first 160 ms after entering Inspection (while 10 Hz Mission and
        // 25 Hz Avoidance refresh to the new mode_epoch), hold level hover smoothly
        // instead of triggering an emergency gate rejection.
        const bool local_ref_ok =
            ((local_ref.ref.header.validity_flags & domain::kValid) != 0u) &&
            (local_ref.ref.valid_until_us > now_us) &&
            (local_ref.ref.mode_epoch == mode.mode_epoch) &&
            (local_ref.ref.state_reset_epoch == state.state_reset_epoch) &&
            domain::is_finite_vec3(local_ref.pos_ned_m) &&
            domain::is_finite_vec3(local_ref.vel_ned_mps) &&
            domain::is_finite_vec3(local_ref.acc_ff_mps2) &&
            std::isfinite(local_ref.yaw_rad) &&
            std::isfinite(local_ref.yaw_rate_ff_rps);

        if (!local_ref_ok) {
            constexpr std::uint32_t kHandoffCaps =
                domain::cap::kAttitude | domain::cap::kHorizVel | domain::cap::kHeight;
            if (local_ref.ref.state_reset_epoch == state.state_reset_epoch &&
                now_us >= mode_enter_us_ &&
                (now_us - mode_enter_us_) <= kHandoffWindowUs &&
                (state.capabilities & kHandoffCaps) == kHandoffCaps) {
                const float vx_cmd = domain::clampf(-state.vel_ned_mps.x * 1.5f, -1.5f, 1.5f);
                const float vy_cmd = domain::clampf(-state.vel_ned_mps.y * 1.5f, -1.5f, 1.5f);
                const float az_cmd = domain::clampf(-state.vel_ned_mps.z * 2.2f, -2.5f, 2.5f);
                out.ref.header.sample_time_us = state.header.sample_time_us;
                out.ref.header.validity_flags = domain::kValid;
                out.ref.valid_until_us        = now_us + kGuidanceLeaseUs;
                out.att_sp                    = accel_to_att(vx_cmd, vy_cmd, 0.0f);
                out.thrust_norm               = domain::clampf(0.50f - az_cmd * 0.045f, 0.15f, 0.85f);
                return out;
            }
            return out; // validity_flags == 0 -> Fast task enters local fallback
        }

        // Cascaded P-position -> PI-velocity controller
        const float vx_sp = domain::clampf(
            local_ref.vel_ned_mps.x + 0.6f * (local_ref.pos_ned_m.x - state.pos_ned_m.x),
            -2.0f, 2.0f);
        const float vy_sp = domain::clampf(
            local_ref.vel_ned_mps.y + 0.6f * (local_ref.pos_ned_m.y - state.pos_ned_m.y),
            -2.0f, 2.0f);
        const float vz_sp = domain::clampf(
            local_ref.vel_ned_mps.z + 0.8f * (local_ref.pos_ned_m.z - state.pos_ned_m.z),
            -1.0f, 1.0f);

        const float ex = vx_sp - state.vel_ned_mps.x;
        const float ey = vy_sp - state.vel_ned_mps.y;
        const float ez = vz_sp - state.vel_ned_mps.z;

        // Anti-windup gated by M07 actuator saturation feedback
        if ((ctrl_status.saturated_axes & 0x0Fu) == 0u) {
            vel_int_.x = domain::clampf(vel_int_.x + ex * 0.25f * kStepDtS, -1.5f, 1.5f);
            vel_int_.y = domain::clampf(vel_int_.y + ey * 0.25f * kStepDtS, -1.5f, 1.5f);
            vel_int_.z = domain::clampf(vel_int_.z + ez * 0.25f * kStepDtS, -1.5f, 1.5f);
        }

        const float ax = domain::clampf(local_ref.acc_ff_mps2.x + 1.8f * ex + vel_int_.x, -3.0f, 3.0f);
        const float ay = domain::clampf(local_ref.acc_ff_mps2.y + 1.8f * ey + vel_int_.y, -3.0f, 3.0f);
        const float az = domain::clampf(local_ref.acc_ff_mps2.z + 2.2f * ez + vel_int_.z, -3.0f, 3.0f);

        // Inherit upstream clearance/local expiry without extending it
        out.ref.header.sample_time_us = local_ref.ref.header.sample_time_us;
        out.ref.header.validity_flags = domain::kValid;
        out.ref.valid_until_us =
            domain::downstream_expiry(local_ref.ref.valid_until_us, now_us + kGuidanceLeaseUs);
        out.ref.reference_id = local_ref.ref.reference_id;
        out.att_sp           = accel_to_att(ax, ay, local_ref.yaw_rad);
        out.thrust_norm      = domain::clampf(0.50f - az * 0.045f, 0.15f, 0.85f);
        out.yaw_rate_ff_rps  = local_ref.yaw_rate_ff_rps;
        return out;
    }

private:
    static domain::Quatf accel_to_att(float ax_ned, float ay_ned, float yaw_rad) noexcept {
        const float cy    = std::cos(yaw_rad);
        const float sy    = std::sin(yaw_rad);
        const float ax_b  = ax_ned * cy + ay_ned * sy;
        const float ay_b  = -ax_ned * sy + ay_ned * cy;
        const float pitch = domain::clampf(-ax_b / domain::kGravity, -0.35f, 0.35f);
        const float roll  = domain::clampf( ay_b / domain::kGravity, -0.35f, 0.35f);
        return domain::euler_to_quat(roll, pitch, yaw_rad);
    }

    domain::Vec3f vel_int_{};
    domain::TimeUs mode_enter_us_{0u};
    std::uint32_t last_mode_epoch_{0u};
    std::uint32_t last_reset_epoch_{0u};
    std::uint32_t seq_{0u};
};

} // namespace uav::autonomy
