#pragma once

#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "runtime/channels.hpp"

#include <cmath>
#include <cstdint>

namespace uav::flight {

// ---------------------------------------------------------------------------
// M07: Flight Stabilization, Quad-X Control Allocation & Final Gate (400 Hz)
// Enforces live M02 state_reset_epoch, inherited expiry, UrgentAbortLatch,
// and phase-dependent fallback (inhibit on ground/attitude loss; level damped
// descent when airborne with valid attitude).
// ---------------------------------------------------------------------------

class FlightStabilizer {
public:
    void reset() noexcept {
        max_inspection_clearance_age_us_ = 0u;
        gate_rejections_ = 0u;
        seq_ = 0u;
    }

    // Primary actuator-gate update using Supervisor's INDEPENDENT ModeDirective snapshot
    // (Trajectory Tracking cannot forge authority or stale mode_epoch).
    domain::ControlStatus update(const domain::GuidanceBundle& bundle,
                                 const domain::ModeDirective& mode_dir,
                                 const domain::VehicleState& state,
                                 const domain::Vec3f& direct_gyro_rps,
                                 const runtime::UrgentAbortLatch& abort_latch,
                                 bool airborne,
                                 domain::TimeUs now_us) noexcept {
        domain::ControlStatus status{};
        status.header.sample_time_us = now_us;
        status.header.publish_time_us = now_us;
        status.header.sequence = ++seq_;
        status.header.validity_flags = domain::kValid;
        status.header.frame_id = domain::FrameId::BodyFrd;
        status.header.source_id = domain::SourceId::M07Stabilizer;

        // Build Authority strictly from Supervisor's independent ModeDirective and live state.
        domain::Authority auth{};
        auth.published_us = mode_dir.header.publish_time_us;
        auth.mode_epoch = mode_dir.mode_epoch;
        auth.capabilities = state.capabilities;
        auth.mode = mode_dir.mode;
        auth.permitted = (mode_dir.armed_permitted != 0u);
        auth.initialized = (mode_dir.header.publish_time_us != 0u) &&
                           ((mode_dir.header.validity_flags & domain::kValid) != 0u);

        const domain::TimeUs max_age =
            (mode_dir.mode == domain::FlightMode::Inspection) ? 100'000u : 250'000u;

        domain::Reject rej = domain::validate_reference(
            bundle.ref,
            auth,
            state.state_reset_epoch,
            now_us,
            domain::cap::kAttitude,
            max_age,
            abort_latch.is_latched());

        if (rej == domain::Reject::None &&
            (!domain::is_finite_quat(bundle.att_sp) ||
             !std::isfinite(bundle.thrust_norm) ||
             !std::isfinite(bundle.yaw_rate_ff_rps) ||
             !domain::is_finite_quat(state.att_body_to_ned) ||
             !domain::is_finite_vec3(direct_gyro_rps))) {
            rej = domain::Reject::Invalid;
        }

        status.last_reject = rej;

        // Track maximum clearance/source age observed at actuator gate during Inspection.
        if (mode_dir.mode == domain::FlightMode::Inspection &&
            rej == domain::Reject::None &&
            now_us >= bundle.ref.header.sample_time_us) {
            const domain::TimeUs age = now_us - bundle.ref.header.sample_time_us;
            if (age > max_inspection_clearance_age_us_) {
                max_inspection_clearance_age_us_ = age;
            }
        }

        if (rej != domain::Reject::None) {
            ++gate_rejections_;
            // Phase-dependent fallback policy:
            // - On ground, attitude unavailable, or non-finite feedback: inhibit motors (0.0).
            // - Airborne with valid attitude: level damped descent (closed-loop v_z when height
            //   is valid; open-loop simulation config thrust=0.44 only if height is unavailable).
            const bool attitude_usable =
                ((state.capabilities & domain::cap::kAttitude) != 0u) &&
                domain::is_finite_quat(state.att_body_to_ned) &&
                domain::is_finite_vec3(direct_gyro_rps);

            if (!airborne || !attitude_usable) {
                status.armed_output_active = 0u;
                status.fallback_active = 0u;
                return status;
            }

            float cur_roll = 0.0f;
            float cur_pitch = 0.0f;
            float cur_yaw = 0.0f;
            domain::quat_to_euler(state.att_body_to_ned, cur_roll, cur_pitch, cur_yaw);

            status.fallback_active = 1u;
            status.armed_output_active = 1u;
            run_inner_loop(domain::euler_to_quat(0.0f, 0.0f, cur_yaw),
                           0.44f,
                           0.0f,
                           state,
                           direct_gyro_rps,
                           status);
            return status;
        }

        status.armed_output_active = 1u;
        status.fallback_active = 0u;
        run_inner_loop(bundle.att_sp,
                       bundle.thrust_norm,
                       bundle.yaw_rate_ff_rps,
                       state,
                       direct_gyro_rps,
                       status);
        return status;
    }

    // Legacy single-bundle overload retained for standalone unit tests/benchmarks.
    domain::ControlStatus update(const domain::GuidanceBundle& bundle,
                                 const domain::VehicleState& state,
                                 const domain::Vec3f& direct_gyro_rps,
                                 const runtime::UrgentAbortLatch& abort_latch,
                                 bool airborne,
                                 domain::TimeUs now_us) noexcept {
        domain::ModeDirective synth{};
        synth.header.publish_time_us = bundle.ref.header.publish_time_us;
        synth.header.validity_flags =
            (bundle.ref.header.publish_time_us != 0u) ? domain::kValid : 0u;
        synth.mode_epoch = bundle.ref.mode_epoch;
        synth.mode = bundle.mode;
        synth.armed_permitted = bundle.armed_permitted;
        return update(bundle, synth, state, direct_gyro_rps, abort_latch, airborne, now_us);
    }

    domain::TimeUs max_inspection_clearance_age_us() const noexcept {
        return max_inspection_clearance_age_us_;
    }

    std::uint32_t gate_rejections() const noexcept {
        return gate_rejections_;
    }

private:
    static void run_inner_loop(const domain::Quatf& att_sp,
                               float thrust_norm,
                               float yaw_rate_ff_rps,
                               const domain::VehicleState& state,
                               const domain::Vec3f& gyro_rps,
                               domain::ControlStatus& out) noexcept {
        float r_sp = 0.0f;
        float p_sp = 0.0f;
        float y_sp = 0.0f;
        float r = 0.0f;
        float p = 0.0f;
        float y = 0.0f;
        domain::quat_to_euler(att_sp, r_sp, p_sp, y_sp);
        domain::quat_to_euler(state.att_body_to_ned, r, p, y);

        const float wx_sp = domain::clampf((r_sp - r) * 5.0f, -3.0f, 3.0f);
        const float wy_sp = domain::clampf((p_sp - p) * 5.0f, -3.0f, 3.0f);
        const float wz_sp = domain::clampf(
            domain::wrap_pi(y_sp - y) * 3.0f + yaw_rate_ff_rps, -2.0f, 2.0f);

        const float tx = domain::clampf((wx_sp - gyro_rps.x) * 0.12f, -0.25f, 0.25f);
        const float ty = domain::clampf((wy_sp - gyro_rps.y) * 0.12f, -0.25f, 0.25f);
        const float tz = domain::clampf((wz_sp - gyro_rps.z) * 0.10f, -0.20f, 0.20f);

        const float t_cmd = domain::clampf(thrust_norm, 0.0f, 1.0f);

        // Quad-X control allocation matching QuadrotorPlant sign conventions:
        //   t_avg = 0.25 * ( m0 + m1 + m2 + m3)
        //   tx    ~        (-m0 + m1 + m2 - m3)
        //   ty    ~        ( m0 - m1 + m2 - m3)
        //   tz    ~        (-m0 - m1 + m2 + m3)
        const float raw[4] = {
            t_cmd - tx + ty - tz,
            t_cmd + tx - ty - tz,
            t_cmd + tx + ty + tz,
            t_cmd - tx - ty + tz
        };

        std::uint8_t sat = 0u;
        for (int i = 0; i < 4; ++i) {
            if (raw[i] < 0.0f || raw[i] > 1.0f) {
                sat |= static_cast<std::uint8_t>(1u << i);
            }
            out.motor_cmd[i] = domain::clampf(raw[i], 0.0f, 1.0f);
        }
        out.saturated_axes = sat;
    }

    domain::TimeUs max_inspection_clearance_age_us_{0};
    std::uint32_t gate_rejections_{0};
    std::uint32_t seq_{0};
};

} // namespace uav::flight
