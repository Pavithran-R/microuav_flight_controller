#pragma once

#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace uav::flight {

// ---------------------------------------------------------------------------
// M03: Mission & Route Management (10 Hz, Mission task)
// Bounded fixed-capacity route validation, nominal reference generation,
// and persistence-confirmed inspection capture state machine.
// ---------------------------------------------------------------------------

struct Waypoint {
    domain::Vec3f pos_ned_m{};
    float yaw_rad{0.0f};
    float max_speed_mps{1.2f};
    float acceptance_radius_m{0.45f};
    std::uint16_t target_id{0};
    bool capture_image{false};
};

class MissionManager {
public:
    static constexpr std::size_t kMaxWaypoints = 16u;
    static constexpr std::uint8_t kDefaultMaxCaptureAttempts = 2u;

    void reset() noexcept {
        route_ = {};
        bounds_ = {};
        count_ = 0u;
        active_idx_ = 0u;
        seq_ = 0u;
        captures_confirmed_ = 0u;
        captures_failed_ = 0u;
        capture_failures_for_wp_ = 0u;
        route_valid_ = false;
        completed_ = false;
        capture_done_for_wp_ = false;
        capture_skipped_for_wp_ = false;
    }

    void set_capture_retry_policy(std::uint8_t max_attempts,
                                  bool skip_when_exhausted) noexcept {
        max_capture_attempts_ = (max_attempts > 0u) ? max_attempts : 1u;
        skip_on_capture_exhausted_ = skip_when_exhausted;
    }

    bool load_route(const Waypoint* wps,
                    std::size_t count,
                    const domain::MissionBoundsConfig& bounds = {}) noexcept {
        if (wps == nullptr || count == 0u || count > kMaxWaypoints) {
            return false;
        }
        if (!std::isfinite(bounds.max_corridor_radius_m) ||
            !std::isfinite(bounds.min_altitude_agl_m) ||
            !std::isfinite(bounds.max_altitude_agl_m) ||
            !std::isfinite(bounds.max_route_extent_m) ||
            bounds.max_corridor_radius_m <= 0.0f ||
            bounds.min_altitude_agl_m < 0.0f ||
            bounds.max_altitude_agl_m <= bounds.min_altitude_agl_m ||
            bounds.max_route_extent_m <= 0.0f) {
            return false;
        }

        for (std::size_t i = 0; i < count; ++i) {
            const Waypoint& wp = wps[i];
            if (!domain::is_finite_vec3(wp.pos_ned_m) ||
                !std::isfinite(wp.yaw_rad) ||
                !std::isfinite(wp.max_speed_mps) ||
                !std::isfinite(wp.acceptance_radius_m)) {
                return false;
            }
            if (wp.max_speed_mps <= 0.0f || wp.acceptance_radius_m <= 0.0f) {
                return false;
            }
            const float alt_agl_m = -wp.pos_ned_m.z;
            if (alt_agl_m < bounds.min_altitude_agl_m ||
                alt_agl_m > bounds.max_altitude_agl_m) {
                return false;
            }
            const float horiz_extent_m = std::sqrt(wp.pos_ned_m.x * wp.pos_ned_m.x +
                                                   wp.pos_ned_m.y * wp.pos_ned_m.y);
            if (horiz_extent_m > bounds.max_route_extent_m) {
                return false;
            }
        }

        for (std::size_t i = 0; i < count; ++i) {
            route_[i] = wps[i];
        }
        bounds_ = bounds;
        count_ = count;
        active_idx_ = 0u;
        route_valid_ = true;
        completed_ = false;
        capture_done_for_wp_ = false;
        capture_skipped_for_wp_ = false;
        capture_failures_for_wp_ = 0u;
        captures_confirmed_ = 0u;
        captures_failed_ = 0u;
        return true;
    }

    // Advances capture completion flag ONLY on CaptureOutcome::Persisted.
    // Non-persisted outcomes increment failure counters and allow retry up to
    // max_capture_attempts_ before skipping (when skip_on_capture_exhausted_ is true).
    void notify_capture_result(const domain::CameraCaptureResult& res) noexcept {
        if (!route_valid_ || completed_ || active_idx_ >= count_) {
            return;
        }
        if (route_[active_idx_].target_id != res.target_id) {
            return;
        }
        if (capture_done_for_wp_ || capture_skipped_for_wp_) {
            return;
        }

        if (res.outcome == domain::CaptureOutcome::Persisted) {
            capture_done_for_wp_ = true;
            capture_failures_for_wp_ = 0u;
            ++captures_confirmed_;
        } else {
            ++captures_failed_;
            if (capture_failures_for_wp_ < 255u) {
                ++capture_failures_for_wp_;
            }
            if (skip_on_capture_exhausted_ &&
                capture_failures_for_wp_ >= max_capture_attempts_) {
                capture_skipped_for_wp_ = true;
            }
        }
    }

    domain::NominalReference update(const domain::VehicleState& state,
                                    const domain::ModeDirective& mode,
                                    domain::TimeUs now_us) noexcept {
        domain::NominalReference out{};
        out.ref.header.sample_time_us = now_us;
        out.ref.header.publish_time_us = now_us;
        out.ref.header.sequence = ++seq_;
        out.ref.header.frame_id = domain::FrameId::LocalNed;
        out.ref.header.source_id = domain::SourceId::M03Mission;
        out.ref.reference_id = static_cast<std::uint32_t>(active_idx_ + 1u);
        out.ref.mode_epoch = mode.mode_epoch;
        out.ref.state_reset_epoch = state.state_reset_epoch;

        if (!route_valid_ || completed_ || mode.mission_permitted == 0u ||
            (state.header.validity_flags & domain::kValid) == 0u ||
            !domain::is_finite_vec3(state.pos_ned_m)) {
            return out; // validity_flags == 0
        }

        const Waypoint& wp = route_[active_idx_];
        const float dx = wp.pos_ned_m.x - state.pos_ned_m.x;
        const float dy = wp.pos_ned_m.y - state.pos_ned_m.y;
        const float dz = wp.pos_ned_m.z - state.pos_ned_m.z;
        const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);

        if (dist <= wp.acceptance_radius_m) {
            if (wp.capture_image && !capture_done_for_wp_ && !capture_skipped_for_wp_) {
                if (capture_failures_for_wp_ < max_capture_attempts_) {
                    out.capture_requested = 1u;
                }
            } else {
                ++active_idx_;
                capture_done_for_wp_ = false;
                capture_skipped_for_wp_ = false;
                capture_failures_for_wp_ = 0u;
                if (active_idx_ >= count_) {
                    completed_ = true;
                    return out;
                }
            }
        }

        const Waypoint& cur = route_[active_idx_];
        const float cx = cur.pos_ned_m.x - state.pos_ned_m.x;
        const float cy = cur.pos_ned_m.y - state.pos_ned_m.y;
        const float cz = cur.pos_ned_m.z - state.pos_ned_m.z;
        const float d = std::sqrt(cx * cx + cy * cy + cz * cz);
        const float spd = (d > 1e-3f) ? std::min(cur.max_speed_mps, d * 1.2f) : 0.0f;

        out.ref.header.validity_flags = domain::kValid;
        out.ref.valid_until_us = now_us + 250'000u; // 250 ms nominal lease
        out.ref.reference_id = static_cast<std::uint32_t>(active_idx_ + 1u);
        out.pos_ned_m = cur.pos_ned_m;
        if (d > 1e-3f) {
            out.vel_ned_mps = {cx / d * spd, cy / d * spd, cz / d * spd};
        }
        out.yaw_rad = cur.yaw_rad;
        out.max_speed_mps = cur.max_speed_mps;
        out.corridor_radius_m = std::min(2.0f, bounds_.max_corridor_radius_m);
        out.segment_id = static_cast<std::uint16_t>(active_idx_);
        out.target_id = cur.target_id;
        return out;
    }

    bool route_valid() const noexcept { return route_valid_; }
    bool completed() const noexcept { return completed_; }
    std::size_t active_index() const noexcept { return active_idx_; }
    std::size_t waypoint_count() const noexcept { return count_; }
    std::uint32_t captures_confirmed() const noexcept { return captures_confirmed_; }
    std::uint32_t captures_failed() const noexcept { return captures_failed_; }
    bool capture_exhausted() const noexcept {
        return capture_failures_for_wp_ >= max_capture_attempts_;
    }

private:
    std::array<Waypoint, kMaxWaypoints> route_{};
    domain::MissionBoundsConfig bounds_{};
    std::size_t count_{0};
    std::size_t active_idx_{0};
    std::uint32_t seq_{0};
    std::uint32_t captures_confirmed_{0};
    std::uint32_t captures_failed_{0};
    std::uint8_t max_capture_attempts_{kDefaultMaxCaptureAttempts};
    std::uint8_t capture_failures_for_wp_{0};
    bool skip_on_capture_exhausted_{true};
    bool route_valid_{false};
    bool completed_{false};
    bool capture_done_for_wp_{false};
    bool capture_skipped_for_wp_{false};
};

} // namespace uav::flight
