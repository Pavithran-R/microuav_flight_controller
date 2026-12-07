#pragma once

#include "domain/config.hpp"
#include "domain/messages.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace uav::autonomy {

// ---------------------------------------------------------------------------
// M05: Bounded Reactive Local Obstacle Avoidance (25 Hz, Avoidance task)
//
// Evaluates 9 fixed bounded candidates (nominal, slowed, +/-26, +/-49, +/-72 deg,
// stop) against the directional clearance model with +/-1 adjacent swept-width
// sector checks, sticky-side hysteresis, C1 acceleration-bounded velocity
// transitions, and strict inherited expiry propagation (downstream publication
// never extends upstream nominal or clearance deadlines).
// ---------------------------------------------------------------------------

class LocalAvoidance {
public:
    static constexpr domain::TimeUs kLocalDeadlineUs = 100'000u;
    static constexpr float kStepDtS                  = 0.04f; // 25 Hz
    static constexpr float kMaxAccelMps2             = 2.5f;

    explicit LocalAvoidance(const domain::AvoidanceConfig& cfg = {}) noexcept
        : cfg_(cfg) {}

    void reset() noexcept {
        last_cmd_vel_   = {};
        last_side_sign_ = 0;
        seq_            = 0u;
    }

    domain::LocalReference update(const domain::VehicleState& state,
                                  const domain::NominalReference& nominal,
                                  const domain::ClearanceModel& clearance,
                                  const domain::ModeDirective& mode,
                                  domain::TimeUs now_us) noexcept {
        domain::LocalReference out{};
        out.ref.header.publish_time_us = now_us;
        out.ref.header.sequence        = ++seq_;
        out.ref.header.frame_id        = domain::FrameId::LocalNed;
        out.ref.header.source_id       = domain::SourceId::M05Avoidance;
        out.ref.reference_id           = nominal.ref.reference_id;
        out.ref.mode_epoch             = mode.mode_epoch;
        out.ref.state_reset_epoch      = state.state_reset_epoch;

        if ((state.header.validity_flags & domain::kValid) == 0u ||
            (nominal.ref.header.validity_flags & domain::kValid) == 0u ||
            (clearance.header.validity_flags & domain::kValid) == 0u ||
            !domain::is_finite_vec3(state.pos_ned_m) ||
            !domain::is_finite_quat(state.att_body_to_ned) ||
            !domain::is_finite_vec3(nominal.pos_ned_m) ||
            !domain::is_finite_vec3(nominal.vel_ned_mps) ||
            !std::isfinite(nominal.yaw_rad) ||
            nominal.ref.state_reset_epoch != state.state_reset_epoch ||
            nominal.ref.mode_epoch != mode.mode_epoch ||
            nominal.ref.valid_until_us <= now_us) {
            out.status = domain::AvoidanceStatus::InvalidInputs;
            return out;
        }

        const domain::TimeUs clearance_expiry =
            clearance.oldest_valid_sample_us + cfg_.clearance_max_age_us;
        if (clearance.oldest_valid_sample_us == 0u ||
            clearance.oldest_valid_sample_us > now_us ||
            clearance_expiry <= now_us) {
            out.status = domain::AvoidanceStatus::InvalidInputs;
            return out;
        }

        // Inherited expiry = min(nominal_expiry, clearance_expiry, now_us + 100 ms)
        // Guarantees downstream publication NEVER extends stale ToF observations.
        const domain::TimeUs inherited_expiry = domain::downstream_expiry(
            domain::earlier(nominal.ref.valid_until_us, clearance_expiry),
            now_us + kLocalDeadlineUs);

        float r   = 0.0f;
        float p   = 0.0f;
        float yaw = 0.0f;
        domain::quat_to_euler(state.att_body_to_ned, r, p, yaw);

        struct Candidate {
            float yaw_offset_rad;
            float speed_scale;
        };
        static constexpr Candidate kCandidates[9] = {
            { 0.00f, 1.00f}, // 0: nominal
            { 0.00f, 0.50f}, // 1: slowed nominal
            { 0.45f, 0.70f}, // 2: right detour (~+26 deg)
            {-0.45f, 0.70f}, // 3: left detour (~-26 deg)
            { 0.85f, 0.55f}, // 4: wide right (~+49 deg)
            {-0.85f, 0.55f}, // 5: wide left (~-49 deg)
            { 1.25f, 0.45f}, // 6: lateral sidestep right (~+72 deg)
            {-1.25f, 0.45f}, // 7: lateral sidestep left (~-72 deg)
            { 0.00f, 0.00f}, // 8: controlled stop in place
        };

        const float raw_nom_spd = std::sqrt(nominal.vel_ned_mps.x * nominal.vel_ned_mps.x +
                                            nominal.vel_ned_mps.y * nominal.vel_ned_mps.y);
        float speed_cap = cfg_.max_cruise_speed_mps;
        if (std::isfinite(nominal.max_speed_mps) && nominal.max_speed_mps > 0.0f) {
            speed_cap = std::min(speed_cap, nominal.max_speed_mps);
        }
        const float nom_spd = domain::clampf(raw_nom_spd, 0.0f, speed_cap);
        const float nom_dir_ned = (raw_nom_spd > 1e-3f)
            ? std::atan2(nominal.vel_ned_mps.y, nominal.vel_ned_mps.x)
            : yaw;

        const float decel_mps2 = std::max(cfg_.conservative_decel_mps2, 0.5f);
        constexpr float kTwoPi = 2.0f * domain::kPi;
        constexpr float kSectorWidth =
            kTwoPi / static_cast<float>(domain::ClearanceModel::kHorizSectors);

        int best_idx    = -1;
        float best_cost = 1e9f;

        for (int i = 0; i < 9; ++i) {
            const float cand_spd  = nom_spd * kCandidates[i].speed_scale;
            const float req_clear = cfg_.vehicle_margin_m +
                                    cand_spd * cfg_.reaction_delay_s +
                                    (cand_spd * cand_spd) / (2.0f * decel_mps2);

            const float body_az = domain::wrap_pi((nom_dir_ned + kCandidates[i].yaw_offset_rad) - yaw);
            const float norm_az = (body_az < 0.0f) ? (body_az + kTwoPi) : body_az;
            const std::size_t sec_idx =
                static_cast<std::size_t>(norm_az / kSectorWidth) %
                domain::ClearanceModel::kHorizSectors;

            const auto& sec = clearance.sectors[sec_idx];
            const auto& sec_l = clearance.sectors[
                (sec_idx + domain::ClearanceModel::kHorizSectors - 1u) %
                domain::ClearanceModel::kHorizSectors];
            const auto& sec_r = clearance.sectors[
                (sec_idx + 1u) % domain::ClearanceModel::kHorizSectors];

            // Unknown is NEVER treated as free for non-zero motion; check candidate
            // sector and +/-1 adjacent swept-width sectors conservatively.
            if (cand_spd > 0.05f) {
                if (sec.state == domain::SectorState::Unknown) continue;
                if (sec.distance_m < req_clear) continue;
                if (sec_l.state == domain::SectorState::Occupied &&
                    sec_l.distance_m < (req_clear * 0.85f)) {
                    continue;
                }
                if (sec_r.state == domain::SectorState::Occupied &&
                    sec_r.distance_m < (req_clear * 0.85f)) {
                    continue;
                }
            } else {
                // Stop candidate still requires no immediate collision in forward sector
                if (sec.state == domain::SectorState::Occupied &&
                    sec.distance_m < (cfg_.vehicle_margin_m * 0.8f)) {
                    continue;
                }
            }

            // Deterministic cost + sticky-side hysteresis (prevents left/right chatter)
            float cost = std::fabs(kCandidates[i].yaw_offset_rad) * 2.0f +
                         (1.0f - kCandidates[i].speed_scale) * 1.5f;
            if (last_side_sign_ != 0 && kCandidates[i].yaw_offset_rad != 0.0f) {
                const int sign = (kCandidates[i].yaw_offset_rad > 0.0f) ? 1 : -1;
                if (sign != last_side_sign_) {
                    cost += 0.4f;
                }
            }
            if (cost < best_cost) {
                best_cost = cost;
                best_idx  = i;
            }
        }

        if (best_idx < 0) {
            out.status = domain::AvoidanceStatus::Infeasible;
            return out;
        }

        const auto& chosen    = kCandidates[best_idx];
        const float spd       = nom_spd * chosen.speed_scale;
        const float dir_ned   = nom_dir_ned + chosen.yaw_offset_rad;
        float cmd_vz          = nominal.vel_ned_mps.z;

        // Vertical clearance gating against overhead ducts/ceilings (sector 16 = up, -Z)
        // and floor/pallets (sector 17 = down, +Z) using dedicated vertical safety margin.
        constexpr float kVertMarginM = 0.45f;
        const auto& up_sec   = clearance.sectors[16u];
        const auto& down_sec = clearance.sectors[17u];
        if (cmd_vz < -0.05f &&
            up_sec.state == domain::SectorState::Occupied &&
            up_sec.distance_m < kVertMarginM) {
            cmd_vz = 0.0f;
        } else if (cmd_vz > 0.05f &&
                   down_sec.state == domain::SectorState::Occupied &&
                   down_sec.distance_m < kVertMarginM) {
            cmd_vz = 0.0f;
        }

        const domain::Vec3f target_vel{
            std::cos(dir_ned) * spd,
            std::sin(dir_ned) * spd,
            cmd_vz
        };

        // Smooth C1 acceleration-bounded velocity transition
        constexpr float kMaxDv = kMaxAccelMps2 * kStepDtS;
        const float dvx = domain::clampf(target_vel.x - last_cmd_vel_.x, -kMaxDv, kMaxDv);
        const float dvy = domain::clampf(target_vel.y - last_cmd_vel_.y, -kMaxDv, kMaxDv);
        const float dvz = domain::clampf(target_vel.z - last_cmd_vel_.z, -kMaxDv, kMaxDv);
        last_cmd_vel_.x += dvx;
        last_cmd_vel_.y += dvy;
        last_cmd_vel_.z += dvz;

        if (chosen.yaw_offset_rad > 0.05f) {
            last_side_sign_ = 1;
        } else if (chosen.yaw_offset_rad < -0.05f) {
            last_side_sign_ = -1;
        } else if (best_idx == 0) {
            last_side_sign_ = 0;
        }

        out.ref.header.sample_time_us = clearance.oldest_valid_sample_us;
        out.ref.header.validity_flags = domain::kValid;
        out.ref.valid_until_us        = inherited_expiry;
        out.pos_ned_m = (best_idx == 0)
            ? nominal.pos_ned_m
            : domain::Vec3f{
                state.pos_ned_m.x + last_cmd_vel_.x * 0.5f,
                state.pos_ned_m.y + last_cmd_vel_.y * 0.5f,
                nominal.pos_ned_m.z
              };
        out.vel_ned_mps        = last_cmd_vel_;
        out.acc_ff_mps2        = {dvx / kStepDtS, dvy / kStepDtS, dvz / kStepDtS};
        out.yaw_rad            = nominal.yaw_rad;
        out.yaw_rate_ff_rps    = 0.0f;
        out.selected_candidate = static_cast<std::uint8_t>(best_idx);
        out.status = (best_idx == 0)
            ? domain::AvoidanceStatus::NominalAccepted
            : ((best_idx == 8) ? domain::AvoidanceStatus::BrakingHold
                               : domain::AvoidanceStatus::DetourSelected);
        return out;
    }

private:
    domain::AvoidanceConfig cfg_{};
    domain::Vec3f last_cmd_vel_{};
    int last_side_sign_{0};
    std::uint32_t seq_{0u};
};

} // namespace uav::autonomy
