#pragma once

#include "domain/messages.hpp"
#include "runtime/channels.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace uav::autonomy {

// ---------------------------------------------------------------------------
// M04: Environmental Perception / Bounded Directional Clearance (25 Hz)
//
// Projects 4x4 forward multizone ToF (sensor_index == 0) and 3 directional ToF
// sensors (sensor_index == 1..3) into 16 horizontal azimuth sectors + 2 vertical
// cones (sector 16 = up, sector 17 = down) in the yaw-aligned level body frame,
// compensating for vehicle roll/pitch using time-aligned AttitudeHistoryRing.
//
// Angular spacing matches SyntheticSensorSuite:
//   - Multizone 4x4 (sensor_index == 0): 0.22 rad col spread, 0.12 rad row spread
//   - Directional 1x4 (sensor_index == 1..3): 0.40 rad azimuth spread
//
// Safety invariant: Unknown is NEVER converted to ObservedFree; stale sectors
// expire strictly to SectorState::Unknown once age exceeds max_age_us.
// ---------------------------------------------------------------------------

class ClearancePerception {
public:
    static constexpr domain::TimeUs kDefaultMaxAgeUs = 100'000u;
    static constexpr float kMultizoneColSpread       = 0.22f; // rad between 4 columns
    static constexpr float kMultizoneRowSpread       = 0.12f; // rad between 4 rows
    static constexpr float kDirectionalSpread        = 0.40f; // rad between 4 zones
    static constexpr std::size_t kSectorUp           = 16u;
    static constexpr std::size_t kSectorDown         = 17u;
    static constexpr float kVerticalConeSin          = 0.70710678f; // sin(45 deg)

    explicit ClearancePerception(domain::TimeUs max_age_us = kDefaultMaxAgeUs) noexcept
        : max_age_us_(max_age_us) {}

    void reset() noexcept {
        model_ = domain::ClearanceModel{};
    }

    void update(const domain::RangeObservation* obs_list,
                std::size_t obs_count,
                const runtime::AttitudeHistoryRing<16>& att_history,
                domain::TimeUs now_us) noexcept {
        // 1. Expire stale sectors strictly to SectorState::Unknown
        for (std::size_t i = 0u; i < domain::ClearanceModel::kTotalSectors; ++i) {
            auto& sec = model_.sectors[i];
            if (sec.state != domain::SectorState::Unknown &&
                (now_us < sec.sample_time_us || (now_us - sec.sample_time_us) > max_age_us_)) {
                sec.state          = domain::SectorState::Unknown;
                sec.distance_m     = 0.0f;
                sec.sample_time_us = 0u;
                sec.quality        = 0u;
            }
        }

        // 2. Project fresh range observations with time-aligned roll/pitch compensation
        if (obs_list != nullptr) {
            for (std::size_t k = 0u; k < obs_count; ++k) {
                const auto& obs = obs_list[k];
                if ((obs.header.validity_flags & domain::kValid) == 0u) continue;
                if (obs.header.sample_time_us == 0u ||
                    obs.header.sample_time_us > now_us ||
                    (now_us - obs.header.sample_time_us) > max_age_us_) {
                    continue;
                }
                if (!std::isfinite(obs.mount_yaw_rad) || !std::isfinite(obs.mount_pitch_rad)) {
                    continue;
                }

                runtime::AttitudeStamp att{};
                float roll_rad  = 0.0f;
                float pitch_rad = 0.0f;
                float yaw_rad   = 0.0f;
                if (att_history.lookup_nearest(obs.header.sample_time_us, att)) {
                    domain::quat_to_euler(att.att_body_to_ned, roll_rad, pitch_rad, yaw_rad);
                }
                const domain::Quatf q_rp = domain::euler_to_quat(roll_rad, pitch_rad, 0.0f);

                const std::uint8_t limit = (obs.zone_count <= 16u) ? obs.zone_count : 16u;
                for (std::uint8_t z = 0u; z < limit; ++z) {
                    const std::uint8_t st = obs.zone_status[z];
                    if (st != 1u && st != 2u) {
                        continue; // Invalid/unknown zone must never fabricate clearance
                    }
                    const float raw_range_m = static_cast<float>(obs.range_mm[z]) * 1e-3f;
                    if (!std::isfinite(raw_range_m) || raw_range_m <= 0.0f) {
                        continue;
                    }

                    // Reconstruct exact body-frame unit ray matching SyntheticSensorSuite
                    float az = obs.mount_yaw_rad;
                    float el = obs.mount_pitch_rad;
                    if (obs.sensor_index == 0u && limit > 1u) {
                        const int row = static_cast<int>(z / 4u);
                        const int col = static_cast<int>(z % 4u);
                        az = domain::wrap_pi(
                            obs.mount_yaw_rad + (static_cast<float>(col) - 1.5f) * kMultizoneColSpread);
                        el = obs.mount_pitch_rad +
                             (static_cast<float>(row) - 1.5f) * kMultizoneRowSpread;
                    } else if (limit > 1u) {
                        const int col = static_cast<int>(z % 4u);
                        az = domain::wrap_pi(
                            obs.mount_yaw_rad + (static_cast<float>(col) - 1.5f) * kDirectionalSpread);
                    }

                    const float ce = std::cos(el);
                    const domain::Vec3f dir_body{
                        ce * std::cos(az),
                        ce * std::sin(az),
                        std::sin(el)
                    };
                    const domain::Vec3f dir_level = rotate_vec(q_rp, dir_body);

                    std::size_t idx = 0u;
                    float dist_m    = 0.0f;
                    if (std::fabs(dir_level.z) >= kVerticalConeSin) {
                        idx    = (dir_level.z < 0.0f) ? kSectorUp : kSectorDown;
                        dist_m = raw_range_m * std::fabs(dir_level.z);
                    } else {
                        const float horiz_mag = std::sqrt(
                            dir_level.x * dir_level.x + dir_level.y * dir_level.y);
                        const float level_az = std::atan2(dir_level.y, dir_level.x);
                        idx    = azimuth_to_sector(level_az);
                        dist_m = raw_range_m * horiz_mag;
                    }

                    const domain::SectorState incoming =
                        (st == 1u) ? domain::SectorState::Occupied
                                   : domain::SectorState::ObservedFree;
                    merge_sector(model_.sectors[idx], obs.header.sample_time_us, dist_m, incoming);
                }
            }
        }

        // 3. Summarize validity bitmask and oldest fresh observation timestamp
        model_.valid_sector_mask = 0u;
        domain::TimeUs oldest    = std::numeric_limits<domain::TimeUs>::max();
        for (std::size_t i = 0u; i < domain::ClearanceModel::kTotalSectors; ++i) {
            if (model_.sectors[i].state != domain::SectorState::Unknown) {
                model_.valid_sector_mask |= (static_cast<std::uint32_t>(1u) << i);
                if (model_.sectors[i].sample_time_us < oldest) {
                    oldest = model_.sectors[i].sample_time_us;
                }
            }
        }
        model_.oldest_valid_sample_us =
            (oldest == std::numeric_limits<domain::TimeUs>::max()) ? 0u : oldest;
        model_.header.sample_time_us  = model_.oldest_valid_sample_us;
        model_.header.publish_time_us = now_us;
        model_.header.sequence++;
        model_.header.validity_flags  = (model_.valid_sector_mask != 0u) ? domain::kValid : 0u;
        model_.header.frame_id        = domain::FrameId::BodyFrd;
        model_.header.source_id       = domain::SourceId::M04Perception;
    }

    const domain::ClearanceModel& view() const noexcept { return model_; }

private:
    static std::size_t azimuth_to_sector(float az_rad) noexcept {
        constexpr float kTwoPi = 2.0f * domain::kPi;
        constexpr float kSectorWidth =
            kTwoPi / static_cast<float>(domain::ClearanceModel::kHorizSectors);
        float wrapped = domain::wrap_pi(az_rad);
        if (wrapped < 0.0f) {
            wrapped += kTwoPi;
        }
        if (wrapped < 0.0f) {
            wrapped = 0.0f;
        }
        const std::size_t idx = static_cast<std::size_t>(wrapped / kSectorWidth);
        return idx % domain::ClearanceModel::kHorizSectors;
    }

    static domain::Vec3f rotate_vec(const domain::Quatf& q,
                                    const domain::Vec3f& v) noexcept {
        const float tx = 2.0f * (q.y * v.z - q.z * v.y);
        const float ty = 2.0f * (q.z * v.x - q.x * v.z);
        const float tz = 2.0f * (q.x * v.y - q.y * v.x);
        return domain::Vec3f{
            v.x + q.w * tx + (q.y * tz - q.z * ty),
            v.y + q.w * ty + (q.z * tx - q.x * tz),
            v.z + q.w * tz + (q.x * ty - q.y * tx)
        };
    }

    static void merge_sector(domain::ClearanceSector& sec,
                             domain::TimeUs sample_time_us,
                             float dist_m,
                             domain::SectorState incoming) noexcept {
        // Conservative merge: newer observation supersedes; within same sample
        // timestamp, minimum distance and Occupied state always dominate.
        const bool newer = (sample_time_us > sec.sample_time_us);
        if (sec.state == domain::SectorState::Unknown || newer) {
            sec.sample_time_us = sample_time_us;
            sec.distance_m     = dist_m;
            sec.state          = incoming;
            sec.quality        = 200u;
        } else if (sample_time_us == sec.sample_time_us) {
            if (dist_m < sec.distance_m) {
                sec.distance_m = dist_m;
            }
            if (incoming == domain::SectorState::Occupied) {
                sec.state = domain::SectorState::Occupied;
            }
        }
    }

    domain::TimeUs max_age_us_{kDefaultMaxAgeUs};
    domain::ClearanceModel model_{};
};

} // namespace uav::autonomy
