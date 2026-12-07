#pragma once

#include "domain/messages.hpp"
#include "domain/types.hpp"

#include <cmath>
#include <cstdint>

namespace uav::flight {

// ---------------------------------------------------------------------------
// M01: Portable Sensor Acquisition & Conditioning (Fast / Sensor tasks)
// Zero-heap, -fno-exceptions -fno-rtti clean, hardware-independent core.
// ---------------------------------------------------------------------------

class ImuConditioner {
public:
    static constexpr float kAccelScale = 16.0f * domain::kGravity / 32768.0f;
    static constexpr float kGyroScale  = 2000.0f * (domain::kPi / 180.0f) / 32768.0f;

    void reset() noexcept {
        filtered_rate_ = {};
        last_rate_time_us_ = 0u;
        last_seq_ = 0u;
        gap_count_ = 0u;
        invalid_count_ = 0u;
        has_seq_ = false;
    }

    domain::ImuIncrement condition(const domain::ImuRawSample& raw) noexcept {
        domain::ImuIncrement inc{};
        inc.sample_time_us = raw.sample_time_us;
        inc.dt_s = static_cast<float>(raw.dt_us) * 1e-6f;
        inc.accel_mps2 = {
            static_cast<float>(raw.accel_raw[0]) * kAccelScale,
            static_cast<float>(raw.accel_raw[1]) * kAccelScale,
            static_cast<float>(raw.accel_raw[2]) * kAccelScale
        };
        inc.gyro_rps = {
            static_cast<float>(raw.gyro_raw[0]) * kGyroScale,
            static_cast<float>(raw.gyro_raw[1]) * kGyroScale,
            static_cast<float>(raw.gyro_raw[2]) * kGyroScale
        };

        if (has_seq_ && (raw.sequence != (last_seq_ + 1u))) {
            ++gap_count_;
        }
        last_seq_ = raw.sequence;
        has_seq_ = true;

        inc.valid = (raw.status_flags == 0u) &&
                    (raw.sample_time_us > 0u) &&
                    (raw.dt_us > 0u) &&
                    (raw.dt_us <= 10'000u) &&
                    domain::is_finite_vec3(inc.accel_mps2) &&
                    domain::is_finite_vec3(inc.gyro_rps);

        if (inc.valid) {
            constexpr float kAlpha = 0.35f; // First-order low-pass for inner rate loop
            filtered_rate_.x += kAlpha * (inc.gyro_rps.x - filtered_rate_.x);
            filtered_rate_.y += kAlpha * (inc.gyro_rps.y - filtered_rate_.y);
            filtered_rate_.z += kAlpha * (inc.gyro_rps.z - filtered_rate_.z);
            last_rate_time_us_ = raw.sample_time_us;
        } else {
            ++invalid_count_;
        }
        return inc;
    }

    domain::Vec3f filtered_body_rate() const noexcept { return filtered_rate_; }
    domain::TimeUs last_rate_time_us() const noexcept { return last_rate_time_us_; }
    std::uint32_t gap_count() const noexcept { return gap_count_; }
    std::uint32_t invalid_count() const noexcept { return invalid_count_; }

private:
    domain::Vec3f filtered_rate_{};
    domain::TimeUs last_rate_time_us_{0};
    std::uint32_t last_seq_{0};
    std::uint32_t gap_count_{0};
    std::uint32_t invalid_count_{0};
    bool has_seq_{false};
};

class AidingConditioner {
public:
    void reset() noexcept {
        rejected_aiding_ = 0u;
        rejected_ranges_ = 0u;
    }

    bool validate_aiding(const domain::AidingSample& s, domain::TimeUs now_us) noexcept {
        const bool ok = (s.valid != 0u) &&
                        (s.sample_time_us != 0u) &&
                        (s.publish_time_us != 0u) &&
                        (s.sample_time_us <= s.publish_time_us) &&
                        (s.publish_time_us <= now_us) &&
                        std::isfinite(s.v[0]) &&
                        std::isfinite(s.v[1]) &&
                        std::isfinite(s.v[2]);
        if (!ok) {
            ++rejected_aiding_;
            return false;
        }
        return true;
    }

    bool validate_range(const domain::RangeObservation& r, domain::TimeUs now_us) noexcept {
        const bool ok = ((r.header.validity_flags & domain::kValid) != 0u) &&
                        (r.header.sample_time_us != 0u) &&
                        (r.header.publish_time_us != 0u) &&
                        (r.header.sample_time_us <= r.header.publish_time_us) &&
                        (r.header.publish_time_us <= now_us) &&
                        (r.zone_count > 0u) &&
                        (r.zone_count <= 16u) &&
                        std::isfinite(r.mount_yaw_rad) &&
                        std::isfinite(r.mount_pitch_rad) &&
                        std::isfinite(r.max_range_m) &&
                        (r.max_range_m > 0.0f);
        if (!ok) {
            ++rejected_ranges_;
            return false;
        }
        return true;
    }

    std::uint32_t rejected_aiding() const noexcept { return rejected_aiding_; }
    std::uint32_t rejected_ranges() const noexcept { return rejected_ranges_; }

private:
    std::uint32_t rejected_aiding_{0};
    std::uint32_t rejected_ranges_{0};
};

} // namespace uav::flight
