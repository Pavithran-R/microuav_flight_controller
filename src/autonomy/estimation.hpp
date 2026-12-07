#pragma once

#include "domain/config.hpp"
#include "domain/messages.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace uav::autonomy {

// ---------------------------------------------------------------------------
// M02: Delayed-Horizon ESKF + Zero-Rewind Output Predictor (400 Hz, Fast task)
//
// Maintains a single 17x17 error-state covariance P at the delayed fusion
// horizon t_horizon = t_now - cfg.horizon_delay_us (default 40 ms), eliminating
// covariance rewind and multi-snapshot memory blow-up (fits well inside 32 KiB
// DTCM workspace budget). Nominal kinematics are propagated forward on demand
// across the <= 64 buffered IMU increments in finalize_step() to provide
// zero-lag state estimates at t_now.
//
// Frame conventions:
// - Position/velocity: Local NED (X/Y horizontal, Z down), SI units.
// - Attitude: Hamilton unit quaternion rotating Body FRD -> Local NED.
// - OpticalFlow AidingSample: s.v[0], s.v[1] carry Local-NED-aligned horizontal
//   angular rates (vel_ned.x / h_agl, vel_ned.y / h_agl) in rad/s, matching
//   M01/SyntheticSensorSuite::produce_optical_flow.
// - DownwardToF AidingSample: s.v[0] is slant range along tilted body +Z (m).
//   Step discontinuities exceeding terrain_step_threshold_m while |v_z| < 0.5 m/s
//   are absorbed into h_terrain_m_ so warehouse pallets do not corrupt p_z.
// - Barometer AidingSample: s.v[0] is barometric altitude up (-z, m).
// - Magnetometer AidingSample: s.v[0] is heading (rad), s.v[1] is normalized
//   field-norm discrepancy (dimensionless).
// ---------------------------------------------------------------------------

class DelayedHorizonEstimator {
public:
    static constexpr std::size_t kImuHistoryCap = 64u; // 80 ms @ 800 Hz
    static constexpr std::size_t kErrDim        = 17u; // p3,v3,att3,bg3,ba3,bbaro1,hterr1

    explicit DelayedHorizonEstimator(const domain::EstimatorConfig& cfg = {}) noexcept
        : cfg_(cfg) {}

    void initialize(const domain::Vec3f& pos_ned,
                    float yaw_rad,
                    domain::TimeUs now_us) noexcept {
        const domain::Vec3f safe_pos = domain::is_finite_vec3(pos_ned) ? pos_ned : domain::Vec3f{};
        const float safe_yaw = std::isfinite(yaw_rad) ? domain::wrap_pi(yaw_rad) : 0.0f;

        horizon_pos_   = safe_pos;
        horizon_vel_   = {};
        horizon_roll_  = 0.0f;
        horizon_pitch_ = 0.0f;
        horizon_yaw_   = safe_yaw;
        h_terrain_m_   = 0.0f;
        baro_offset_m_ = 0.0f;

        out_pos_   = safe_pos;
        out_vel_   = {};
        out_roll_  = 0.0f;
        out_pitch_ = 0.0f;
        out_yaw_   = safe_yaw;

        cov_p_.fill(0.0f);
        for (std::size_t i = 0u; i < kErrDim; ++i) {
            cov_p_[i * kErrDim + i] = 0.05f;
        }

        imu_head_      = 0u;
        imu_tail_      = 0u;
        last_flow_us_  = now_us;
        last_range_us_ = now_us;
        last_mag_us_   = now_us;
        last_baro_us_  = now_us;
        mag_unaided_ms_ = 0u;
        flow_valid_    = true;
        height_valid_  = true;
        initialized_   = true;
        ++reset_epoch_;
        publish_state(now_us, {});
    }

    void push_imu(const domain::ImuIncrement& inc) noexcept {
        if (!initialized_ || !inc.valid) return;
        if (!domain::is_finite_vec3(inc.accel_mps2) ||
            !domain::is_finite_vec3(inc.gyro_rps) ||
            !std::isfinite(inc.dt_s) ||
            inc.dt_s <= 0.0f || inc.dt_s > 0.05f) {
            return;
        }

        // 1. Buffer IMU increment for the delayed fusion horizon
        if (static_cast<std::uint32_t>(imu_head_ - imu_tail_) >= kImuHistoryCap) {
            ++imu_tail_;
        }
        imu_ring_[imu_head_ & (kImuHistoryCap - 1u)] = inc;
        ++imu_head_;

        // 2. Output predictor advances immediately to current time (lightweight)
        propagate_kinematics(out_pos_, out_vel_, out_roll_, out_pitch_, out_yaw_, inc);

        // 3. Delayed horizon advances only up to (t_now - cfg_.horizon_delay_us)
        while (imu_tail_ != imu_head_) {
            const domain::ImuIncrement& h_inc = imu_ring_[imu_tail_ & (kImuHistoryCap - 1u)];
            if (inc.sample_time_us >= cfg_.horizon_delay_us &&
                h_inc.sample_time_us <= (inc.sample_time_us - cfg_.horizon_delay_us)) {
                propagate_kinematics(horizon_pos_, horizon_vel_, horizon_roll_,
                                     horizon_pitch_, horizon_yaw_, h_inc);
                // Bounded diagonal process-noise growth at delayed horizon (1 step, zero rewind)
                for (std::size_t i = 0u; i < 6u; ++i) {
                    cov_p_[i * kErrDim + i] =
                        domain::clampf(cov_p_[i * kErrDim + i] + 1e-4f, 1e-5f, 25.0f);
                }
                ++imu_tail_;
            } else {
                break;
            }
        }
    }

    // Fuse one due aiding measurement in-place at the delayed horizon (zero covariance rewind).
    bool fuse_aiding(const domain::AidingSample& s, domain::TimeUs now_us) noexcept {
        if (!initialized_ || s.valid == 0u) return false;
        if (s.sample_time_us > now_us) return false;
        if (!std::isfinite(s.v[0]) || !std::isfinite(s.v[1]) || !std::isfinite(s.v[2])) {
            ++rejected_aiding_;
            return false;
        }
        const domain::TimeUs lag_us = now_us - s.sample_time_us;
        if (lag_us > cfg_.max_aiding_lag_us) {
            ++rejected_aiding_;
            return false; // Outside delayed-aiding acceptance window (> 65 ms)
        }
        // Lag-proportional uncertainty inflation (equivalent gain deweighting) in the
        // 40-65 ms approximate-fusion window beyond the nominal delayed horizon.
        float lag_weight = 1.0f;
        if (lag_us > cfg_.horizon_delay_us && cfg_.max_aiding_lag_us > cfg_.horizon_delay_us) {
            const float excess = static_cast<float>(lag_us - cfg_.horizon_delay_us) /
                                 static_cast<float>(cfg_.max_aiding_lag_us - cfg_.horizon_delay_us);
            lag_weight = domain::clampf(1.0f - 0.35f * excess, 0.65f, 1.0f);
        }

        switch (s.kind) {
            case domain::AidingKind::OpticalFlow: {
                if (s.quality < 80u) {
                    flow_valid_ = false;
                    ++rejected_aiding_;
                    return false;
                }
                // Scale Local-NED-aligned optical flow angular rates by local surface HAGL
                // (not raw -p_z, so pallet steps do not distort flow velocity scaling).
                const float h_agl   = domain::clampf(-horizon_pos_.z - h_terrain_m_, 0.15f, 10.0f);
                const float vx_meas = s.v[0] * h_agl;
                const float vy_meas = s.v[1] * h_agl;
                const float innov_x = vx_meas - horizon_vel_.x;
                const float innov_y = vy_meas - horizon_vel_.y;
                if (std::fabs(innov_x) > 3.0f || std::fabs(innov_y) > 3.0f) {
                    ++rejected_aiding_;
                    return false;
                }
                constexpr float kFlowGain = 0.45f;
                horizon_vel_.x += (kFlowGain * lag_weight) * innov_x;
                horizon_vel_.y += (kFlowGain * lag_weight) * innov_y;
                cov_p_[3u * kErrDim + 3u] *= 0.7f;
                cov_p_[4u * kErrDim + 4u] *= 0.7f;
                last_flow_us_ = s.sample_time_us;
                flow_valid_   = true;
                return true;
            }
            case domain::AidingKind::DownwardToF: {
                const float range_m = s.v[0];
                if (range_m < 0.05f || range_m > 8.0f) {
                    ++rejected_aiding_;
                    return false;
                }
                const float tilt_cos = std::cos(horizon_roll_) * std::cos(horizon_pitch_);
                if (tilt_cos < 0.7f) {
                    ++rejected_aiding_;
                    return false;
                }
                const float h_meas = range_m * tilt_cos;
                const float pred_h = -horizon_pos_.z - h_terrain_m_;
                const float innov  = h_meas - pred_h;

                // Warehouse pallet/rack step-change absorption (Audit F-08):
                // Absorb abrupt floor elevation jumps into h_terrain_m_ when |v_z| is small
                // instead of pulling facility altitude p_z downward.
                if (std::fabs(innov) > cfg_.terrain_step_threshold_m &&
                    std::fabs(horizon_vel_.z) < 0.8f) {
                    h_terrain_m_ = domain::clampf(-horizon_pos_.z - h_meas, 0.0f, 5.0f);
                    ++terrain_step_events_;
                } else {
                    horizon_pos_.z -= (0.35f * lag_weight) * innov;
                    horizon_vel_.z -= (0.25f * lag_weight) * innov;
                    cov_p_[2u * kErrDim + 2u] *= 0.75f;
                }
                last_range_us_ = s.sample_time_us;
                height_valid_  = true;
                return true;
            }
            case domain::AidingKind::Barometer: {
                const float alt_m = s.v[0];
                const float innov = (-alt_m - baro_offset_m_) - horizon_pos_.z;
                if (std::fabs(innov) > 4.0f) {
                    ++rejected_aiding_;
                    return false;
                }
                horizon_pos_.z += (0.20f * lag_weight) * innov;
                horizon_vel_.z += (0.12f * lag_weight) * innov;
                baro_offset_m_ += 0.01f * innov;
                last_baro_us_   = s.sample_time_us;
                height_valid_   = true;
                return true;
            }
            case domain::AidingKind::Magnetometer: {
                // Reject magnetic anomalies via field-norm & yaw-innovation gate
                const float yaw_meas       = s.v[0];
                const float field_norm_err = s.v[1];
                const float innov          = domain::wrap_pi(yaw_meas - horizon_yaw_);
                if (field_norm_err > cfg_.mag_field_norm_tol || std::fabs(innov) > 0.35f) {
                    ++mag_rejections_;
                    return false;
                }
                horizon_yaw_ = domain::wrap_pi(horizon_yaw_ + (0.15f * lag_weight) * innov);
                cov_p_[8u * kErrDim + 8u] *= 0.8f;
                last_mag_us_    = s.sample_time_us;
                mag_unaided_ms_ = 0u;
                return true;
            }
        }
        return false;
    }

    // Trigger explicit coordinate reset (e.g., relocalization / fault recovery).
    void trigger_coordinate_reset(const domain::Vec3f& new_pos_ned,
                                  domain::TimeUs now_us) noexcept {
        if (!initialized_ || !domain::is_finite_vec3(new_pos_ned)) return;
        horizon_pos_ = new_pos_ned;
        out_pos_     = new_pos_ned;
        ++reset_epoch_;
        publish_state(now_us, state_.body_rate_rps);
    }

    void finalize_step(domain::TimeUs now_us, const domain::Vec3f& body_rate_rps) noexcept {
        if (!initialized_) return;

        // Zero-rewind output predictor: recompute lightweight nominal kinematics
        // from delayed horizon [t_now - horizon_delay_us] to t_now across buffered
        // [imu_tail_ .. imu_head_) increments.
        out_pos_   = horizon_pos_;
        out_vel_   = horizon_vel_;
        out_roll_  = horizon_roll_;
        out_pitch_ = horizon_pitch_;
        out_yaw_   = horizon_yaw_;
        for (std::uint32_t idx = imu_tail_; idx != imu_head_; ++idx) {
            propagate_kinematics(out_pos_, out_vel_, out_roll_, out_pitch_, out_yaw_,
                                 imu_ring_[idx & (kImuHistoryCap - 1u)]);
        }

        // Update unaided-yaw drift timer and sensor freshness capabilities
        if (now_us > last_mag_us_) {
            mag_unaided_ms_ = static_cast<std::uint32_t>((now_us - last_mag_us_) / 1000u);
        }
        if (now_us > last_flow_us_ && (now_us - last_flow_us_) > 250'000u) {
            flow_valid_ = false;
        }
        if ((now_us > last_range_us_ && (now_us - last_range_us_) > 500'000u) &&
            (now_us > last_baro_us_ && (now_us - last_baro_us_) > 500'000u)) {
            height_valid_ = false;
        }

        const domain::Vec3f safe_rate =
            domain::is_finite_vec3(body_rate_rps) ? body_rate_rps : domain::Vec3f{};
        publish_state(now_us, safe_rate);
    }

    const domain::VehicleState& state() const noexcept { return state_; }
    std::uint32_t reset_epoch() const noexcept { return reset_epoch_; }
    std::uint32_t mag_rejections() const noexcept { return mag_rejections_; }
    std::uint32_t terrain_step_events() const noexcept { return terrain_step_events_; }
    std::uint32_t rejected_aiding() const noexcept { return rejected_aiding_; }

private:
    static void propagate_kinematics(domain::Vec3f& p,
                                     domain::Vec3f& v,
                                     float& r,
                                     float& pt,
                                     float& y,
                                     const domain::ImuIncrement& inc) noexcept {
        const float dt = inc.dt_s;
        r  = domain::clampf(r + inc.gyro_rps.x * dt, -1.2f, 1.2f);
        pt = domain::clampf(pt + inc.gyro_rps.y * dt, -1.2f, 1.2f);
        y  = domain::wrap_pi(y + inc.gyro_rps.z * dt);

        // Rotate specific force into NED and remove gravity
        const float cy   = std::cos(y);
        const float sy   = std::sin(y);
        const float ax_n = inc.accel_mps2.x * cy - inc.accel_mps2.y * sy;
        const float ay_n = inc.accel_mps2.x * sy + inc.accel_mps2.y * cy;
        const float az_n = inc.accel_mps2.z + domain::kGravity;

        v.x += ax_n * dt;
        v.y += ay_n * dt;
        v.z += az_n * dt;
        p.x += v.x * dt;
        p.y += v.y * dt;
        p.z += v.z * dt;
    }

    void publish_state(domain::TimeUs now_us, const domain::Vec3f& body_rate_rps) noexcept {
        state_.header.sample_time_us  = now_us;
        state_.header.publish_time_us = now_us;
        state_.header.sequence++;
        state_.header.validity_flags  = initialized_ ? domain::kValid : 0u;
        state_.header.frame_id        = domain::FrameId::LocalNed;
        state_.header.source_id       = domain::SourceId::M02Estimator;
        state_.pos_ned_m              = out_pos_;
        state_.vel_ned_mps            = out_vel_;
        state_.att_body_to_ned        = domain::euler_to_quat(out_roll_, out_pitch_, out_yaw_);
        state_.body_rate_rps          = body_rate_rps;
        state_.pos_std_m              = {
            std::sqrt(cov_p_[0u]),
            std::sqrt(cov_p_[1u * kErrDim + 1u]),
            std::sqrt(cov_p_[2u * kErrDim + 2u])
        };
        state_.yaw_std_rad            = std::sqrt(cov_p_[8u * kErrDim + 8u]) +
                                        static_cast<float>(mag_unaided_ms_) * 5e-7f;
        state_.h_terrain_m            = h_terrain_m_;
        state_.h_agl_m                = domain::clampf(-out_pos_.z - h_terrain_m_, 0.0f, 20.0f);
        state_.state_reset_epoch      = reset_epoch_;
        state_.mag_unaided_ms         = mag_unaided_ms_;

        std::uint32_t caps = domain::cap::kAttitude;
        if (flow_valid_) caps |= (domain::cap::kHorizVel | domain::cap::kHorizPos);
        if (height_valid_) caps |= domain::cap::kHeight;
        if (mag_unaided_ms_ <= cfg_.max_mag_unaided_ms) caps |= domain::cap::kHeading;
        state_.capabilities = caps;
    }

    domain::EstimatorConfig cfg_{};
    std::array<domain::ImuIncrement, kImuHistoryCap> imu_ring_{};
    std::array<float, kErrDim * kErrDim> cov_p_{};
    std::uint32_t imu_head_{0u};
    std::uint32_t imu_tail_{0u};

    domain::Vec3f horizon_pos_{};
    domain::Vec3f horizon_vel_{};
    float horizon_roll_{0.0f};
    float horizon_pitch_{0.0f};
    float horizon_yaw_{0.0f};
    float h_terrain_m_{0.0f};
    float baro_offset_m_{0.0f};

    domain::Vec3f out_pos_{};
    domain::Vec3f out_vel_{};
    float out_roll_{0.0f};
    float out_pitch_{0.0f};
    float out_yaw_{0.0f};

    domain::TimeUs last_flow_us_{0u};
    domain::TimeUs last_range_us_{0u};
    domain::TimeUs last_mag_us_{0u};
    domain::TimeUs last_baro_us_{0u};
    std::uint32_t mag_unaided_ms_{0u};
    std::uint32_t reset_epoch_{0u};
    std::uint32_t mag_rejections_{0u};
    std::uint32_t terrain_step_events_{0u};
    std::uint32_t rejected_aiding_{0u};
    bool flow_valid_{false};
    bool height_valid_{false};
    bool initialized_{false};
    domain::VehicleState state_{};
};

static_assert(sizeof(DelayedHorizonEstimator) <= 32u * 1024u,
              "DelayedHorizonEstimator exceeds 32 KiB DTCM workspace budget");

} // namespace uav::autonomy
