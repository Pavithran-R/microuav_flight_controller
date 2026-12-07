#pragma once

#include "domain/messages.hpp"
#include "runtime/channels.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <type_traits>

namespace uav::sim {

// Configurable noise, bias, transport delay, and fault-injection parameters for
// all eight simulated sensor modalities. Zero global mutable state; repeatability
// is governed entirely by `seed`.
struct SensorFaultConfig {
    std::uint32_t seed{42u};

    // Noise & bias parameters
    float imu_accel_noise_mps2{0.05f};
    float imu_gyro_noise_rps{0.005f};
    domain::Vec3f imu_gyro_bias_rps{0.0005f, -0.0004f, 0.0006f};
    float flow_noise_rps{0.02f};
    float down_tof_noise_m{0.015f};
    float baro_noise_m{0.08f};
    float baro_bias_m{0.25f};
    float mag_noise_rad{0.015f};
    float range_noise_m{0.025f};

    // Configurable sensor transport latencies (microseconds)
    domain::TimeUs flow_delay_us{20'000u};
    domain::TimeUs down_tof_delay_us{10'000u};
    domain::TimeUs baro_delay_us{15'000u};
    domain::TimeUs mag_delay_us{15'000u};
    domain::TimeUs range_delay_us{10'000u};

    // Fault-injection windows [start_us, end_us) & toggles
    domain::TimeUs flow_dropout_start_us{0u};
    domain::TimeUs flow_dropout_end_us{0u};
    domain::TimeUs down_tof_dropout_start_us{0u};
    domain::TimeUs down_tof_dropout_end_us{0u};
    domain::TimeUs range_dropout_start_us{0u};
    domain::TimeUs range_dropout_end_us{0u};
    domain::TimeUs baro_spike_start_us{0u};
    domain::TimeUs baro_spike_end_us{0u};
    float baro_spike_m{12.0f};
    std::uint32_t imu_drop_every_n{0u}; // 0 = no drops
    bool inject_invalid_range_zone{false};
    bool camera_fail{false};
};

// Seeded synthetic sensor suite generating all 8 sensor modalities from
// GroundTruthState + WarehouseEnvironment with deterministic noise, bias,
// dropouts, fault injection, and fixed-capacity transport delay queues.
//
// Simulation-only adapter: must never be included by portable core modules.
class SyntheticSensorSuite {
public:
    // IMU raw int16_t quantization scales (±16 g, ±2000 deg/s full scale)
    static constexpr float kAccelScale = (16.0f * domain::kGravity) / 32768.0f;
    static constexpr float kGyroScale  = (2000.0f * (domain::kPi / 180.0f)) / 32768.0f;

    // Range sensor physical model parameters
    static constexpr float kDownToFMaxRangeM     = 8.0f;
    static constexpr float kObstacleToFMaxRangeM = 4.0f;
    static constexpr float kMultizoneColSpread   = 0.22f; // rad between 4 horizontal columns (~50 deg FOV)
    static constexpr float kMultizoneRowSpread   = 0.12f; // rad between 4 vertical rows (~20 deg VFOV)
    static constexpr float kDirectionalSpread    = 0.40f; // rad between 4 directional zones

    // Encoded JPEG camera payload size range (48..96 KiB)
    static constexpr std::uint32_t kCameraMinBytes = 48u * 1024u;
    static constexpr std::uint32_t kCameraMaxBytes = 96u * 1024u;

    explicit SyntheticSensorSuite(const SensorFaultConfig& cfg = {}) noexcept {
        reset(cfg);
    }

    void reset(const SensorFaultConfig& cfg) noexcept {
        cfg_ = cfg;
        rng_.seed(cfg_.seed);
        norm_.reset();

        flow_delay_q_.clear();
        down_tof_delay_q_.clear();
        baro_delay_q_.clear();
        mag_delay_q_.clear();
        multizone_delay_q_.clear();
        dir_delay_q_.clear();

        imu_calls_ = 0u;
        imu_dropped_ = 0u;
        imu_seq_ = 0u;
        multizone_seq_ = 0u;
        dir_seq_.fill(0u);

        last_imu_time_us_ = 0u;
        last_flow_time_us_ = 0u;
        last_down_tof_time_us_ = 0u;
        last_baro_time_us_ = 0u;
        last_mag_time_us_ = 0u;
        has_last_imu_ = false;
        has_last_flow_ = false;
        has_last_down_tof_ = false;
        has_last_baro_ = false;
        has_last_mag_ = false;
    }

    const SensorFaultConfig& config() const noexcept { return cfg_; }
    std::uint32_t imu_dropped_count() const noexcept { return imu_dropped_; }

    // 1. Six-axis IMU (800 Hz nominal): raw int16_t specific force + gyro rates.
    // Returns false when a sample is dropped via `imu_drop_every_n`.
    bool sample_imu(const GroundTruthState& gt, domain::ImuRawSample& out) noexcept {
        ++imu_calls_;
        if (cfg_.imu_drop_every_n > 0u && (imu_calls_ % cfg_.imu_drop_every_n) == 0u) {
            ++imu_dropped_;
            return false;
        }

        const float ax = gt.accel_body_sf.x + sample_gaussian(cfg_.imu_accel_noise_mps2);
        const float ay = gt.accel_body_sf.y + sample_gaussian(cfg_.imu_accel_noise_mps2);
        const float az = gt.accel_body_sf.z + sample_gaussian(cfg_.imu_accel_noise_mps2);

        const float gx = gt.gyro_body_rps.x + cfg_.imu_gyro_bias_rps.x +
                         sample_gaussian(cfg_.imu_gyro_noise_rps);
        const float gy = gt.gyro_body_rps.y + cfg_.imu_gyro_bias_rps.y +
                         sample_gaussian(cfg_.imu_gyro_noise_rps);
        const float gz = gt.gyro_body_rps.z + cfg_.imu_gyro_bias_rps.z +
                         sample_gaussian(cfg_.imu_gyro_noise_rps);

        out = domain::ImuRawSample{};
        out.sample_time_us = gt.time_us;
        out.accel_raw[0] = quantize_i16(ax, kAccelScale);
        out.accel_raw[1] = quantize_i16(ay, kAccelScale);
        out.accel_raw[2] = quantize_i16(az, kAccelScale);
        out.gyro_raw[0]  = quantize_i16(gx, kGyroScale);
        out.gyro_raw[1]  = quantize_i16(gy, kGyroScale);
        out.gyro_raw[2]  = quantize_i16(gz, kGyroScale);
        out.temp_raw     = 2500; // 25.00 C in 0.01 C units
        out.status_flags = static_cast<std::uint16_t>(domain::kValid);
        out.sequence     = ++imu_seq_;
        out.dt_us        = compute_dt_us(gt.time_us, last_imu_time_us_, has_last_imu_, 1250u);
        return true;
    }

    // 2. Optical Flow (yaw-aligned horizontal angular velocity rad/s = vel / AGL).
    // Pushes into internal transport-delay FIFO and emits only once due.
    bool produce_optical_flow(const GroundTruthState& gt,
                              domain::TimeUs now_us,
                              domain::AidingSample& out_ready) noexcept {
        domain::AidingSample s{};
        s.sample_time_us  = gt.time_us;
        s.publish_time_us = gt.time_us;
        s.kind            = domain::AidingKind::OpticalFlow;
        s.dt_us           = compute_dt_us(gt.time_us, last_flow_time_us_, has_last_flow_, 10'000u);

        const bool in_dropout =
            in_window(gt.time_us, cfg_.flow_dropout_start_us, cfg_.flow_dropout_end_us);
        if (in_dropout) {
            s.v[0]    = 0.0f;
            s.v[1]    = 0.0f;
            s.v[2]    = 0.0f;
            s.quality = 0u;
            s.valid   = 0u;
        } else {
            const float h_agl = std::max(0.15f, gt.true_agl_m);
            s.v[0]    = (gt.vel_ned.x / h_agl) + sample_gaussian(cfg_.flow_noise_rps);
            s.v[1]    = (gt.vel_ned.y / h_agl) + sample_gaussian(cfg_.flow_noise_rps);
            s.v[2]    = 0.0f;
            s.quality = 220u;
            s.valid   = 1u;
        }

        (void)flow_delay_q_.push(gt.time_us + cfg_.flow_delay_us, s);
        if (!flow_delay_q_.pop_if_due(now_us, out_ready)) {
            return false;
        }
        out_ready.publish_time_us = now_us;
        return true;
    }

    // 3. Downward ToF rangefinder: raycasts along tilted body +Z axis into env.
    bool produce_downward_tof(const GroundTruthState& gt,
                              const WarehouseEnvironment& env,
                              domain::TimeUs now_us,
                              domain::AidingSample& out_ready) noexcept {
        domain::AidingSample s{};
        s.sample_time_us  = gt.time_us;
        s.publish_time_us = gt.time_us;
        s.kind            = domain::AidingKind::DownwardToF;
        s.dt_us           = compute_dt_us(gt.time_us, last_down_tof_time_us_, has_last_down_tof_, 10'000u);

        const bool in_dropout =
            in_window(gt.time_us, cfg_.down_tof_dropout_start_us, cfg_.down_tof_dropout_end_us);
        if (in_dropout) {
            s.v[0]    = 0.0f;
            s.quality = 0u;
            s.valid   = 0u;
        } else {
            const domain::Quatf q_b2n = domain::euler_to_quat(gt.roll, gt.pitch, gt.yaw);
            const domain::Vec3f down_ned = rotate_body_to_ned(q_b2n, {0.0f, 0.0f, 1.0f});
            bool hit = false;
            const float raw_dist_m = env.raycast(gt.pos_ned, down_ned, kDownToFMaxRangeM, hit);
            if (!hit) {
                s.v[0]    = 0.0f;
                s.quality = 0u;
                s.valid   = 0u;
            } else {
                const float noisy_m = domain::clampf(
                    raw_dist_m + sample_gaussian(cfg_.down_tof_noise_m),
                    0.02f, kDownToFMaxRangeM);
                s.v[0]    = noisy_m;
                s.v[1]    = 0.0f;
                s.v[2]    = 0.0f;
                s.quality = 240u;
                s.valid   = 1u;
            }
        }

        (void)down_tof_delay_q_.push(gt.time_us + cfg_.down_tof_delay_us, s);
        if (!down_tof_delay_q_.pop_if_due(now_us, out_ready)) {
            return false;
        }
        out_ready.publish_time_us = now_us;
        return true;
    }

    // 4. Barometer: altitude up (-pos.z) + bias + noise + optional spike window.
    bool produce_barometer(const GroundTruthState& gt,
                           domain::TimeUs now_us,
                           domain::AidingSample& out_ready) noexcept {
        domain::AidingSample s{};
        s.sample_time_us  = gt.time_us;
        s.publish_time_us = gt.time_us;
        s.kind            = domain::AidingKind::Barometer;
        s.dt_us           = compute_dt_us(gt.time_us, last_baro_time_us_, has_last_baro_, 40'000u);

        const float spike_m =
            in_window(gt.time_us, cfg_.baro_spike_start_us, cfg_.baro_spike_end_us)
                ? cfg_.baro_spike_m
                : 0.0f;
        s.v[0]    = -gt.pos_ned.z + cfg_.baro_bias_m + sample_gaussian(cfg_.baro_noise_m) + spike_m;
        s.v[1]    = 0.0f;
        s.v[2]    = 0.0f;
        s.quality = 200u;
        s.valid   = 1u;

        (void)baro_delay_q_.push(gt.time_us + cfg_.baro_delay_us, s);
        if (!baro_delay_q_.pop_if_due(now_us, out_ready)) {
            return false;
        }
        out_ready.publish_time_us = now_us;
        return true;
    }

    // 5. Magnetometer: heading (v[0]) + field norm error (v[1]) with local
    // warehouse magnetic disturbances and Gaussian noise.
    bool produce_magnetometer(const GroundTruthState& gt,
                              const WarehouseEnvironment& env,
                              domain::TimeUs now_us,
                              domain::AidingSample& out_ready) noexcept {
        float yaw_bias_rad = 0.0f;
        float field_norm_err = 0.0f;
        env.magnetic_disturbance(gt.pos_ned, yaw_bias_rad, field_norm_err);

        domain::AidingSample s{};
        s.sample_time_us  = gt.time_us;
        s.publish_time_us = gt.time_us;
        s.kind            = domain::AidingKind::Magnetometer;
        s.dt_us           = compute_dt_us(gt.time_us, last_mag_time_us_, has_last_mag_, 40'000u);

        s.v[0] = domain::wrap_pi(gt.yaw + yaw_bias_rad + sample_gaussian(cfg_.mag_noise_rad));
        const float norm_jitter =
            (cfg_.mag_noise_rad > 0.0f) ? std::fabs(sample_gaussian(cfg_.mag_noise_rad * 0.5f)) : 0.0f;
        s.v[1]    = field_norm_err + norm_jitter;
        s.v[2]    = 0.0f;
        s.quality = (field_norm_err > 0.15f) ? 60u : 220u;
        s.valid   = 1u;

        (void)mag_delay_q_.push(gt.time_us + cfg_.mag_delay_us, s);
        if (!mag_delay_q_.pop_if_due(now_us, out_ready)) {
            return false;
        }
        out_ready.publish_time_us = now_us;
        return true;
    }

    // 6. Forward 4x4 Multizone ToF (sensor_index = 0): 16 rays raycast into env.
    bool produce_multizone_tof(const GroundTruthState& gt,
                               const WarehouseEnvironment& env,
                               domain::TimeUs now_us,
                               domain::RangeObservation& out_ready) noexcept {
        domain::RangeObservation obs{};
        obs.header.sample_time_us  = gt.time_us;
        obs.header.publish_time_us = gt.time_us;
        obs.header.sequence        = ++multizone_seq_;
        obs.header.frame_id        = domain::FrameId::Sensor;
        obs.header.source_id       = domain::SourceId::M01Sensor;
        obs.mount_yaw_rad          = 0.0f;
        obs.mount_pitch_rad        = 0.0f;
        obs.max_range_m            = kObstacleToFMaxRangeM;
        obs.sensor_index           = 0u;
        obs.zone_count             = 16u;

        const bool in_dropout =
            in_window(gt.time_us, cfg_.range_dropout_start_us, cfg_.range_dropout_end_us);
        if (in_dropout) {
            obs.header.validity_flags = 0u;
        } else {
            obs.header.validity_flags = domain::kValid;
            const domain::Quatf q_b2n = domain::euler_to_quat(gt.roll, gt.pitch, gt.yaw);

            for (std::uint8_t z = 0u; z < 16u; ++z) {
                if (cfg_.inject_invalid_range_zone && (z == 5u || z == 6u)) {
                    obs.range_mm[z]    = 0u;
                    obs.zone_status[z] = 0u; // invalid/unknown
                    continue;
                }
                const int row = static_cast<int>(z / 4u);
                const int col = static_cast<int>(z % 4u);
                const float az = (static_cast<float>(col) - 1.5f) * kMultizoneColSpread;
                const float el = (static_cast<float>(row) - 1.5f) * kMultizoneRowSpread;
                const float ce = std::cos(el);
                const domain::Vec3f dir_body{
                    ce * std::cos(az),
                    ce * std::sin(az),
                    std::sin(el)
                };
                const domain::Vec3f dir_ned = rotate_body_to_ned(q_b2n, dir_body);

                bool hit = false;
                const float dist_m = env.raycast(gt.pos_ned, dir_ned, obs.max_range_m, hit);
                if (hit) {
                    const float noisy_m = domain::clampf(
                        dist_m + sample_gaussian(cfg_.range_noise_m),
                        0.05f, obs.max_range_m);
                    obs.range_mm[z]    = meters_to_mm(noisy_m);
                    obs.zone_status[z] = 1u; // occupied
                } else {
                    obs.range_mm[z]    = meters_to_mm(obs.max_range_m);
                    obs.zone_status[z] = 2u; // observed_free
                }
            }
        }

        (void)multizone_delay_q_.push(gt.time_us + cfg_.range_delay_us, obs);
        if (!multizone_delay_q_.pop_if_due(now_us, out_ready)) {
            return false;
        }
        out_ready.header.publish_time_us = now_us;
        return true;
    }

    // 7. Three Directional ToF sensors (Right = +90 deg, Back = 180 deg, Left = -90 deg).
    bool produce_directional_tofs(const GroundTruthState& gt,
                                  const WarehouseEnvironment& env,
                                  domain::TimeUs now_us,
                                  std::array<domain::RangeObservation, 3>& out_ready) noexcept {
        static constexpr std::array<float, 3> kMountYaws{
            0.5f * domain::kPi,
            domain::kPi,
            -0.5f * domain::kPi
        };

        std::array<domain::RangeObservation, 3> batch{};
        const bool in_dropout =
            in_window(gt.time_us, cfg_.range_dropout_start_us, cfg_.range_dropout_end_us);
        const domain::Quatf q_b2n = domain::euler_to_quat(gt.roll, gt.pitch, gt.yaw);

        for (std::size_t i = 0u; i < 3u; ++i) {
            auto& obs = batch[i];
            obs.header.sample_time_us  = gt.time_us;
            obs.header.publish_time_us = gt.time_us;
            obs.header.sequence        = ++dir_seq_[i];
            obs.header.frame_id        = domain::FrameId::Sensor;
            obs.header.source_id       = domain::SourceId::M01Sensor;
            obs.mount_yaw_rad          = kMountYaws[i];
            obs.mount_pitch_rad        = 0.0f;
            obs.max_range_m            = kObstacleToFMaxRangeM;
            obs.sensor_index           = static_cast<std::uint8_t>(i + 1u);
            obs.zone_count             = 4u;

            if (in_dropout) {
                obs.header.validity_flags = 0u;
                continue;
            }
            obs.header.validity_flags = domain::kValid;

            for (std::uint8_t z = 0u; z < 4u; ++z) {
                if (cfg_.inject_invalid_range_zone && i == 0u && z == 0u) {
                    obs.range_mm[z]    = 0u;
                    obs.zone_status[z] = 0u; // invalid/unknown
                    continue;
                }
                const float az = domain::wrap_pi(
                    kMountYaws[i] + (static_cast<float>(z) - 1.5f) * kDirectionalSpread);
                const domain::Vec3f dir_body{std::cos(az), std::sin(az), 0.0f};
                const domain::Vec3f dir_ned = rotate_body_to_ned(q_b2n, dir_body);

                bool hit = false;
                const float dist_m = env.raycast(gt.pos_ned, dir_ned, obs.max_range_m, hit);
                if (hit) {
                    const float noisy_m = domain::clampf(
                        dist_m + sample_gaussian(cfg_.range_noise_m),
                        0.05f, obs.max_range_m);
                    obs.range_mm[z]    = meters_to_mm(noisy_m);
                    obs.zone_status[z] = 1u; // occupied
                } else {
                    obs.range_mm[z]    = meters_to_mm(obs.max_range_m);
                    obs.zone_status[z] = 2u; // observed_free
                }
            }
        }

        (void)dir_delay_q_.push(gt.time_us + cfg_.range_delay_us, batch);
        if (!dir_delay_q_.pop_if_due(now_us, out_ready)) {
            return false;
        }
        for (std::size_t i = 0u; i < 3u; ++i) {
            out_ready[i].header.publish_time_us = now_us;
        }
        return true;
    }

    // 8. Inspection Camera Capture: returns deterministic encoded JPEG size
    // (~48..96 KiB) with Persisted outcome, or CameraTimeout if camera_fail is set.
    domain::CameraCaptureResult simulate_camera_capture(
        const domain::CameraCaptureRequest& req,
        domain::TimeUs now_us) noexcept {
        domain::CameraCaptureResult res{};
        res.completed_time_us = (now_us >= req.request_time_us) ? now_us : req.request_time_us;
        res.capture_id        = req.capture_id;
        res.target_id         = req.target_id;

        if (cfg_.camera_fail) {
            res.bytes_written = 0u;
            res.outcome       = domain::CaptureOutcome::CameraTimeout;
            return res;
        }

        constexpr std::uint32_t kSpan = (kCameraMaxBytes - kCameraMinBytes) + 1u;
        const std::uint32_t offset = static_cast<std::uint32_t>(rng_() % kSpan);
        res.bytes_written = kCameraMinBytes + offset;
        res.outcome       = domain::CaptureOutcome::Persisted;
        return res;
    }

private:
    // Fixed-capacity transport delay line backed by uav::runtime::StaticFifo.
    // Buffers one peeked head slot so pop_if_due() checks due_time_us without
    // losing ordering or needing dynamic allocation.
    template <typename T, std::size_t N>
    class DelayedFifo {
        static_assert(std::is_trivially_copyable_v<T>);

    public:
        struct Entry {
            domain::TimeUs due_time_us{0u};
            T payload{};
        };

        void clear() noexcept {
            fifo_.reset_for_wrap_test(0u);
            head_ = Entry{};
            has_head_ = false;
        }

        bool push(domain::TimeUs due_time_us, const T& payload) noexcept {
            const Entry entry{due_time_us, payload};
            if (!has_head_ && fifo_.empty()) {
                head_ = entry;
                has_head_ = true;
                return true;
            }
            return fifo_.try_push(entry);
        }

        bool pop_if_due(domain::TimeUs now_us, T& out) noexcept {
            if (!has_head_) {
                if (!fifo_.try_pop(head_)) {
                    return false;
                }
                has_head_ = true;
            }
            if (now_us < head_.due_time_us) {
                return false;
            }
            out = head_.payload;
            has_head_ = fifo_.try_pop(head_);
            return true;
        }

    private:
        runtime::StaticFifo<Entry, N> fifo_{};
        Entry head_{};
        bool has_head_{false};
    };

    static constexpr bool in_window(domain::TimeUs t_us,
                                    domain::TimeUs start_us,
                                    domain::TimeUs end_us) noexcept {
        return (end_us > start_us) && (t_us >= start_us) && (t_us < end_us);
    }

    static std::uint32_t compute_dt_us(domain::TimeUs t_us,
                                       domain::TimeUs& last_us,
                                       bool& has_last,
                                       std::uint32_t default_dt_us) noexcept {
        std::uint32_t dt = default_dt_us;
        if (has_last && t_us > last_us) {
            const domain::TimeUs diff = t_us - last_us;
            dt = static_cast<std::uint32_t>(std::min<domain::TimeUs>(diff, 500'000u));
        }
        last_us = t_us;
        has_last = true;
        return dt;
    }

    static std::int16_t quantize_i16(float value, float scale) noexcept {
        if (!std::isfinite(value) || scale <= 0.0f) {
            return 0;
        }
        const float counts = std::round(value / scale);
        const float clamped = domain::clampf(counts, -32768.0f, 32767.0f);
        return static_cast<std::int16_t>(clamped);
    }

    static std::uint16_t meters_to_mm(float meters) noexcept {
        if (!std::isfinite(meters)) {
            return 0u;
        }
        const float mm = domain::clampf(std::round(meters * 1000.0f), 0.0f, 65535.0f);
        return static_cast<std::uint16_t>(mm);
    }

    // Rotate vector v from Body FRD to Local NED using Hamilton unit quaternion q.
    static domain::Vec3f rotate_body_to_ned(const domain::Quatf& q,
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

    float sample_gaussian(float stddev) noexcept {
        if (stddev <= 0.0f) {
            return 0.0f;
        }
        return norm_(rng_) * stddev;
    }

    SensorFaultConfig cfg_{};
    std::mt19937 rng_{42u};
    std::normal_distribution<float> norm_{0.0f, 1.0f};

    DelayedFifo<domain::AidingSample, 32u> flow_delay_q_{};
    DelayedFifo<domain::AidingSample, 32u> down_tof_delay_q_{};
    DelayedFifo<domain::AidingSample, 32u> baro_delay_q_{};
    DelayedFifo<domain::AidingSample, 32u> mag_delay_q_{};
    DelayedFifo<domain::RangeObservation, 16u> multizone_delay_q_{};
    DelayedFifo<std::array<domain::RangeObservation, 3>, 16u> dir_delay_q_{};

    std::uint32_t imu_calls_{0u};
    std::uint32_t imu_dropped_{0u};
    std::uint32_t imu_seq_{0u};
    std::uint32_t multizone_seq_{0u};
    std::array<std::uint32_t, 3> dir_seq_{};

    domain::TimeUs last_imu_time_us_{0u};
    domain::TimeUs last_flow_time_us_{0u};
    domain::TimeUs last_down_tof_time_us_{0u};
    domain::TimeUs last_baro_time_us_{0u};
    domain::TimeUs last_mag_time_us_{0u};
    bool has_last_imu_{false};
    bool has_last_flow_{false};
    bool has_last_down_tof_{false};
    bool has_last_baro_{false};
    bool has_last_mag_{false};
};

} // namespace uav::sim
