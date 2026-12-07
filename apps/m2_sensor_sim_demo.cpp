// Milestone 2 Demonstration: Deterministic 6.0 s virtual warehouse flight
// exercising QuadrotorPlant + WarehouseEnvironment + SyntheticSensorSuite.
//
// Records ground truth SEPARATELY from noisy/biased/delayed/fault-injected
// synthetic sensor observations:
//   - results/m2_ground_truth.csv
//   - results/m2_synthetic_sensors.csv

#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"
#include "simulation/scenarios/scenario_config.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

namespace {

using namespace uav::domain;
using namespace uav::sim;

// Simple deterministic local flight test stimulus (not production M06/M07)
// that climbs to z = -1.8 m and cruises smoothly from x = 0.0 m to x = 6.5 m
// along y = 0.0 m over the pallet stack [2, 4] and magnetic zone [5.0].
ControlStatus compute_test_stimulus(const GroundTruthState& gt,
                                    TimeUs now_us) noexcept {
    const float t_s = static_cast<float>(now_us) * 1e-6f;

    // Target trajectory (smooth trapezoidal velocity profile):
    //   [0.0, 1.0) s : vertical climb to z = -1.8 m at x = 0.0 m
    //   [1.0, 2.0) s : smooth acceleration (1.86 m/s^2) to 1.86 m/s
    //   [2.0, 4.5) s : steady cruise across pallet [2..4] and magnetic zone [5.0]
    //   [4.5, 5.5) s : smooth deceleration to x = 6.5 m
    //   [5.5, 6.0] s : hover hold at (6.5, 0.0, -1.8) m
    const float target_z = -1.8f;
    const float target_y = 0.0f;
    const float target_yaw = 0.0f;

    constexpr float kTotalDist = 6.5f;
    constexpr float kRampT     = 1.0f;
    constexpr float kCruiseT   = 2.5f;
    constexpr float kCruiseV   = kTotalDist / (kRampT + kCruiseT); // 1.857 m/s
    constexpr float kAccel     = kCruiseV / kRampT;

    float target_x = 0.0f;
    float vx_ff = 0.0f;
    if (t_s >= 1.0f && t_s < 2.0f) {
        const float dt = t_s - 1.0f;
        target_x = 0.5f * kAccel * dt * dt;
        vx_ff = kAccel * dt;
    } else if (t_s >= 2.0f && t_s < 4.5f) {
        const float dt = t_s - 2.0f;
        target_x = 0.5f * kAccel * kRampT * kRampT + kCruiseV * dt;
        vx_ff = kCruiseV;
    } else if (t_s >= 4.5f && t_s < 5.5f) {
        const float rem = 5.5f - t_s;
        target_x = kTotalDist - 0.5f * kAccel * rem * rem;
        vx_ff = kAccel * rem;
    } else if (t_s >= 5.5f) {
        target_x = kTotalDist;
        vx_ff = 0.0f;
    }

    // Outer velocity/position loop (NED)
    const float vx_sp = clampf(vx_ff + 2.2f * (target_x - gt.pos_ned.x), -2.4f, 2.4f);
    const float vy_sp = clampf(1.8f * (target_y - gt.pos_ned.y), -1.2f, 1.2f);
    const float vz_sp = clampf(2.4f * (target_z - gt.pos_ned.z), -2.2f, 2.2f);

    const float ax_cmd = clampf(3.2f * (vx_sp - gt.vel_ned.x) + gt.vel_ned.x * QuadrotorPlant::kHorizontalDragS, -4.0f, 4.0f);
    const float ay_cmd = clampf(3.2f * (vy_sp - gt.vel_ned.y) + gt.vel_ned.y * QuadrotorPlant::kHorizontalDragS, -4.0f, 4.0f);
    const float az_cmd = clampf(4.5f * (vz_sp - gt.vel_ned.z), -6.0f, 6.0f);

    // Rotate horizontal acceleration into yaw-aligned body frame
    const float cy = std::cos(gt.yaw);
    const float sy = std::sin(gt.yaw);
    const float ax_b = ax_cmd * cy + ay_cmd * sy;
    const float ay_b = -ax_cmd * sy + ay_cmd * cy;

    // Small-angle desired attitude: ax_b = -sin(pitch)*g, ay_b = +sin(roll)*g
    const float pitch_sp = clampf(-ax_b / kGravity, -0.35f, 0.35f);
    const float roll_sp  = clampf( ay_b / kGravity, -0.35f, 0.35f);

    // Collective compensating vertical drag (hover = 0.50)
    const float coll = clampf(
        QuadrotorPlant::kHoverCollective -
            (az_cmd + gt.vel_ned.z * QuadrotorPlant::kVerticalDragS) / QuadrotorPlant::kThrustGainMps2,
        0.10f, 0.90f);

    // Damped attitude -> rate PD controller matching QuadrotorPlant inverse mixer
    const float p_sp = 6.0f * (roll_sp  - gt.roll);
    const float q_sp = 6.0f * (pitch_sp - gt.pitch);
    const float r_sp = 4.0f * wrap_pi(target_yaw - gt.yaw);

    const float u_roll  = clampf(0.18f * (p_sp - gt.gyro_body_rps.x), -0.15f, 0.15f);
    const float u_pitch = clampf(0.18f * (q_sp - gt.gyro_body_rps.y), -0.15f, 0.15f);
    const float u_yaw   = clampf(0.16f * (r_sp - gt.gyro_body_rps.z), -0.15f, 0.15f);

    ControlStatus ctrl{};
    ctrl.header.sample_time_us = now_us;
    ctrl.header.publish_time_us = now_us;
    ctrl.header.validity_flags = kValid;
    ctrl.header.frame_id = FrameId::BodyFrd;
    ctrl.header.source_id = SourceId::M07Stabilizer;
    ctrl.armed_output_active = 1u;

    ctrl.motor_cmd[0] = clampf(coll - u_roll + u_pitch - u_yaw, 0.0f, 1.0f);
    ctrl.motor_cmd[1] = clampf(coll + u_roll - u_pitch - u_yaw, 0.0f, 1.0f);
    ctrl.motor_cmd[2] = clampf(coll + u_roll + u_pitch + u_yaw, 0.0f, 1.0f);
    ctrl.motor_cmd[3] = clampf(coll - u_roll - u_pitch + u_yaw, 0.0f, 1.0f);
    return ctrl;
}

struct TruthHistoryEntry {
    TimeUs time_us{0u};
    float pos_x_m{0.0f};
    float pos_z_m{0.0f};
    float yaw_rad{0.0f};
    float true_agl_m{0.0f};
};

// Fixed-capacity ring storing recent ground-truth snapshots for exact
// sample-time error comparison despite sensor transport latency.
class TruthLookupRing {
public:
    static constexpr std::size_t kCap = 128u;

    void push(const GroundTruthState& gt) noexcept {
        buf_[head_ % kCap] = TruthHistoryEntry{
            gt.time_us, gt.pos_ned.x, gt.pos_ned.z, gt.yaw, gt.true_agl_m};
        ++head_;
        if (count_ < kCap) {
            ++count_;
        }
    }

    bool find_closest(TimeUs sample_time_us, TruthHistoryEntry& out) const noexcept {
        if (count_ == 0u) {
            return false;
        }
        std::size_t best_idx = 0u;
        TimeUs best_diff = UINT64_MAX;
        for (std::size_t i = 0u; i < count_; ++i) {
            const TimeUs t = buf_[i].time_us;
            const TimeUs diff = (t >= sample_time_us) ? (t - sample_time_us) : (sample_time_us - t);
            if (diff < best_diff) {
                best_diff = diff;
                best_idx = i;
            }
        }
        out = buf_[best_idx];
        return true;
    }

private:
    std::array<TruthHistoryEntry, kCap> buf_{};
    std::size_t head_{0u};
    std::size_t count_{0u};
};

const char* capture_outcome_name(CaptureOutcome outcome) noexcept {
    switch (outcome) {
        case CaptureOutcome::Persisted:        return "PERSISTED";
        case CaptureOutcome::BusyDeferred:     return "BUSY_DEFERRED";
        case CaptureOutcome::StorageThrottled: return "STORAGE_THROTTLED";
        case CaptureOutcome::CameraTimeout:    return "CAMERA_TIMEOUT";
        case CaptureOutcome::StorageError:     return "STORAGE_ERROR";
    }
    return "UNKNOWN";
}

} // namespace

int main(int argc, char* argv[]) {
    bool include_pillar = false;
    std::uint32_t seed = 42u;
    std::string out_dir = "results";

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--pillar") == 0) {
            include_pillar = true;
        } else if (std::strcmp(argv[i], "--seed") == 0 && (i + 1) < argc) {
            seed = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--out-dir") == 0 && (i + 1) < argc) {
            out_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            std::cout << "Usage: " << argv[0]
                      << " [--pillar] [--seed <u32>] [--out-dir <dir>]\n";
            return 0;
        }
    }

    const char* scenario_name = include_pillar ? "m2_warehouse_pillar" : "m2_warehouse_nominal";
    const WarehouseEnvironment env = WarehouseEnvironment::make_default_warehouse(include_pillar);

    // Base sensor configuration from scenario factory with deterministic 6.0 s demo window
    ScenarioSpec base_spec = make_scenario(include_pillar ? "unexpected_pillar" : "magnetic_and_pallet");
    SensorFaultConfig sensor_cfg = base_spec.sensor_cfg;
    sensor_cfg.seed = seed;
    sensor_cfg.baro_bias_m = 0.35f;
    sensor_cfg.flow_dropout_start_us = 3'500'000u; // 3.5 s .. 4.3 s optical-flow dropout
    sensor_cfg.flow_dropout_end_us   = 4'300'000u;

    QuadrotorPlant plant{};
    plant.reset({0.0f, 0.0f, 0.0f}, 0.0f);

    SyntheticSensorSuite sensors{sensor_cfg};
    TruthLookupRing truth_ring{};

    std::error_code ec{};
    std::filesystem::create_directories(out_dir, ec);
    const std::string gt_path = out_dir + "/m2_ground_truth.csv";
    const std::string sens_path = out_dir + "/m2_synthetic_sensors.csv";

    std::ofstream gt_file(gt_path);
    std::ofstream sens_file(sens_path);
    if (!gt_file.is_open() || !sens_file.is_open()) {
        std::cerr << "ERROR: Failed to open output CSV files in '" << out_dir << "'\n";
        return 1;
    }

    gt_file << std::fixed << std::setprecision(6);
    sens_file << std::fixed << std::setprecision(6);

    // Ground truth CSV metadata comments (environment geometry + seed)
    gt_file << "# meta,scenario=" << scenario_name
            << ",seed=" << sensor_cfg.seed
            << ",pillar=" << (include_pillar ? 1 : 0) << "\n";
    gt_file << "# room_bounds,"
            << env.room_min_ned().x << "," << env.room_min_ned().y << "," << env.room_min_ned().z << ","
            << env.room_max_ned().x << "," << env.room_max_ned().y << "," << env.room_max_ned().z << "\n";
    for (std::size_t i = 0u; i < env.obstacle_count(); ++i) {
        const BoxObstacle& obs = env.obstacle(i);
        gt_file << "# obstacle," << obs.name << ","
                << obs.min_ned.x << "," << obs.min_ned.y << "," << obs.min_ned.z << ","
                << obs.max_ned.x << "," << obs.max_ned.y << "," << obs.max_ned.z << ","
                << (obs.is_pallet ? 1 : 0) << "\n";
    }
    for (std::size_t i = 0u; i < env.mag_zone_count(); ++i) {
        const MagneticZone& mz = env.mag_zone(i);
        gt_file << "# mag_zone," << mz.name << ","
                << mz.center_ned.x << "," << mz.center_ned.y << "," << mz.center_ned.z << ","
                << mz.radius_m << "," << mz.yaw_bias_rad << "," << mz.field_norm_err << "\n";
    }
    gt_file << "# flow_dropout,"
            << (static_cast<double>(sensor_cfg.flow_dropout_start_us) * 1e-6) << ","
            << (static_cast<double>(sensor_cfg.flow_dropout_end_us) * 1e-6) << "\n";
    gt_file << "time_s,pos_x_m,pos_y_m,pos_z_m,vel_x_mps,vel_y_mps,vel_z_mps,"
            << "roll_rad,pitch_rad,yaw_rad,true_agl_m,floor_elev_ned_m,min_clearance_m,"
            << "mag_yaw_bias_rad,mag_field_norm_err,airborne,collided\n";

    // Synthetic sensors CSV metadata comments (strictly separate from ground truth)
    sens_file << "# meta,scenario=" << scenario_name
              << ",seed=" << sensor_cfg.seed
              << ",pillar=" << (include_pillar ? 1 : 0) << "\n";
    sens_file << "# units: imu=(ax,ay,az m/s^2), flow=(vx_est,vy_est m/s, raw_flow_x rad/s), "
              << "down_tof=(agl m), baro=(alt m), mag=(yaw rad, field_norm_err), "
              << "multizone_tof=(min_valid_m, center_mean_m, valid_zones)\n";
    sens_file << "sample_time_s,publish_time_s,sensor_type,valid,quality,v0,v1,v2,min_range_m,occupied_zones\n";

    // Quantitative summary accumulators
    float max_baro_err_m = 0.0f;
    double agl_off_pallet_sum = 0.0;
    std::uint32_t agl_off_pallet_cnt = 0u;
    double agl_on_pallet_sum = 0.0;
    std::uint32_t agl_on_pallet_cnt = 0u;
    float peak_mag_yaw_err_rad = 0.0f;
    float peak_mag_norm_err = 0.0f;
    std::uint32_t flow_total_count = 0u;
    std::uint32_t flow_dropout_count = 0u;
    float multizone_min_hit_m = SyntheticSensorSuite::kObstacleToFMaxRangeM;
    bool multizone_had_hit = false;
    bool any_collision = false;
    std::uint32_t imu_sample_count = 0u;

    CameraCaptureResult camera_result{};
    bool camera_triggered = false;

    constexpr TimeUs kDurationUs = 6'000'000u;
    constexpr TimeUs kStepUs = 1250u; // 800 Hz physics & IMU cadence
    constexpr float kDtS = 0.00125f;

    for (TimeUs t = 0u; t <= kDurationUs; t += kStepUs) {
        if (t > 0u) {
            const ControlStatus ctrl = compute_test_stimulus(plant.truth(), t);
            plant.step(ctrl, kDtS, env, t);
        }

        const GroundTruthState& gt = plant.truth();
        truth_ring.push(gt);
        any_collision = any_collision || gt.collided;

        // 1. 800 Hz IMU
        ImuRawSample imu{};
        if (sensors.sample_imu(gt, imu)) {
            ++imu_sample_count;
            if ((t % 10'000u) == 0u) {
                const float ax = static_cast<float>(imu.accel_raw[0]) * SyntheticSensorSuite::kAccelScale;
                const float ay = static_cast<float>(imu.accel_raw[1]) * SyntheticSensorSuite::kAccelScale;
                const float az = static_cast<float>(imu.accel_raw[2]) * SyntheticSensorSuite::kAccelScale;
                const double ts = static_cast<double>(imu.sample_time_us) * 1e-6;
                sens_file << ts << "," << ts << ",imu,1,255,"
                          << ax << "," << ay << "," << az << ",0.000000,0\n";
            }
        }

        // 2. 100 Hz Ground Truth logging + Optical Flow
        if ((t % 10'000u) == 0u) {
            float yaw_bias = 0.0f;
            float norm_err = 0.0f;
            env.magnetic_disturbance(gt.pos_ned, yaw_bias, norm_err);
            const float floor_z = env.floor_elevation_ned(gt.pos_ned.x, gt.pos_ned.y);
            const float min_clr = env.min_obstacle_clearance(gt.pos_ned);

            gt_file << (static_cast<double>(t) * 1e-6) << ","
                    << gt.pos_ned.x << "," << gt.pos_ned.y << "," << gt.pos_ned.z << ","
                    << gt.vel_ned.x << "," << gt.vel_ned.y << "," << gt.vel_ned.z << ","
                    << gt.roll << "," << gt.pitch << "," << gt.yaw << ","
                    << gt.true_agl_m << "," << floor_z << "," << min_clr << ","
                    << yaw_bias << "," << norm_err << ","
                    << (gt.airborne ? 1 : 0) << "," << (gt.collided ? 1 : 0) << "\n";

            AidingSample flow{};
            if (sensors.produce_optical_flow(gt, t, flow)) {
                ++flow_total_count;
                if (flow.valid == 0u) {
                    ++flow_dropout_count;
                }
                TruthHistoryEntry flow_ref{};
                const float agl_at_sample = truth_ring.find_closest(flow.sample_time_us, flow_ref)
                    ? flow_ref.true_agl_m : gt.true_agl_m;
                const float agl_scale = std::max(0.15f, agl_at_sample);
                const float vx_est = (flow.valid != 0u) ? (flow.v[0] * agl_scale) : 0.0f;
                const float vy_est = (flow.valid != 0u) ? (flow.v[1] * agl_scale) : 0.0f;
                sens_file << (static_cast<double>(flow.sample_time_us) * 1e-6) << ","
                          << (static_cast<double>(flow.publish_time_us) * 1e-6) << ",flow,"
                          << static_cast<unsigned>(flow.valid) << "," << flow.quality << ","
                          << vx_est << "," << vy_est << "," << flow.v[0] << ",0.000000,0\n";
            }
        }

        // 3. 50 Hz Downward ToF + Multizone ToF + Directional ToFs
        if ((t % 20'000u) == 0u) {
            AidingSample dtof{};
            if (sensors.produce_downward_tof(gt, env, t, dtof)) {
                if (dtof.valid != 0u) {
                    TruthHistoryEntry ref{};
                    if (truth_ring.find_closest(dtof.sample_time_us, ref) && ref.pos_z_m < -1.65f) {
                        if (ref.pos_x_m >= 0.7f && ref.pos_x_m <= 1.8f) {
                            agl_off_pallet_sum += static_cast<double>(dtof.v[0]);
                            ++agl_off_pallet_cnt;
                        } else if (ref.pos_x_m >= 2.2f && ref.pos_x_m <= 3.8f) {
                            agl_on_pallet_sum += static_cast<double>(dtof.v[0]);
                            ++agl_on_pallet_cnt;
                        }
                    }
                }
                sens_file << (static_cast<double>(dtof.sample_time_us) * 1e-6) << ","
                          << (static_cast<double>(dtof.publish_time_us) * 1e-6) << ",down_tof,"
                          << static_cast<unsigned>(dtof.valid) << "," << dtof.quality << ","
                          << dtof.v[0] << ",0.000000,0.000000,0.000000,0\n";
            }

            RangeObservation mtof{};
            if (sensors.produce_multizone_tof(gt, env, t, mtof)) {
                const bool valid = (mtof.header.validity_flags & kValid) != 0u;
                float min_occ_m = mtof.max_range_m;
                float min_valid_m = min_occ_m;
                float center_sum_m = 0.0f;
                int center_cnt = 0;
                int valid_cnt = 0;
                int occ_cnt = 0;

                if (valid) {
                    TruthHistoryEntry mtof_ref{};
                    const bool airborne_sample =
                        truth_ring.find_closest(mtof.header.sample_time_us, mtof_ref) &&
                        (mtof_ref.pos_z_m < -0.5f);
                    for (std::uint8_t z = 0u; z < mtof.zone_count; ++z) {
                        const float rm = static_cast<float>(mtof.range_mm[z]) * 0.001f;
                        if (mtof.zone_status[z] != 0u) {
                            ++valid_cnt;
                            min_valid_m = std::min(min_valid_m, rm);
                            if (z == 5u || z == 6u || z == 9u || z == 10u) {
                                center_sum_m += rm;
                                ++center_cnt;
                            }
                        }
                        if (mtof.zone_status[z] == 1u) {
                            ++occ_cnt;
                            min_occ_m = std::min(min_occ_m, rm);
                            if (airborne_sample && rm < multizone_min_hit_m) {
                                multizone_min_hit_m = rm;
                                multizone_had_hit = true;
                            }
                        }
                    }
                }
                const float center_mean_m = (center_cnt > 0)
                    ? (center_sum_m / static_cast<float>(center_cnt))
                    : mtof.max_range_m;

                sens_file << (static_cast<double>(mtof.header.sample_time_us) * 1e-6) << ","
                          << (static_cast<double>(mtof.header.publish_time_us) * 1e-6) << ",multizone_tof,"
                          << (valid ? 1 : 0) << "," << (valid ? 255 : 0) << ","
                          << min_valid_m << "," << center_mean_m << ","
                          << static_cast<float>(valid_cnt) << ","
                          << min_occ_m << "," << occ_cnt << "\n";
            }

            std::array<RangeObservation, 3> dir_tofs{};
            (void)sensors.produce_directional_tofs(gt, env, t, dir_tofs);
        }

        // 4. 25 Hz Barometer + Magnetometer
        if ((t % 40'000u) == 0u) {
            AidingSample baro{};
            if (sensors.produce_barometer(gt, t, baro)) {
                TruthHistoryEntry ref{};
                if (truth_ring.find_closest(baro.sample_time_us, ref)) {
                    const float err = std::fabs(baro.v[0] - (-ref.pos_z_m));
                    max_baro_err_m = std::max(max_baro_err_m, err);
                }
                sens_file << (static_cast<double>(baro.sample_time_us) * 1e-6) << ","
                          << (static_cast<double>(baro.publish_time_us) * 1e-6) << ",baro,"
                          << static_cast<unsigned>(baro.valid) << "," << baro.quality << ","
                          << baro.v[0] << ",0.000000,0.000000,0.000000,0\n";
            }

            AidingSample mag{};
            if (sensors.produce_magnetometer(gt, env, t, mag)) {
                TruthHistoryEntry ref{};
                if (truth_ring.find_closest(mag.sample_time_us, ref)) {
                    const float yaw_err = std::fabs(wrap_pi(mag.v[0] - ref.yaw_rad));
                    peak_mag_yaw_err_rad = std::max(peak_mag_yaw_err_rad, yaw_err);
                }
                peak_mag_norm_err = std::max(peak_mag_norm_err, mag.v[1]);
                sens_file << (static_cast<double>(mag.sample_time_us) * 1e-6) << ","
                          << (static_cast<double>(mag.publish_time_us) * 1e-6) << ",mag,"
                          << static_cast<unsigned>(mag.valid) << "," << mag.quality << ","
                          << mag.v[0] << "," << mag.v[1] << ",0.000000,0.000000,0\n";
            }
        }

        // 5. Inspection camera capture over pallet mid-flight (t = 3.0 s)
        if (!camera_triggered && t >= 3'000'000u) {
            camera_triggered = true;
            CameraCaptureRequest req{};
            req.request_time_us = t;
            req.capture_id = 1u;
            req.target_id = 401u;
            req.segment_id = 1u;
            req.vehicle_pos_ned = gt.pos_ned;
            camera_result = sensors.simulate_camera_capture(req, t + 180'000u);
        }
    }

    gt_file.close();
    sens_file.close();

    const double mean_off_pallet = (agl_off_pallet_cnt > 0u)
        ? (agl_off_pallet_sum / static_cast<double>(agl_off_pallet_cnt)) : 0.0;
    const double mean_on_pallet = (agl_on_pallet_cnt > 0u)
        ? (agl_on_pallet_sum / static_cast<double>(agl_on_pallet_cnt)) : 0.0;
    const double observed_pallet_step = mean_off_pallet - mean_on_pallet;

    const GroundTruthState& final_gt = plant.truth();
    std::cout << "=== Milestone 2: Virtual Warehouse & Synthetic Sensor Suite Demo ===\n"
              << "Scenario / Seed         : " << scenario_name
              << " | seed=" << sensor_cfg.seed
              << " | pillar=" << (include_pillar ? "ON" : "OFF") << "\n"
              << "Final Ground Truth Pos  : (" << std::fixed << std::setprecision(2)
              << final_gt.pos_ned.x << ", " << final_gt.pos_ned.y << ", " << final_gt.pos_ned.z
              << ") m NED (any_collision=" << (any_collision ? "YES" : "NO") << ")\n"
              << "IMU Samples Emitted     : " << imu_sample_count << " (800 Hz)\n"
              << "Max Barometer Error     : " << std::setprecision(3) << max_baro_err_m
              << " m (configured bias=" << sensor_cfg.baro_bias_m << " m)\n"
              << "Pallet AGL Step (ToF)   : " << std::setprecision(3) << observed_pallet_step
              << " m (off-pallet=" << mean_off_pallet << " m -> on-pallet=" << mean_on_pallet << " m)\n"
              << "Magnetic Anomaly Peak   : yaw_err=" << std::setprecision(3) << peak_mag_yaw_err_rad
              << " rad (" << std::setprecision(1) << (peak_mag_yaw_err_rad * 180.0f / kPi)
              << " deg), field_norm_err=" << std::setprecision(3) << peak_mag_norm_err << "\n"
              << "Optical Flow Dropouts   : " << flow_dropout_count << " / " << flow_total_count
              << " samples (window [3.50, 4.30) s)\n"
              << "Multizone ToF Min Hit   : " << std::setprecision(3)
              << (multizone_had_hit ? multizone_min_hit_m : SyntheticSensorSuite::kObstacleToFMaxRangeM)
              << " m (hit=" << (multizone_had_hit ? "YES" : "NO") << ")\n"
              << "Camera Capture Outcome  : " << capture_outcome_name(camera_result.outcome)
              << " (" << camera_result.bytes_written << " B, capture_id=" << camera_result.capture_id << ")\n"
              << "Outputs Written         : " << gt_path << " , " << sens_path << "\n";

    return 0;
}
