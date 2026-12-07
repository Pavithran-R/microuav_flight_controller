#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"
#include "simulation/scenarios/scenario_config.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>

using namespace uav::domain;
using namespace uav::sim;

#define CHECK(x) do { \
    if (!(x)) { \
        std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " << #x << '\n'; \
        std::exit(1); \
    } \
} while (false)

namespace {

template <typename T>
bool val_bit_equal(const T& a, const T& b) noexcept {
    return std::memcmp(&a, &b, sizeof(T)) == 0;
}

bool header_bit_equal(const MessageHeader& a, const MessageHeader& b) noexcept {
    return a.sample_time_us == b.sample_time_us &&
           a.publish_time_us == b.publish_time_us &&
           a.sequence == b.sequence &&
           a.validity_flags == b.validity_flags &&
           a.frame_id == b.frame_id &&
           a.source_id == b.source_id &&
           a.reserved == b.reserved;
}

bool imu_bit_equal(const ImuRawSample& a, const ImuRawSample& b) noexcept {
    return a.sample_time_us == b.sample_time_us &&
           std::memcmp(a.accel_raw, b.accel_raw, sizeof(a.accel_raw)) == 0 &&
           std::memcmp(a.gyro_raw, b.gyro_raw, sizeof(a.gyro_raw)) == 0 &&
           a.temp_raw == b.temp_raw &&
           a.status_flags == b.status_flags &&
           a.sequence == b.sequence &&
           a.dt_us == b.dt_us;
}

bool aiding_bit_equal(const AidingSample& a, const AidingSample& b) noexcept {
    return a.sample_time_us == b.sample_time_us &&
           a.publish_time_us == b.publish_time_us &&
           std::memcmp(a.v, b.v, sizeof(a.v)) == 0 &&
           a.dt_us == b.dt_us &&
           a.quality == b.quality &&
           a.kind == b.kind &&
           a.valid == b.valid;
}

bool range_bit_equal(const RangeObservation& a, const RangeObservation& b) noexcept {
    return header_bit_equal(a.header, b.header) &&
           std::memcmp(a.range_mm, b.range_mm, sizeof(a.range_mm)) == 0 &&
           std::memcmp(a.zone_status, b.zone_status, sizeof(a.zone_status)) == 0 &&
           val_bit_equal(a.mount_yaw_rad, b.mount_yaw_rad) &&
           val_bit_equal(a.mount_pitch_rad, b.mount_pitch_rad) &&
           val_bit_equal(a.max_range_m, b.max_range_m) &&
           a.sensor_index == b.sensor_index &&
           a.zone_count == b.zone_count;
}

bool camera_bit_equal(const CameraCaptureResult& a, const CameraCaptureResult& b) noexcept {
    return a.completed_time_us == b.completed_time_us &&
           a.capture_id == b.capture_id &&
           a.bytes_written == b.bytes_written &&
           a.target_id == b.target_id &&
           a.outcome == b.outcome &&
           a.reserved == b.reserved;
}

void test_warehouse_environment() {
    const WarehouseEnvironment env_nom = WarehouseEnvironment::make_default_warehouse(false);
    const WarehouseEnvironment env_pil = WarehouseEnvironment::make_default_warehouse(true);

    CHECK(env_nom.obstacle_count() >= 4u);
    CHECK(env_pil.obstacle_count() == env_nom.obstacle_count() + 1u);
    CHECK(env_nom.mag_zone_count() >= 1u);

    // 1. Wall and rack raycasts
    bool hit = false;
    const float d_far_wall = env_nom.raycast({0.0f, 0.0f, -1.5f}, {1.0f, 0.0f, 0.0f}, 20.0f, hit);
    CHECK(hit && std::fabs(d_far_wall - 12.0f) < 1e-3f);

    const float d_back_wall = env_nom.raycast({0.0f, 0.0f, -1.5f}, {-1.0f, 0.0f, 0.0f}, 10.0f, hit);
    CHECK(hit && std::fabs(d_back_wall - 1.0f) < 1e-3f);

    const float d_south_rack = env_nom.raycast({5.0f, 0.0f, -1.5f}, {0.0f, 1.0f, 0.0f}, 10.0f, hit);
    CHECK(hit && std::fabs(d_south_rack - 3.2f) < 1e-3f);

    const float d_ceiling = env_nom.raycast({0.0f, 0.0f, -1.5f}, {0.0f, 0.0f, -1.0f}, 10.0f, hit);
    CHECK(hit && std::fabs(d_ceiling - 3.5f) < 1e-3f);

    // Max-range miss check (far wall at 12 m > 4 m max range)
    const float d_miss = env_nom.raycast({0.0f, 0.0f, -1.5f}, {1.0f, 0.0f, 0.0f}, 4.0f, hit);
    CHECK(!hit && std::fabs(d_miss - 4.0f) < 1e-5f);

    // 2. Pallet floor_elevation_ned (-1.0 m) vs bare floor (0.0 m)
    CHECK(std::fabs(env_nom.floor_elevation_ned(0.5f, 0.0f) - 0.0f) < 1e-5f);
    CHECK(std::fabs(env_nom.floor_elevation_ned(3.0f, 0.0f) - (-1.0f)) < 1e-5f);
    CHECK(std::fabs(env_nom.floor_elevation_ned(3.0f, 2.0f) - 0.0f) < 1e-5f);
    CHECK(std::fabs(env_nom.floor_elevation_ned(5.0f, 0.0f) - 0.0f) < 1e-5f);

    // Downward raycast over pallet hits top at z=-1.0 (0.8 m below z=-1.8) vs floor at z=0.0 (1.8 m)
    const float d_down_floor = env_nom.raycast({0.5f, 0.0f, -1.8f}, {0.0f, 0.0f, 1.0f}, 8.0f, hit);
    CHECK(hit && std::fabs(d_down_floor - 1.8f) < 1e-3f);
    const float d_down_pallet = env_nom.raycast({3.0f, 0.0f, -1.8f}, {0.0f, 0.0f, 1.0f}, 8.0f, hit);
    CHECK(hit && std::fabs(d_down_pallet - 0.8f) < 1e-3f);

    // 3. Unexpected pillar hit when enabled vs miss when disabled
    const float d_pil_hit = env_pil.raycast({1.0f, 0.0f, -1.5f}, {1.0f, 0.0f, 0.0f}, 4.0f, hit);
    CHECK(hit && std::fabs(d_pil_hit - 2.7f) < 1e-3f);

    const float d_pil_miss = env_nom.raycast({1.0f, 0.0f, -1.5f}, {1.0f, 0.0f, 0.0f}, 4.0f, hit);
    CHECK(!hit && std::fabs(d_pil_miss - 4.0f) < 1e-5f);

    // 4. Magnetic disturbance zone inside vs outside
    float yaw_bias = 0.0f;
    float norm_err = 0.0f;
    env_nom.magnetic_disturbance({5.0f, 0.0f, -1.5f}, yaw_bias, norm_err);
    CHECK(std::fabs(yaw_bias - 0.85f) < 1e-4f);
    CHECK(std::fabs(norm_err - 0.42f) < 1e-4f);

    float mid_bias = 0.0f;
    float mid_err = 0.0f;
    env_nom.magnetic_disturbance({5.9f, 0.0f, -1.5f}, mid_bias, mid_err);
    CHECK(mid_bias > 0.5f && mid_bias < yaw_bias);
    CHECK(mid_err > 0.25f && mid_err < norm_err);

    env_nom.magnetic_disturbance({0.0f, 0.0f, -1.5f}, yaw_bias, norm_err);
    CHECK(std::fabs(yaw_bias) < 1e-6f);
    CHECK(std::fabs(norm_err) < 1e-6f);
}

void test_quadrotor_plant_dynamics() {
    const WarehouseEnvironment env = WarehouseEnvironment::make_default_warehouse(false);
    QuadrotorPlant plant{};
    plant.reset({0.0f, 0.0f, 0.0f}, 0.0f);

    // 1. Disarmed on ground: normal force yields accel_body_sf.z == -kGravity
    ControlStatus disarmed{};
    disarmed.armed_output_active = 0u;
    plant.step(disarmed, 0.00125f, env, 1250u);
    CHECK(!plant.truth().airborne);
    CHECK(std::fabs(plant.truth().pos_ned.z) < 1e-6f);
    CHECK(std::fabs(plant.truth().accel_body_sf.z - (-kGravity)) < 1e-5f);

    // Armed below hover collective on ground: normal force still cancels downward acceleration
    ControlStatus idle_armed{};
    idle_armed.armed_output_active = 1u;
    idle_armed.motor_cmd[0] = 0.30f;
    idle_armed.motor_cmd[1] = 0.30f;
    idle_armed.motor_cmd[2] = 0.30f;
    idle_armed.motor_cmd[3] = 0.30f;
    for (std::uint32_t k = 1u; k <= 100u; ++k) {
        plant.step(idle_armed, 0.00125f, env, static_cast<TimeUs>(k) * 1250u);
    }
    CHECK(!plant.truth().airborne);
    CHECK(std::fabs(plant.truth().pos_ned.z) < 1e-6f);
    CHECK(std::fabs(plant.truth().vel_ned.z) < 1e-6f);
    CHECK(std::fabs(plant.truth().accel_body_sf.z - (-kGravity)) < 1e-5f);

    // 2. Takeoff climb with collective = 0.65 > hover (0.50)
    ControlStatus climb{};
    climb.armed_output_active = 1u;
    climb.motor_cmd[0] = 0.65f;
    climb.motor_cmd[1] = 0.65f;
    climb.motor_cmd[2] = 0.65f;
    climb.motor_cmd[3] = 0.65f;
    for (std::uint32_t k = 1u; k <= 400u; ++k) { // 0.50 s
        plant.step(climb, 0.00125f, env, 200'000u + static_cast<TimeUs>(k) * 1250u);
    }
    CHECK(plant.truth().airborne);
    CHECK(plant.truth().pos_ned.z < -0.25f);
    CHECK(plant.truth().vel_ned.z < -0.5f);
    CHECK(plant.truth().true_agl_m > 0.25f);
    CHECK(!plant.truth().collided);

    // 3. Hover stability at z = -1.8 m with collective = 0.50
    plant.reset({0.0f, 0.0f, -1.8f}, 0.0f);
    ControlStatus hover{};
    hover.armed_output_active = 1u;
    hover.motor_cmd[0] = 0.50f;
    hover.motor_cmd[1] = 0.50f;
    hover.motor_cmd[2] = 0.50f;
    hover.motor_cmd[3] = 0.50f;
    for (std::uint32_t k = 1u; k <= 800u; ++k) { // 1.00 s
        plant.step(hover, 0.00125f, env, static_cast<TimeUs>(k) * 1250u);
    }
    CHECK(plant.truth().airborne);
    CHECK(std::fabs(plant.truth().pos_ned.z - (-1.8f)) < 1e-4f);
    CHECK(std::fabs(plant.truth().vel_ned.x) < 1e-4f);
    CHECK(std::fabs(plant.truth().vel_ned.y) < 1e-4f);
    CHECK(std::fabs(plant.truth().vel_ned.z) < 1e-4f);
    CHECK(std::fabs(plant.truth().roll) < 1e-5f);
    CHECK(std::fabs(plant.truth().pitch) < 1e-5f);
    CHECK(std::fabs(plant.truth().accel_body_sf.z - (-kGravity)) < 1e-4f);
    CHECK(!plant.truth().collided);
}

void test_deterministic_seed_repeatability() {
    const WarehouseEnvironment env = WarehouseEnvironment::make_default_warehouse(true);

    SensorFaultConfig cfg{};
    cfg.seed = 7777u;

    SensorFaultConfig cfg_diff = cfg;
    cfg_diff.seed = 8888u;

    SyntheticSensorSuite s1{cfg};
    SyntheticSensorSuite s2{cfg};
    SyntheticSensorSuite s_diff{cfg_diff};

    int imu_checked = 0;
    int flow_checked = 0;
    int dtof_checked = 0;
    int baro_checked = 0;
    int mag_checked = 0;
    int mtof_checked = 0;
    int dtofs_checked = 0;
    int diff_detected = 0;

    for (TimeUs t = 0u; t <= 200'000u; t += 5000u) {
        GroundTruthState gt{};
        gt.time_us = t;
        const float ts = static_cast<float>(t) * 1e-6f;
        gt.pos_ned = {1.5f + 4.0f * ts, 0.1f, -1.8f};
        gt.vel_ned = {1.2f, 0.05f, 0.0f};
        gt.accel_body_sf = {0.1f, -0.05f, -kGravity};
        gt.gyro_body_rps = {0.01f, -0.02f, 0.03f};
        gt.roll = 0.02f;
        gt.pitch = -0.04f;
        gt.yaw = 0.05f;
        gt.true_agl_m = std::max(0.15f, env.floor_elevation_ned(gt.pos_ned.x, gt.pos_ned.y) - gt.pos_ned.z);
        gt.airborne = true;

        ImuRawSample imu1{}, imu2{}, imu_d{};
        CHECK(s1.sample_imu(gt, imu1) && s2.sample_imu(gt, imu2));
        CHECK(imu_bit_equal(imu1, imu2));
        (void)s_diff.sample_imu(gt, imu_d);
        if (!imu_bit_equal(imu1, imu_d)) ++diff_detected;
        ++imu_checked;

        AidingSample fl1{}, fl2{};
        const bool fl_ok1 = s1.produce_optical_flow(gt, t, fl1);
        const bool fl_ok2 = s2.produce_optical_flow(gt, t, fl2);
        CHECK(fl_ok1 == fl_ok2);
        if (fl_ok1) {
            CHECK(aiding_bit_equal(fl1, fl2));
            ++flow_checked;
        }

        AidingSample dt1{}, dt2{};
        const bool dt_ok1 = s1.produce_downward_tof(gt, env, t, dt1);
        const bool dt_ok2 = s2.produce_downward_tof(gt, env, t, dt2);
        CHECK(dt_ok1 == dt_ok2);
        if (dt_ok1) {
            CHECK(aiding_bit_equal(dt1, dt2));
            ++dtof_checked;
        }

        AidingSample br1{}, br2{};
        const bool br_ok1 = s1.produce_barometer(gt, t, br1);
        const bool br_ok2 = s2.produce_barometer(gt, t, br2);
        CHECK(br_ok1 == br_ok2);
        if (br_ok1) {
            CHECK(aiding_bit_equal(br1, br2));
            ++baro_checked;
        }

        AidingSample mg1{}, mg2{};
        const bool mg_ok1 = s1.produce_magnetometer(gt, env, t, mg1);
        const bool mg_ok2 = s2.produce_magnetometer(gt, env, t, mg2);
        CHECK(mg_ok1 == mg_ok2);
        if (mg_ok1) {
            CHECK(aiding_bit_equal(mg1, mg2));
            ++mag_checked;
        }

        RangeObservation mz1{}, mz2{};
        const bool mz_ok1 = s1.produce_multizone_tof(gt, env, t, mz1);
        const bool mz_ok2 = s2.produce_multizone_tof(gt, env, t, mz2);
        CHECK(mz_ok1 == mz_ok2);
        if (mz_ok1) {
            CHECK(range_bit_equal(mz1, mz2));
            ++mtof_checked;
        }

        std::array<RangeObservation, 3> dr1{}, dr2{};
        const bool dr_ok1 = s1.produce_directional_tofs(gt, env, t, dr1);
        const bool dr_ok2 = s2.produce_directional_tofs(gt, env, t, dr2);
        CHECK(dr_ok1 == dr_ok2);
        if (dr_ok1) {
            for (std::size_t k = 0u; k < 3u; ++k) {
                CHECK(range_bit_equal(dr1[k], dr2[k]));
            }
            ++dtofs_checked;
        }
    }

    CameraCaptureRequest req{};
    req.request_time_us = 250'000u;
    req.capture_id = 7u;
    req.target_id = 101u;
    const CameraCaptureResult cam1 = s1.simulate_camera_capture(req, 400'000u);
    const CameraCaptureResult cam2 = s2.simulate_camera_capture(req, 400'000u);
    CHECK(camera_bit_equal(cam1, cam2));

    CHECK(imu_checked > 20);
    CHECK(flow_checked > 20);
    CHECK(dtof_checked > 20);
    CHECK(baro_checked > 20);
    CHECK(mag_checked > 20);
    CHECK(mtof_checked > 20);
    CHECK(dtofs_checked > 20);
    CHECK(diff_detected > 0);
}

void test_sensor_latency_bounds() {
    const WarehouseEnvironment env = WarehouseEnvironment::make_default_warehouse(false);

    SensorFaultConfig cfg{};
    cfg.seed = 99u;
    cfg.flow_delay_us     = 20'000u;
    cfg.down_tof_delay_us = 10'000u;
    cfg.baro_delay_us     = 15'000u;
    cfg.mag_delay_us      = 15'000u;
    cfg.range_delay_us    = 10'000u;

    SyntheticSensorSuite s{cfg};

    int flow_emitted = 0;
    int dtof_emitted = 0;
    int baro_emitted = 0;
    int mag_emitted = 0;
    int mtof_emitted = 0;
    int dir_emitted = 0;

    for (TimeUs t = 0u; t <= 150'000u; t += 5000u) {
        GroundTruthState gt{};
        gt.time_us = t;
        gt.pos_ned = {1.0f, 0.0f, -1.8f};
        gt.vel_ned = {1.0f, 0.0f, 0.0f};
        gt.true_agl_m = 1.8f;
        gt.airborne = true;

        AidingSample out{};
        if (s.produce_optical_flow(gt, t, out)) {
            CHECK(out.publish_time_us >= out.sample_time_us);
            CHECK((out.publish_time_us - out.sample_time_us) >= cfg.flow_delay_us);
            ++flow_emitted;
        } else {
            CHECK(t < cfg.flow_delay_us);
        }

        if (s.produce_downward_tof(gt, env, t, out)) {
            CHECK(out.publish_time_us >= out.sample_time_us);
            CHECK((out.publish_time_us - out.sample_time_us) >= cfg.down_tof_delay_us);
            ++dtof_emitted;
        } else {
            CHECK(t < cfg.down_tof_delay_us);
        }

        if (s.produce_barometer(gt, t, out)) {
            CHECK(out.publish_time_us >= out.sample_time_us);
            CHECK((out.publish_time_us - out.sample_time_us) >= cfg.baro_delay_us);
            ++baro_emitted;
        } else {
            CHECK(t < cfg.baro_delay_us);
        }

        if (s.produce_magnetometer(gt, env, t, out)) {
            CHECK(out.publish_time_us >= out.sample_time_us);
            CHECK((out.publish_time_us - out.sample_time_us) >= cfg.mag_delay_us);
            ++mag_emitted;
        } else {
            CHECK(t < cfg.mag_delay_us);
        }

        RangeObservation ro{};
        if (s.produce_multizone_tof(gt, env, t, ro)) {
            CHECK(ro.header.publish_time_us >= ro.header.sample_time_us);
            CHECK((ro.header.publish_time_us - ro.header.sample_time_us) >= cfg.range_delay_us);
            ++mtof_emitted;
        } else {
            CHECK(t < cfg.range_delay_us);
        }

        std::array<RangeObservation, 3> dirs{};
        if (s.produce_directional_tofs(gt, env, t, dirs)) {
            for (const auto& d : dirs) {
                CHECK(d.header.publish_time_us >= d.header.sample_time_us);
                CHECK((d.header.publish_time_us - d.header.sample_time_us) >= cfg.range_delay_us);
            }
            ++dir_emitted;
        } else {
            CHECK(t < cfg.range_delay_us);
        }
    }

    CHECK(flow_emitted >= 20);
    CHECK(dtof_emitted >= 20);
    CHECK(baro_emitted >= 20);
    CHECK(mag_emitted >= 20);
    CHECK(mtof_emitted >= 20);
    CHECK(dir_emitted >= 20);
}

void test_fault_injection_and_scenarios() {
    const WarehouseEnvironment env = WarehouseEnvironment::make_default_warehouse(true);

    // 1. Optical flow dropout, downward ToF dropout, range dropout, invalid range zones, baro spike, IMU drop, camera fail
    SensorFaultConfig cfg{};
    cfg.seed = 314u;
    cfg.flow_delay_us = 10'000u;
    cfg.down_tof_delay_us = 10'000u;
    cfg.baro_delay_us = 10'000u;
    cfg.range_delay_us = 10'000u;
    cfg.flow_dropout_start_us = 50'000u;
    cfg.flow_dropout_end_us   = 100'000u;
    cfg.down_tof_dropout_start_us = 50'000u;
    cfg.down_tof_dropout_end_us   = 100'000u;
    cfg.range_dropout_start_us    = 50'000u;
    cfg.range_dropout_end_us      = 100'000u;
    cfg.baro_spike_start_us   = 50'000u;
    cfg.baro_spike_end_us     = 100'000u;
    cfg.baro_spike_m          = 12.0f;
    cfg.imu_drop_every_n      = 5u;
    cfg.inject_invalid_range_zone = true;
    cfg.camera_fail           = true;

    SyntheticSensorSuite s{cfg};

    int flow_dropped = 0;
    int flow_valid = 0;
    int dtof_dropped = 0;
    int baro_spiked = 0;
    int baro_normal = 0;
    int range_dropped = 0;
    int invalid_zones_seen = 0;

    for (TimeUs t = 0u; t <= 160'000u; t += 10'000u) {
        GroundTruthState gt{};
        gt.time_us = t;
        gt.pos_ned = {1.0f, 0.0f, -1.8f};
        gt.vel_ned = {1.0f, 0.0f, 0.0f};
        gt.true_agl_m = 1.8f;
        gt.airborne = true;

        AidingSample fl{};
        if (s.produce_optical_flow(gt, t, fl)) {
            const bool expected_drop = (fl.sample_time_us >= 50'000u && fl.sample_time_us < 100'000u);
            if (expected_drop) {
                CHECK(fl.valid == 0u && fl.quality == 0u);
                ++flow_dropped;
            } else {
                CHECK(fl.valid == 1u && fl.quality > 0u);
                ++flow_valid;
            }
        }

        AidingSample dt{};
        if (s.produce_downward_tof(gt, env, t, dt)) {
            const bool expected_drop = (dt.sample_time_us >= 50'000u && dt.sample_time_us < 100'000u);
            if (expected_drop) {
                CHECK(dt.valid == 0u && dt.quality == 0u);
                ++dtof_dropped;
            } else {
                CHECK(dt.valid == 1u && dt.v[0] > 1.0f);
            }
        }

        AidingSample br{};
        if (s.produce_barometer(gt, t, br)) {
            const bool expected_spike = (br.sample_time_us >= 50'000u && br.sample_time_us < 100'000u);
            if (expected_spike) {
                CHECK(br.v[0] > 12.0f); // 1.8 m + 0.25 m bias + 12.0 m spike ~ 14.05 m
                ++baro_spiked;
            } else {
                CHECK(br.v[0] < 4.0f);
                ++baro_normal;
            }
        }

        RangeObservation ro{};
        if (s.produce_multizone_tof(gt, env, t, ro)) {
            const bool expected_drop = (ro.header.sample_time_us >= 50'000u && ro.header.sample_time_us < 100'000u);
            if (expected_drop) {
                CHECK(ro.header.validity_flags == 0u);
                ++range_dropped;
            } else {
                CHECK((ro.header.validity_flags & kValid) != 0u);
                CHECK(ro.zone_status[5] == 0u && ro.range_mm[5] == 0u);
                CHECK(ro.zone_status[6] == 0u && ro.range_mm[6] == 0u);
                ++invalid_zones_seen;
            }
        }
    }

    CHECK(flow_dropped == 5);
    CHECK(flow_valid >= 8);
    CHECK(dtof_dropped == 5);
    CHECK(baro_spiked == 5);
    CHECK(baro_normal >= 8);
    CHECK(range_dropped == 5);
    CHECK(invalid_zones_seen >= 8);

    // 2. IMU drop every Nth sample
    GroundTruthState gt_imu{};
    gt_imu.accel_body_sf = {0.0f, 0.0f, -kGravity};
    int imu_ok = 0;
    int imu_skip = 0;
    for (std::uint32_t i = 1u; i <= 50u; ++i) {
        gt_imu.time_us = static_cast<TimeUs>(i) * 1250u;
        ImuRawSample sample{};
        const bool ok = s.sample_imu(gt_imu, sample);
        if ((i % 5u) == 0u) {
            CHECK(!ok);
            ++imu_skip;
        } else {
            CHECK(ok);
            ++imu_ok;
        }
    }
    CHECK(imu_ok == 40 && imu_skip == 10 && s.imu_dropped_count() == 10u);

    // 3. Camera failure vs success
    CameraCaptureRequest req{};
    req.request_time_us = 100'000u;
    req.capture_id = 3u;
    req.target_id = 201u;
    const CameraCaptureResult fail_res = s.simulate_camera_capture(req, 250'000u);
    CHECK(fail_res.outcome == CaptureOutcome::CameraTimeout);
    CHECK(fail_res.bytes_written == 0u);

    SensorFaultConfig ok_cam_cfg{};
    ok_cam_cfg.seed = 42u;
    ok_cam_cfg.camera_fail = false;
    SyntheticSensorSuite s_cam_ok{ok_cam_cfg};
    const CameraCaptureResult ok_res = s_cam_ok.simulate_camera_capture(req, 250'000u);
    CHECK(ok_res.outcome == CaptureOutcome::Persisted);
    CHECK(ok_res.bytes_written >= SyntheticSensorSuite::kCameraMinBytes);
    CHECK(ok_res.bytes_written <= SyntheticSensorSuite::kCameraMaxBytes);

    // 4. Scenario factory checks
    const ScenarioSpec s_nom = make_scenario("nominal_warehouse");
    const ScenarioSpec s_pil = make_scenario("unexpected_pillar");
    const ScenarioSpec s_flw = make_scenario("flow_dropout");
    const ScenarioSpec s_mag = make_scenario("magnetic_and_pallet");
    const ScenarioSpec s_brs = make_scenario("sensor_fault_burst");
    const ScenarioSpec s_unk = make_scenario(nullptr);

    CHECK(!s_nom.include_unexpected_pillar && s_nom.waypoint_count >= 3u);
    CHECK(s_pil.include_unexpected_pillar && s_pil.waypoint_count >= 3u);
    CHECK(s_flw.sensor_cfg.flow_dropout_end_us > s_flw.sensor_cfg.flow_dropout_start_us);
    CHECK(s_mag.sensor_cfg.baro_bias_m >= 0.35f && s_mag.waypoint_count >= 3u);
    CHECK(s_brs.sensor_cfg.camera_fail && s_brs.sensor_cfg.imu_drop_every_n > 0u);
    CHECK(std::strcmp(s_unk.name, "nominal_warehouse") == 0);
}

} // namespace

int main() {
    test_warehouse_environment();
    test_quadrotor_plant_dynamics();
    test_deterministic_seed_repeatability();
    test_sensor_latency_bounds();
    test_fault_injection_and_scenarios();
    std::cout << "PASS: test_simulation (warehouse raycast/pallet/pillar/mag, quadrotor plant, bit-exact seed determinism, latencies, fault injection & scenarios)\n";
    return 0;
}
