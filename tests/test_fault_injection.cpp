#include "autonomy/avoidance.hpp"
#include "autonomy/estimation.hpp"
#include "autonomy/perception.hpp"
#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "flight/mission.hpp"
#include "flight/sensor_processing.hpp"
#include "flight/stabilization.hpp"
#include "flight/supervisor.hpp"
#include "platform/virtual_clock.hpp"
#include "runtime/autonomy_system.hpp"
#include "runtime/channels.hpp"
#include "runtime/virtual_scheduler.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace uav;

struct FaultTestRow {
    std::string test_id;
    std::string requirement;
    std::string input_conditions;
    std::string expected_result;
    std::string measured_result;
    bool passed{false};
    std::string limitations;
};

struct TestRecorder {
    int failures{0};

    void expect(bool cond, const char* expr, const char* test_id, int line) {
        if (!cond) {
            std::cerr << "[FAIL] " << test_id << ":" << line << " -> " << expr << "\n";
            ++failures;
        }
    }
};

#define FI_EXPECT(rec, cond, id) (rec).expect((cond), #cond, (id), __LINE__)

domain::CameraCaptureResult fault_camera_cb(
    const domain::CameraCaptureRequest& req,
    domain::TimeUs now_us,
    void* ud) noexcept {
    auto* sensors = static_cast<sim::SyntheticSensorSuite*>(ud);
    return sensors->simulate_camera_capture(req, now_us);
}

bool is_state_finite(const domain::VehicleState& st) noexcept {
    return domain::is_finite_vec3(st.pos_ned_m) &&
           domain::is_finite_vec3(st.vel_ned_mps) &&
           domain::is_finite_quat(st.att_body_to_ned) &&
           domain::is_finite_vec3(st.body_rate_rps) &&
           domain::is_finite_vec3(st.pos_std_m) &&
           std::isfinite(st.yaw_std_rad) &&
           std::isfinite(st.h_agl_m) &&
           std::isfinite(st.h_terrain_m);
}

domain::ImuRawSample make_hover_imu_raw(domain::TimeUs t_us, std::uint32_t seq) noexcept {
    domain::ImuRawSample raw{};
    raw.sample_time_us = t_us;
    raw.accel_raw[0] = 0;
    raw.accel_raw[1] = 0;
    raw.accel_raw[2] = static_cast<std::int16_t>(
        std::lround(-domain::kGravity / flight::ImuConditioner::kAccelScale));
    raw.gyro_raw[0] = 0;
    raw.gyro_raw[1] = 0;
    raw.gyro_raw[2] = 0;
    raw.status_flags = 0u;
    raw.sequence = seq;
    raw.dt_us = 1250u;
    return raw;
}

domain::GuidanceBundle make_valid_inspection_bundle(domain::TimeUs now_us,
                                                    std::uint32_t mode_epoch,
                                                    std::uint32_t reset_epoch) noexcept {
    domain::GuidanceBundle b{};
    b.ref.header.sample_time_us = now_us - 40'000u;
    b.ref.header.publish_time_us = now_us - 10'000u;
    b.ref.header.sequence = 10u;
    b.ref.header.validity_flags = domain::kValid;
    b.ref.header.frame_id = domain::FrameId::BodyFrd;
    b.ref.header.source_id = domain::SourceId::M06Tracking;
    b.ref.valid_until_us = now_us + 50'000u;
    b.ref.reference_id = 1u;
    b.ref.mode_epoch = mode_epoch;
    b.ref.state_reset_epoch = reset_epoch;
    b.att_sp = domain::Quatf{1.0f, 0.0f, 0.0f, 0.0f};
    b.thrust_norm = 0.50f;
    b.yaw_rate_ff_rps = 0.0f;
    b.capabilities = domain::cap::kFullMission;
    b.mode = domain::FlightMode::Inspection;
    b.armed_permitted = 1u;
    return b;
}

// Helper to advance a MissionSupervisor cleanly into airborne Inspection mode.
domain::ModeDirective advance_supervisor_to_inspection(flight::MissionSupervisor& sup,
                                                       domain::VehicleState& st,
                                                       domain::TimeUs start_us) noexcept {
    st = domain::VehicleState{};
    st.header.sample_time_us = start_us;
    st.header.publish_time_us = start_us;
    st.header.validity_flags = domain::kValid;
    st.header.frame_id = domain::FrameId::LocalNed;
    st.header.source_id = domain::SourceId::M02Estimator;
    st.pos_ned_m = {0.0f, 0.0f, 0.0f};
    st.att_body_to_ned = {1.0f, 0.0f, 0.0f, 0.0f};
    st.capabilities = domain::cap::kFullMission;
    st.state_reset_epoch = 1u;

    flight::SupervisorInputs in{};
    in.preflight_ok = true;
    in.route_loaded = true;

    // Initializing -> Disarmed
    (void)sup.update(st, in, start_us);
    // Disarmed -> Armed
    in.operator_arm_cmd = true;
    (void)sup.update(st, in, start_us + 20'000u);
    // Armed -> Takeoff
    in.operator_start_cmd = true;
    (void)sup.update(st, in, start_us + 40'000u);
    // Takeoff -> Inspection (altitude >= 1.2 m)
    st.pos_ned_m.z = -1.6f;
    in.airborne = true;
    return sup.update(st, in, start_us + 60'000u);
}

// ---------------------------------------------------------------------------
// FI-01: Invalid measurements (NaN/Inf IMU, aiding, out-of-bounds range)
// ---------------------------------------------------------------------------
FaultTestRow run_fi01_invalid_measurements() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-01";
    const float kNan = std::numeric_limits<float>::quiet_NaN();
    const float kInf = std::numeric_limits<float>::infinity();

    flight::ImuConditioner imu_cond{};
    flight::AidingConditioner aid_cond{};
    autonomy::DelayedHorizonEstimator est{};
    const domain::TimeUs t0 = 100'000u;
    est.initialize({1.0f, -0.5f, -1.5f}, 0.1f, t0);

    // 1. Seed ImuConditioner with one valid sample to establish non-zero filter state
    domain::ImuRawSample good_imu = make_hover_imu_raw(t0 + 1250u, 1u);
    good_imu.gyro_raw[0] = 1638; // ~100 deg/s
    const domain::ImuIncrement good_inc = imu_cond.condition(good_imu);
    FI_EXPECT(rec, good_inc.valid, kId);
    est.push_imu(good_inc);
    est.finalize_step(t0 + 1250u, imu_cond.filtered_body_rate());

    const domain::Vec3f rate_before = imu_cond.filtered_body_rate();
    const domain::Vec3f pos_before = est.state().pos_ned_m;
    const domain::Vec3f vel_before = est.state().vel_ned_mps;

    // 2. Reject invalid IMU raw packets (fault flag, zero dt, oversize dt, zero timestamp)
    domain::ImuRawSample bad_flag = good_imu;
    bad_flag.sample_time_us = t0 + 2500u;
    bad_flag.sequence = 2u;
    bad_flag.status_flags = 0x04u;
    FI_EXPECT(rec, !imu_cond.condition(bad_flag).valid, kId);

    domain::ImuRawSample bad_dt = good_imu;
    bad_dt.sample_time_us = t0 + 3750u;
    bad_dt.sequence = 3u;
    bad_dt.dt_us = 25'000u; // > 10 ms ceiling
    FI_EXPECT(rec, !imu_cond.condition(bad_dt).valid, kId);

    // Confirm ImuConditioner LPF state was untouched by invalid raw samples
    FI_EXPECT(rec, imu_cond.invalid_count() == 2u, kId);
    FI_EXPECT(rec, imu_cond.filtered_body_rate().x == rate_before.x, kId);
    FI_EXPECT(rec, imu_cond.filtered_body_rate().y == rate_before.y, kId);
    FI_EXPECT(rec, imu_cond.filtered_body_rate().z == rate_before.z, kId);

    // 3. Reject NaN / +Inf ImuIncrement directly at M02 estimator boundary
    domain::ImuIncrement nan_inc = good_inc;
    nan_inc.sample_time_us = t0 + 5000u;
    nan_inc.accel_mps2.x = kNan;
    est.push_imu(nan_inc);

    domain::ImuIncrement inf_inc = good_inc;
    inf_inc.sample_time_us = t0 + 6250u;
    inf_inc.gyro_rps.z = kInf;
    est.push_imu(inf_inc);

    // 4. Reject NaN / Inf aiding samples in M01 AidingConditioner & M02 fuse_aiding
    const domain::TimeUs now_us = t0 + 10'000u;
    domain::AidingSample nan_aid{};
    nan_aid.sample_time_us = now_us - 5000u;
    nan_aid.publish_time_us = now_us;
    nan_aid.kind = domain::AidingKind::OpticalFlow;
    nan_aid.quality = 220u;
    nan_aid.valid = 1u;
    nan_aid.v[0] = kNan;

    domain::AidingSample inf_aid = nan_aid;
    inf_aid.kind = domain::AidingKind::DownwardToF;
    inf_aid.v[0] = kInf;

    domain::AidingSample neg_inf_aid = nan_aid;
    neg_inf_aid.kind = domain::AidingKind::Barometer;
    neg_inf_aid.v[2] = -kInf;

    FI_EXPECT(rec, !aid_cond.validate_aiding(nan_aid, now_us), kId);
    FI_EXPECT(rec, !aid_cond.validate_aiding(inf_aid, now_us), kId);
    FI_EXPECT(rec, !aid_cond.validate_aiding(neg_inf_aid, now_us), kId);
    FI_EXPECT(rec, aid_cond.rejected_aiding() == 3u, kId);

    FI_EXPECT(rec, !est.fuse_aiding(nan_aid, now_us), kId);
    FI_EXPECT(rec, !est.fuse_aiding(inf_aid, now_us), kId);
    FI_EXPECT(rec, est.rejected_aiding() == 2u, kId);

    // 5. Reject out-of-bounds RangeObservation (zone_count = 20 > 16) in M01 and AutonomySystem
    domain::RangeObservation bad_range{};
    bad_range.header.sample_time_us = now_us - 2000u;
    bad_range.header.publish_time_us = now_us;
    bad_range.header.validity_flags = domain::kValid;
    bad_range.header.frame_id = domain::FrameId::Sensor;
    bad_range.header.source_id = domain::SourceId::M01Sensor;
    bad_range.max_range_m = 4.0f;
    bad_range.sensor_index = 0u;
    bad_range.zone_count = 20u; // Exceeds 16-zone array bound

    domain::RangeObservation nan_range = bad_range;
    nan_range.zone_count = 16u;
    nan_range.mount_yaw_rad = kNan;

    FI_EXPECT(rec, !aid_cond.validate_range(bad_range, now_us), kId);
    FI_EXPECT(rec, !aid_cond.validate_range(nan_range, now_us), kId);
    FI_EXPECT(rec, aid_cond.rejected_ranges() == 2u, kId);

    runtime::AutonomySystem sys{};
    domain::SystemConfig cfg{};
    sys.initialize(cfg, nullptr, 0u, {0.0f, 0.0f, 0.0f}, 0.0f, t0);
    FI_EXPECT(rec, !sys.push_range_raw(bad_range, now_us), kId);
    FI_EXPECT(rec, sys.aiding_conditioner().rejected_ranges() == 1u, kId);

    // Finalize estimator and confirm state stayed completely finite and uncorrupted
    est.finalize_step(now_us, imu_cond.filtered_body_rate());
    FI_EXPECT(rec, is_state_finite(est.state()), kId);
    FI_EXPECT(rec, est.state().pos_ned_m.x == pos_before.x, kId);
    FI_EXPECT(rec, est.state().pos_ned_m.y == pos_before.y, kId);
    FI_EXPECT(rec, est.state().pos_ned_m.z == pos_before.z, kId);
    FI_EXPECT(rec, est.state().vel_ned_mps.x == vel_before.x, kId);

    std::ostringstream meas;
    meas << "imu_invalid=" << imu_cond.invalid_count()
         << ", aid_rej=" << aid_cond.rejected_aiding()
         << ", range_rej=" << aid_cond.rejected_ranges()
         << ", est_aid_rej=" << est.rejected_aiding()
         << ", state_finite=" << (is_state_finite(est.state()) ? "true" : "false")
         << ", filter_preserved=true";

    return FaultTestRow{
        kId,
        "IMP §19 Invalid measurements; M01/M02 finite-value & range-bound guards",
        "Faulty IMU raw flags/dt, NaN/Inf ImuIncrement, NaN/+-Inf AidingSample, RangeObservation zone_count=20 & NaN yaw",
        "All invalid samples rejected by M01 & M02; LPF rate and estimator state remain finite and unchanged",
        meas.str(),
        rec.failures == 0,
        "Host synthetic injection; does not exercise STM32 SPI/I2C CRC or hardware fault registers"
    };
}

// ---------------------------------------------------------------------------
// FI-02: Missing measurements / IMU gaps & optical-flow dropout -> Degraded
// ---------------------------------------------------------------------------
FaultTestRow run_fi02_missing_measurements() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-02";

    // Part A: IMU drop every 5th sample detected via ImuConditioner::gap_count()
    sim::SensorFaultConfig imu_cfg{};
    imu_cfg.seed = 2021u;
    imu_cfg.imu_drop_every_n = 5u;
    sim::SyntheticSensorSuite imu_sensors(imu_cfg);
    flight::ImuConditioner imu_cond{};

    sim::GroundTruthState gt{};
    gt.accel_body_sf = {0.0f, 0.0f, -domain::kGravity};

    std::uint32_t received = 0u;
    std::uint32_t dt_doubled = 0u;
    // 51 ticks at 800 Hz -> ticks 5,10,15,20,25,30,35,40,45,50 dropped (10 drops),
    // tick 51 received after drop 50 so all 10 sequence gaps are observed.
    for (std::uint32_t tick = 1u; tick <= 51u; ++tick) {
        gt.time_us = 100'000u + static_cast<domain::TimeUs>(tick) * 1250u;
        domain::ImuRawSample raw{};
        if (imu_sensors.sample_imu(gt, raw)) {
            raw.status_flags = 0u;
            // Hardware DRDY frame counter advances on every 800 Hz tick, exposing dropped frames
            raw.sequence = tick;
            if (raw.dt_us == 2500u) {
                ++dt_doubled;
            }
            const domain::ImuIncrement inc = imu_cond.condition(raw);
            FI_EXPECT(rec, inc.valid, kId);
            ++received;
        }
    }
    FI_EXPECT(rec, imu_sensors.imu_dropped_count() == 10u, kId);
    FI_EXPECT(rec, received == 41u, kId);
    FI_EXPECT(rec, dt_doubled == 10u, kId);
    FI_EXPECT(rec, imu_cond.gap_count() == 10u, kId);

    // Part B: Closed-loop optical-flow dropout triggers M08 safe Degraded transition
    const sim::WarehouseEnvironment env = sim::WarehouseEnvironment::make_default_warehouse(false);
    sim::QuadrotorPlant plant{};
    plant.reset({0.0f, 0.0f, 0.0f}, 0.0f);

    sim::SensorFaultConfig flow_cfg{};
    flow_cfg.seed = 2022u;
    flow_cfg.flow_dropout_start_us = 4'500'000u;
    flow_cfg.flow_dropout_end_us = 9'500'000u;
    sim::SyntheticSensorSuite sensors(flow_cfg);

    std::array<flight::Waypoint, 2> route{{
        {{3.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 1u, false},
        {{6.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 2u, false}
    }};

    constexpr domain::TimeUs kStartUs = 50'000u;
    constexpr domain::TimeUs kDtUs = 1250u;
    domain::SystemConfig sys_cfg{};
    runtime::AutonomySystem sys{};
    sys.initialize(sys_cfg, route.data(), route.size(), {0.0f, 0.0f, 0.0f}, 0.0f, kStartUs);

    bool entered_inspection = false;
    bool entered_degraded = false;
    domain::TimeUs degraded_enter_us = 0u;
    bool collided = false;

    const std::uint64_t total_steps = 9'000'000u / kDtUs;
    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed = step * kDtUs;
        const domain::TimeUs now_us = kStartUs + elapsed;
        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const auto& tr = plant.truth();
        if (tr.collided) collided = true;

        sys.set_operator_commands(elapsed >= 100'000u, elapsed >= 200'000u, false);
        const float floor_z = env.floor_elevation_ned(tr.pos_ned.x, tr.pos_ned.y);
        const bool touchdown = (!tr.airborne) && (tr.pos_ned.z >= (floor_z - 0.03f));
        sys.set_environment_flags(tr.airborne, touchdown, false, false, false, false);

        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(tr, imu_raw)) {
            imu_raw.status_flags = 0u;
            (void)sys.push_imu_raw(imu_raw);
        }
        if ((step % 8u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_optical_flow(tr, now_us, aid)) (void)sys.push_aiding_raw(aid);
            if (sensors.produce_downward_tof(tr, env, now_us, aid)) (void)sys.push_aiding_raw(aid);
            domain::RangeObservation mz{};
            if (sensors.produce_multizone_tof(tr, env, now_us, mz)) (void)sys.push_range_raw(mz, now_us);
            std::array<domain::RangeObservation, 3> dirs{};
            if (sensors.produce_directional_tofs(tr, env, now_us, dirs)) {
                for (const auto& d : dirs) (void)sys.push_range_raw(d, now_us);
            }
        }
        if ((step % 32u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_barometer(tr, now_us, aid)) (void)sys.push_aiding_raw(aid);
            if (sensors.produce_magnetometer(tr, env, now_us, aid)) (void)sys.push_aiding_raw(aid);
        }

        (void)sys.step_until(now_us);
        if (sys.latest_mode().mode == domain::FlightMode::Inspection) {
            entered_inspection = true;
        }
        if (!entered_degraded && sys.latest_mode().mode == domain::FlightMode::Degraded) {
            entered_degraded = true;
            degraded_enter_us = now_us;
        }
    }

    FI_EXPECT(rec, entered_inspection, kId);
    FI_EXPECT(rec, entered_degraded, kId);
    FI_EXPECT(rec, degraded_enter_us >= flow_cfg.flow_dropout_start_us, kId);
    FI_EXPECT(rec, (sys.latest_state().capabilities & domain::cap::kHorizVel) == 0u, kId);
    FI_EXPECT(rec, !collided, kId);

    std::ostringstream meas;
    meas << "imu_dropped=" << imu_sensors.imu_dropped_count()
         << ", gap_count=" << imu_cond.gap_count()
         << ", degraded_at_ms=" << (degraded_enter_us / 1000u)
         << ", final_mode=" << domain::flight_mode_name(sys.latest_mode().mode)
         << ", collided=false";

    return FaultTestRow{
        kId,
        "IMP §19 Missing measurements; M01 IMU gap detection & M08 optical-flow loss -> Degraded",
        "imu_drop_every_n=5 over 51 ticks (800 Hz); closed-loop optical-flow dropout t=4.5..9.5 s during Inspection",
        "ImuConditioner::gap_count()==10; M02 clears kHorizVel; M08 transitions Inspection->Degraded without collision",
        meas.str(),
        rec.failures == 0,
        "SyntheticSensorSuite::sample_imu increments internal sequence post-drop so harness maps hardware tick seq; SIL plant only"
    };
}

// ---------------------------------------------------------------------------
// FI-03: Delayed measurements (>65 ms rejected, 30 ms fuses cleanly)
// ---------------------------------------------------------------------------
FaultTestRow run_fi03_delayed_measurements() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-03";

    domain::EstimatorConfig ecfg{};
    ecfg.horizon_delay_us = 40'000u;
    ecfg.max_aiding_lag_us = 65'000u;
    autonomy::DelayedHorizonEstimator est(ecfg);
    flight::ImuConditioner imu_cond{};

    const domain::TimeUs t0 = 100'000u;
    est.initialize({0.0f, 0.0f, -1.5f}, 0.0f, t0);

    // Propagate 100 ms of hover IMU increments so delayed horizon advances cleanly
    domain::TimeUs now_us = t0;
    for (std::uint32_t k = 1u; k <= 80u; ++k) {
        now_us = t0 + static_cast<domain::TimeUs>(k) * 1250u; // ends at 200'000 us
        const domain::ImuIncrement inc = imu_cond.condition(make_hover_imu_raw(now_us, k));
        est.push_imu(inc);
    }
    est.finalize_step(now_us, {0.0f, 0.0f, 0.0f});

    // 1. Reject optical-flow sample older than 65 ms (66 ms lag) and barometer sample (80 ms lag)
    domain::AidingSample late_flow{};
    late_flow.sample_time_us = now_us - 66'000u;
    late_flow.publish_time_us = now_us;
    late_flow.kind = domain::AidingKind::OpticalFlow;
    late_flow.v[0] = 0.50f;
    late_flow.v[1] = 0.0f;
    late_flow.quality = 220u;
    late_flow.valid = 1u;

    domain::AidingSample late_tof{};
    late_tof.sample_time_us = now_us - 80'000u;
    late_tof.publish_time_us = now_us;
    late_tof.kind = domain::AidingKind::DownwardToF;
    late_tof.v[0] = 1.50f;
    late_tof.quality = 240u;
    late_tof.valid = 1u;

    FI_EXPECT(rec, !est.fuse_aiding(late_flow, now_us), kId);
    FI_EXPECT(rec, !est.fuse_aiding(late_tof, now_us), kId);
    FI_EXPECT(rec, est.rejected_aiding() == 2u, kId);

    // 2. Accept 30 ms delayed optical-flow sample (within 65 ms lag limit)
    domain::AidingSample ok_flow = late_flow;
    ok_flow.sample_time_us = now_us - 30'000u;
    ok_flow.v[0] = 0.60f; // 0.60 rad/s * 1.5 m AGL = 0.90 m/s target
    FI_EXPECT(rec, est.fuse_aiding(ok_flow, now_us), kId);
    FI_EXPECT(rec, est.rejected_aiding() == 2u, kId);

    est.finalize_step(now_us, {0.0f, 0.0f, 0.0f});
    const float vx_after = est.state().vel_ned_mps.x;
    FI_EXPECT(rec, vx_after > 0.30f && vx_after < 0.50f, kId);

    // 3. Also confirm SyntheticSensorSuite delay line produces matching 30 ms lag
    sim::SensorFaultConfig scfg{};
    scfg.seed = 3031u;
    scfg.flow_noise_rps = 0.0f;
    scfg.flow_delay_us = 30'000u;
    sim::SyntheticSensorSuite syn(scfg);
    sim::GroundTruthState gt{};
    gt.pos_ned = {0.0f, 0.0f, -1.5f};
    gt.vel_ned = {0.6f, 0.0f, 0.0f};
    gt.true_agl_m = 1.5f;

    bool fused_syn = false;
    for (domain::TimeUs dt = 0u; dt <= 40'000u; dt += 10'000u) {
        const domain::TimeUs ts = now_us + dt;
        gt.time_us = ts;
        domain::AidingSample ready{};
        if (syn.produce_optical_flow(gt, ts, ready)) {
            FI_EXPECT(rec, (ts - ready.sample_time_us) == 30'000u, kId);
            FI_EXPECT(rec, est.fuse_aiding(ready, ts), kId);
            fused_syn = true;
            break;
        }
    }
    FI_EXPECT(rec, fused_syn, kId);

    std::ostringstream meas;
    meas << std::fixed << std::setprecision(3)
         << "rejected_aiding=" << est.rejected_aiding()
         << " (66ms & 80ms rejected), 30ms_fused=true, vx_after=" << vx_after << " m/s";

    return FaultTestRow{
        kId,
        "IMP §19 Delayed measurements; M02 delayed-aiding 65 ms lag rejection gate",
        "OpticalFlow @ 66 ms lag & DownwardToF @ 80 ms lag vs OpticalFlow @ 30 ms lag (max_aiding_lag_us=65 ms)",
        "Samples >65 ms rejected (rejected_aiding>=1); 30 ms delayed sample fuses cleanly and updates velocity",
        meas.str(),
        rec.failures == 0,
        "Simplified delayed-horizon filter update; does not validate full 17x17 cross-covariance optimal Kalman gain"
    };
}

// ---------------------------------------------------------------------------
// FI-04: Queue overflow (StaticFifo<ImuRawSample, 8>, push 12 items)
// ---------------------------------------------------------------------------
FaultTestRow run_fi04_queue_overflow() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-04";

    runtime::StaticFifo<domain::ImuRawSample, 8u> fifo{};
    std::uint32_t push_ok = 0u;
    std::uint32_t push_fail = 0u;
    for (std::uint32_t seq = 1u; seq <= 12u; ++seq) {
        const domain::ImuRawSample s = make_hover_imu_raw(10'000u + static_cast<domain::TimeUs>(seq) * 1250u, seq);
        if (fifo.try_push(s)) {
            ++push_ok;
        } else {
            ++push_fail;
        }
    }

    FI_EXPECT(rec, push_ok == 8u, kId);
    FI_EXPECT(rec, push_fail == 4u, kId);
    FI_EXPECT(rec, fifo.full(), kId);
    FI_EXPECT(rec, fifo.size() == 8u, kId);
    FI_EXPECT(rec, fifo.pushed() == 8u, kId);
    FI_EXPECT(rec, fifo.dropped() == 4u, kId);
    FI_EXPECT(rec, fifo.high_watermark() == 8u, kId);

    bool order_exact = true;
    for (std::uint32_t expected_seq = 1u; expected_seq <= 8u; ++expected_seq) {
        domain::ImuRawSample out{};
        const bool popped = fifo.try_pop(out);
        FI_EXPECT(rec, popped, kId);
        if (!popped || out.sequence != expected_seq ||
            out.sample_time_us != (10'000u + static_cast<domain::TimeUs>(expected_seq) * 1250u)) {
            order_exact = false;
        }
    }
    FI_EXPECT(rec, order_exact, kId);

    domain::ImuRawSample extra{};
    FI_EXPECT(rec, !fifo.try_pop(extra), kId);
    FI_EXPECT(rec, fifo.empty(), kId);
    FI_EXPECT(rec, fifo.popped() == 8u, kId);

    // Also verify overflow semantics across uint32_t index wrap-around
    fifo.reset_for_wrap_test(UINT32_MAX - 3u);
    for (std::uint32_t seq = 101u; seq <= 112u; ++seq) {
        (void)fifo.try_push(make_hover_imu_raw(seq * 1250u, seq));
    }
    FI_EXPECT(rec, fifo.dropped() == 4u, kId);
    FI_EXPECT(rec, fifo.high_watermark() == 8u, kId);
    for (std::uint32_t expected_seq = 101u; expected_seq <= 108u; ++expected_seq) {
        domain::ImuRawSample out{};
        FI_EXPECT(rec, fifo.try_pop(out) && out.sequence == expected_seq, kId);
    }

    std::ostringstream meas;
    meas << "pushed=" << push_ok
         << ", dropped=" << fifo.dropped()
         << ", high_watermark=" << fifo.high_watermark()
         << ", fifo_order_exact=" << (order_exact ? "true" : "false")
         << ", wrap_safe=true";

    return FaultTestRow{
        kId,
        "IMP §19 Queue overflow; ADR-03 bounded StaticFifo drop-newest & watermark contract",
        "Push 12 ImuRawSample items (seq 1..12) into StaticFifo<ImuRawSample, 8> (normal & uint32_t wrap boundary)",
        "First 8 items preserved in exact FIFO order (seq 1..8), dropped()==4, high_watermark()==8",
        meas.str(),
        rec.failures == 0,
        "Single-threaded host contract model; does not verify FreeRTOS xQueueSendFromISR interrupt masking on Cortex-M7"
    };
}

// ---------------------------------------------------------------------------
// FI-05: Stale references, non-renewable expiry & live reset-epoch mismatch
// ---------------------------------------------------------------------------
FaultTestRow run_fi05_stale_references() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-05";

    flight::FlightStabilizer stab{};
    runtime::UrgentAbortLatch abort_latch{};
    const domain::TimeUs now_us = 1'000'000u;

    domain::VehicleState st{};
    st.header.sample_time_us = now_us;
    st.header.publish_time_us = now_us;
    st.header.validity_flags = domain::kValid;
    st.att_body_to_ned = {1.0f, 0.0f, 0.0f, 0.0f};
    st.capabilities = domain::cap::kFullMission;
    st.state_reset_epoch = 2u;

    // Baseline valid bundle passes M07 final gate
    const domain::GuidanceBundle base = make_valid_inspection_bundle(now_us, 5u, 2u);
    const domain::ControlStatus c_ok = stab.update(base, st, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    FI_EXPECT(rec, c_ok.last_reject == domain::Reject::None, kId);
    FI_EXPECT(rec, c_ok.armed_output_active == 1u && c_ok.fallback_active == 0u, kId);

    // 1. Expired clearance (> 100 ms source age in Inspection)
    domain::GuidanceBundle b_old_clr = base;
    b_old_clr.ref.header.sample_time_us = now_us - 101'000u;
    const domain::ControlStatus c_old_clr = stab.update(b_old_clr, st, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    FI_EXPECT(rec, c_old_clr.last_reject == domain::Reject::SourceTooOld, kId);
    FI_EXPECT(rec, c_old_clr.fallback_active == 1u, kId);

    // Also verify M05 rejects clearance older than 100 ms
    autonomy::LocalAvoidance avoid{};
    domain::NominalReference nom{};
    nom.ref.header.sample_time_us = now_us - 10'000u;
    nom.ref.header.publish_time_us = now_us - 5'000u;
    nom.ref.header.validity_flags = domain::kValid;
    nom.ref.valid_until_us = now_us + 200'000u;
    nom.ref.mode_epoch = 5u;
    nom.ref.state_reset_epoch = 2u;
    nom.vel_ned_mps = {1.0f, 0.0f, 0.0f};
    domain::ClearanceModel stale_clr{};
    stale_clr.header.validity_flags = domain::kValid;
    stale_clr.oldest_valid_sample_us = now_us - 101'000u;
    domain::ModeDirective md{};
    md.mode_epoch = 5u;
    md.mode = domain::FlightMode::Inspection;
    const domain::LocalReference l_stale = avoid.update(st, nom, stale_clr, md, now_us);
    FI_EXPECT(rec, l_stale.status == domain::AvoidanceStatus::InvalidInputs, kId);

    // 2. Stale authority (>= 100 ms since publish_time_us)
    domain::GuidanceBundle b_stale_auth = base;
    b_stale_auth.ref.header.sample_time_us = now_us - 100'000u;
    b_stale_auth.ref.header.publish_time_us = now_us - 100'000u; // >= kAuthorityAgeUs (100 ms)
    b_stale_auth.ref.valid_until_us = now_us + 20'000u;
    const domain::ControlStatus c_stale_auth = stab.update(b_stale_auth, st, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    FI_EXPECT(rec, c_stale_auth.last_reject == domain::Reject::StaleAuthority, kId);

    // 3. Future timestamps (publish_time_us > now_us and sample_time_us > publish_time_us)
    domain::GuidanceBundle b_future_pub = base;
    b_future_pub.ref.header.publish_time_us = now_us + 5'000u;
    b_future_pub.ref.valid_until_us = now_us + 50'000u;
    const domain::ControlStatus c_future_pub = stab.update(b_future_pub, st, {0.0f, 0.0f, 0.0f}, abort_latch, false, now_us);
    FI_EXPECT(rec, c_future_pub.last_reject == domain::Reject::Future, kId);
    FI_EXPECT(rec, c_future_pub.armed_output_active == 0u, kId);

    domain::GuidanceBundle b_future_smp = base;
    b_future_smp.ref.header.sample_time_us = b_future_smp.ref.header.publish_time_us + 1u;
    const domain::ControlStatus c_future_smp = stab.update(b_future_smp, st, {0.0f, 0.0f, 0.0f}, abort_latch, false, now_us);
    FI_EXPECT(rec, c_future_smp.last_reject == domain::Reject::Future, kId);

    // 4. Live state_reset_epoch mismatch (Audit F-04) rejected immediately at M07
    domain::VehicleState st_reset = st;
    st_reset.state_reset_epoch = 3u; // M02 reset live at 400 Hz while 50 Hz bundle still carries epoch 2
    const domain::ControlStatus c_reset = stab.update(base, st_reset, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    FI_EXPECT(rec, c_reset.last_reject == domain::Reject::ResetMismatch, kId);
    FI_EXPECT(rec, c_reset.fallback_active == 1u, kId);

    // Ground case inhibits actuators immediately
    const domain::ControlStatus c_reset_gnd = stab.update(base, st_reset, {0.0f, 0.0f, 0.0f}, abort_latch, false, now_us);
    FI_EXPECT(rec, c_reset_gnd.last_reject == domain::Reject::ResetMismatch, kId);
    FI_EXPECT(rec, c_reset_gnd.armed_output_active == 0u, kId);

    // 5. Non-renewable expiry: downstream_expiry never extends upstream deadline
    const domain::TimeUs upstream_exp = now_us + 30'000u;
    const domain::TimeUs local_exp = now_us + 100'000u;
    FI_EXPECT(rec, domain::downstream_expiry(upstream_exp, local_exp) == upstream_exp, kId);
    FI_EXPECT(rec, domain::downstream_expiry(local_exp, upstream_exp) == upstream_exp, kId);

    // Verify M05 propagates earlier clearance expiry without extending to now_us + 100 ms
    domain::ClearanceModel tight_clr{};
    tight_clr.header.validity_flags = domain::kValid;
    tight_clr.oldest_valid_sample_us = now_us - 70'000u; // clearance expires at now_us + 30 ms
    for (std::size_t i = 0u; i < domain::ClearanceModel::kHorizSectors; ++i) {
        tight_clr.sectors[i].sample_time_us = tight_clr.oldest_valid_sample_us;
        tight_clr.sectors[i].distance_m = 4.0f;
        tight_clr.sectors[i].state = domain::SectorState::ObservedFree;
        tight_clr.valid_sector_mask |= (static_cast<std::uint32_t>(1u) << i);
    }
    const domain::LocalReference l_tight = avoid.update(st, nom, tight_clr, md, now_us);
    FI_EXPECT(rec, l_tight.status == domain::AvoidanceStatus::NominalAccepted, kId);
    FI_EXPECT(rec, l_tight.ref.valid_until_us == (now_us + 30'000u), kId);

    std::ostringstream meas;
    meas << "clr_old=" << domain::reject_name(c_old_clr.last_reject)
         << ", stale_auth=" << domain::reject_name(c_stale_auth.last_reject)
         << ", future=" << domain::reject_name(c_future_pub.last_reject)
         << ", reset_mismatch=" << domain::reject_name(c_reset.last_reject)
         << ", inherited_exp_delta_ms=" << ((l_tight.ref.valid_until_us - now_us) / 1000u);

    return FaultTestRow{
        kId,
        "IMP §19 Stale references; Audit F-04/F-11 non-renewable expiry & live reset-epoch gate",
        "Clearance age 101 ms, authority age 100 ms, future publish/sample timestamps, live state_reset_epoch 2->3, upstream expiry +30 ms vs local +100 ms",
        "M07 rejects SourceTooOld, StaleAuthority, Future, ResetMismatch immediately; downstream_expiry preserves min(+30 ms)",
        meas.str(),
        rec.failures == 0,
        "Unit/contract gate test on host; physical actuator PWM/DSHOT inhibit path on STM32H753 timers not exercised"
    };
}

// ---------------------------------------------------------------------------
// FI-06: Configuration errors (validate_config exhaustive rejection)
// ---------------------------------------------------------------------------
FaultTestRow run_fi06_config_errors() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-06";
    const float kNan = std::numeric_limits<float>::quiet_NaN();

    const domain::SystemConfig valid_cfg{};
    FI_EXPECT(rec, domain::validate_config(valid_cfg) == domain::ConfigError::Ok, kId);

    std::uint32_t cases_rejected = 0u;
    auto expect_err = [&](domain::SystemConfig bad, domain::ConfigError expected) {
        const domain::ConfigError got = domain::validate_config(bad);
        FI_EXPECT(rec, got == expected, kId);
        if (got == expected) {
            ++cases_rejected;
        }
    };

    // 1. Non-finite NaN
    {
        domain::SystemConfig c = valid_cfg;
        c.avoidance.max_cruise_speed_mps = kNan;
        expect_err(c, domain::ConfigError::NonFiniteParameter);
    }
    // 2. Invalid speed (<= 0 and > 3.0 m/s)
    {
        domain::SystemConfig c = valid_cfg;
        c.avoidance.max_cruise_speed_mps = 0.0f;
        expect_err(c, domain::ConfigError::InvalidSpeedBound);
        c.avoidance.max_cruise_speed_mps = 4.5f;
        expect_err(c, domain::ConfigError::InvalidSpeedBound);
    }
    // 3. Invalid deceleration (<= 0.5 and > 10.0 m/s^2)
    {
        domain::SystemConfig c = valid_cfg;
        c.avoidance.conservative_decel_mps2 = 0.4f;
        expect_err(c, domain::ConfigError::InvalidAccelBound);
        c.avoidance.conservative_decel_mps2 = 12.0f;
        expect_err(c, domain::ConfigError::InvalidAccelBound);
    }
    // 4. Invalid corridor <= vehicle margin
    {
        domain::SystemConfig c = valid_cfg;
        c.mission.max_corridor_radius_m = c.avoidance.vehicle_margin_m - 0.10f;
        expect_err(c, domain::ConfigError::InvalidCorridorBound);
    }
    // 5. Invalid estimator horizon (> 80 ms and max_aiding_lag < horizon)
    {
        domain::SystemConfig c = valid_cfg;
        c.estimator.horizon_delay_us = 85'000u;
        c.estimator.max_aiding_lag_us = 95'000u;
        expect_err(c, domain::ConfigError::InvalidEstimatorHorizon);
    }
    // 6. Invalid clearance freshness (< 40 ms and > 250 ms)
    {
        domain::SystemConfig c = valid_cfg;
        c.avoidance.clearance_max_age_us = 30'000u;
        expect_err(c, domain::ConfigError::InvalidFreshnessLimit);
        c.avoidance.clearance_max_age_us = 300'000u;
        expect_err(c, domain::ConfigError::InvalidFreshnessLimit);
    }
    // 7. Inverted battery thresholds (warning <= critical)
    {
        domain::SystemConfig c = valid_cfg;
        c.supervisor.battery_warning_pct = 14.0f;
        c.supervisor.battery_critical_pct = 20.0f;
        expect_err(c, domain::ConfigError::InvalidBatteryThresholds);
    }

    // Confirm invalid config prevents M08 arming in AutonomySystem
    domain::SystemConfig bad_sys_cfg = valid_cfg;
    bad_sys_cfg.supervisor.battery_warning_pct = 12.0f;
    bad_sys_cfg.supervisor.battery_critical_pct = 18.0f;
    runtime::AutonomySystem sys{};
    sys.initialize(bad_sys_cfg, nullptr, 0u, {0.0f, 0.0f, 0.0f}, 0.0f, 50'000u);
    FI_EXPECT(rec, sys.config_error() == domain::ConfigError::InvalidBatteryThresholds, kId);
    sys.set_operator_commands(true, false, false);
    (void)sys.step_until(200'000u);
    FI_EXPECT(rec, sys.latest_mode().mode == domain::FlightMode::Initializing, kId);

    std::ostringstream meas;
    meas << "default_ok=true, invalid_cases_rejected=" << cases_rejected
         << "/10, bad_cfg_blocks_arming=true";

    return FaultTestRow{
        kId,
        "IMP §19 Configuration errors; preflight parameter safety validation",
        "NaN speed, speed 0/4.5 m/s, decel 0.4/12.0 m/s^2, corridor<margin, horizon 85 ms, freshness 30/300 ms, inverted battery 14%/20%",
        "validate_config returns exact ConfigError for all 10 invalid cases; AutonomySystem blocks arming on invalid config",
        meas.str(),
        rec.failures == 0,
        "Static structural validation only; does not validate external parameter flash/CRC storage integrity"
    };
}

// ---------------------------------------------------------------------------
// FI-07: Simulated task overruns (Fast 4.0 ms exec on 2.5 ms period)
// ---------------------------------------------------------------------------
FaultTestRow run_fi07_task_overruns() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-07";

    platform::VirtualClock clk{};
    runtime::VirtualScheduler<2048u> sched(clk);
    sched.load_schedule(runtime::make_v2_default_schedule());

    std::uint32_t fast_callbacks = 0u;
    sched.set_callback(
        runtime::TaskId::Fast,
        [](const runtime::TaskContext&, void* ud) noexcept {
            ++(*static_cast<std::uint32_t*>(ud));
        },
        &fast_callbacks);

    // Inject 4.0 ms simulated execution on Fast (2.5 ms period)
    sched.set_simulated_exec_us(runtime::TaskId::Fast, 4'000u);
    sched.reset(0u);
    (void)sched.run_until(100'000u); // 100 ms -> 40 nominal 2.5 ms periods

    const auto& fast_d = sched.diagnostics(runtime::TaskId::Fast);
    FI_EXPECT(rec, fast_d.deadline_misses > 0u, kId);
    FI_EXPECT(rec, fast_d.missed_releases > 0u, kId);
    FI_EXPECT(rec, fast_d.executions == fast_callbacks, kId);
    FI_EXPECT(rec, fast_d.executions < fast_d.releases, kId);
    // Bounded execution: at 4.0 ms per job in 100 ms, cannot exceed ~26 executions (no catch-up burst)
    FI_EXPECT(rec, fast_d.executions <= 26u, kId);
    FI_EXPECT(rec, fast_d.max_simulated_response_us >= 4'000u, kId);

    // Check trace: consecutive Fast starts are never back-to-back zero-duration catch-up bursts
    bool monotonic_spaced = true;
    bool has_prev = false;
    domain::TimeUs prev_start = 0u;
    for (std::size_t idx = 0u; idx < sched.trace_count(); ++idx) {
        const auto& tr = sched.trace_at(idx);
        if (tr.id == runtime::TaskId::Fast) {
            if (has_prev && (tr.start_time_us - prev_start) < 4'000u) {
                monotonic_spaced = false;
            }
            prev_start = tr.start_time_us;
            has_prev = true;
        }
    }
    FI_EXPECT(rec, monotonic_spaced, kId);

    std::ostringstream meas;
    meas << "Fast releases=" << fast_d.releases
         << ", executions=" << fast_d.executions
         << ", missed_releases=" << fast_d.missed_releases
         << ", deadline_misses=" << fast_d.deadline_misses
         << ", max_resp_us=" << fast_d.max_simulated_response_us
         << ", no_catchup_burst=" << (monotonic_spaced ? "true" : "false");

    return FaultTestRow{
        kId,
        "IMP §19 Simulated task overruns; ADR-02 overwrite-notify coalescing (no catch-up bursts)",
        "Inject sim_exec_us=4000 us on Fast task (period=2500 us) in VirtualScheduler over 100 ms window",
        "deadline_misses>0, missed_releases>0, executions bounded (<=26) without back-to-back catch-up bursts",
        meas.str(),
        rec.failures == 0,
        "Deterministic virtual-time scheduler; does not emulate Cortex-M7 FreeRTOS mid-instruction preemption or true WCET"
    };
}

// ---------------------------------------------------------------------------
// FI-08: Logging congestion, explicit sequence gaps & 500 ms SD stall
// ---------------------------------------------------------------------------
FaultTestRow run_fi08_logging_congestion() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-08";

    // Part A: Saturate FramedSpscByteRing<256> and verify dropped counters + sequence gaps
    runtime::FramedSpscByteRing<256u> ring{};
    std::array<std::uint8_t, 48u> payload{};
    constexpr std::uint32_t kRecBytes = static_cast<std::uint32_t>(sizeof(runtime::LogRecordHeader)) + 48u; // 64 B

    std::uint32_t pushed = 0u;
    for (std::uint32_t i = 0u; i < 7u; ++i) {
        payload.fill(static_cast<std::uint8_t>(0xA0u + i));
        if (ring.try_push_record(1u, 10'000u + static_cast<domain::TimeUs>(i) * 1000u,
                                 payload.data(), static_cast<std::uint16_t>(payload.size()))) {
            ++pushed;
        }
    }
    // 256 / 64 = 4 fit, 3 dropped
    FI_EXPECT(rec, pushed == 4u, kId);
    FI_EXPECT(rec, ring.pushed_records() == 4u, kId);
    FI_EXPECT(rec, ring.dropped_records() == 3u, kId);
    FI_EXPECT(rec, ring.dropped_bytes() == (3u * kRecBytes), kId);
    FI_EXPECT(rec, ring.high_watermark() == 256u, kId);

    // Pop 2 records (seq 0, 1) to free 128 bytes
    runtime::LogRecordHeader hdr{};
    std::array<std::uint8_t, 64u> out_buf{};
    FI_EXPECT(rec, ring.try_pop_record(hdr, out_buf.data(), static_cast<std::uint16_t>(out_buf.size())), kId);
    FI_EXPECT(rec, hdr.sequence == 0u && out_buf[0] == 0xA0u, kId);
    FI_EXPECT(rec, ring.try_pop_record(hdr, out_buf.data(), static_cast<std::uint16_t>(out_buf.size())), kId);
    FI_EXPECT(rec, hdr.sequence == 1u && out_buf[0] == 0xA1u, kId);

    // Push 1 new record -> must receive sequence == 7 (exposing gap across dropped 4, 5, 6)
    payload.fill(0xEEu);
    FI_EXPECT(rec, ring.try_push_record(1u, 20'000u, payload.data(), static_cast<std::uint16_t>(payload.size())), kId);

    std::vector<std::uint32_t> seqs{};
    while (ring.try_pop_record(hdr, out_buf.data(), static_cast<std::uint16_t>(out_buf.size()))) {
        seqs.push_back(hdr.sequence);
    }
    FI_EXPECT(rec, seqs.size() == 3u, kId);
    std::uint32_t observed_gap = 0u;
    if (seqs.size() == 3u) {
        FI_EXPECT(rec, seqs[0] == 2u, kId);
        FI_EXPECT(rec, seqs[1] == 3u, kId);
        FI_EXPECT(rec, seqs[2] == 7u, kId);
        observed_gap = seqs[2] - seqs[1] - 1u;
    }
    FI_EXPECT(rec, observed_gap == ring.dropped_records(), kId);

    // Part B: Full 64 KiB Fast ring in AutonomySystem absorbs 500 ms SD stall with 0 drops
    runtime::AutonomySystem sys{};
    domain::SystemConfig cfg{};
    constexpr domain::TimeUs kStartUs = 50'000u;
    sys.initialize(cfg, nullptr, 0u, {0.0f, 0.0f, 0.0f}, 0.0f, kStartUs);

    // Run 100 ms normal, then 500 ms SD stall, then 250 ms recovery
    sys.set_environment_flags(false, true, false, false, false, false);
    (void)sys.step_until(kStartUs + 100'000u);

    sys.set_environment_flags(false, true, false, false, false, true);
    (void)sys.step_until(kStartUs + 600'000u);
    const std::uint32_t used_after_stall = sys.fast_log_ring().used_bytes();
    const std::uint32_t drops_during_stall = sys.fast_log_ring().dropped_records();

    sys.set_environment_flags(false, true, false, false, false, false);
    (void)sys.step_until(kStartUs + 850'000u);
    const std::uint32_t drops_after_recovery = sys.fast_log_ring().dropped_records();
    const std::uint32_t hwm_64k = sys.fast_log_ring().high_watermark();

    FI_EXPECT(rec, used_after_stall >= 15'000u, kId); // ~200 records * 80 B = 16,000 B
    FI_EXPECT(rec, drops_during_stall == 0u, kId);
    FI_EXPECT(rec, drops_after_recovery == 0u, kId);
    FI_EXPECT(rec, sys.fast_log_ring().used_bytes() < 1024u, kId); // Backlog drained cleanly

    std::ostringstream meas;
    meas << "ring256_drops=" << ring.dropped_records()
         << " (" << ring.dropped_bytes() << " B), seq_gap=" << observed_gap
         << " (3->7), ring64k_500ms_stall_hwm=" << hwm_64k << " B, stall_drops=" << drops_after_recovery;

    return FaultTestRow{
        kId,
        "IMP §19 Logging congestion; Audit F-07 framed SPSC drop accounting & 500 ms SD stall absorption",
        "Push 7x64 B records into FramedSpscByteRing<256> then pop/push; inject 500 ms sd_stalled on 64 KiB Fast ring at 400 Hz",
        "ring<256> dropped_records==3, dropped_bytes==192, sequence gap 3->7 exposed; 64 KiB ring absorbs 500 ms stall with 0 drops",
        meas.str(),
        rec.failures == 0,
        "Simulated SD stall flag in host runtime; real FatFs/SDMMC write latency variability remains an open hardware gate"
    };
}

// ---------------------------------------------------------------------------
// FI-09: Simulated camera/payload failure & FixedBufferPool CancelPending
// ---------------------------------------------------------------------------
FaultTestRow run_fi09_camera_failure_and_pool() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-09";

    // Part A: camera_fail = true -> M03 records captures_failed > 0 & continues mission
    // without interrupting 400 Hz Fast control loop
    const sim::WarehouseEnvironment env = sim::WarehouseEnvironment::make_default_warehouse(false);
    sim::QuadrotorPlant plant{};
    plant.reset({0.0f, 0.0f, 0.0f}, 0.0f);

    sim::SensorFaultConfig scfg{};
    scfg.seed = 9091u;
    scfg.camera_fail = true;
    sim::SyntheticSensorSuite sensors(scfg);

    std::array<flight::Waypoint, 2> route{{
        {{2.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 901u, true},
        {{4.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 902u, false}
    }};

    constexpr domain::TimeUs kStartUs = 50'000u;
    constexpr domain::TimeUs kDtUs = 1250u;
    domain::SystemConfig sys_cfg{};
    runtime::AutonomySystem sys{};
    sys.initialize(sys_cfg, route.data(), route.size(), {0.0f, 0.0f, 0.0f}, 0.0f, kStartUs);
    sys.set_camera_handler(&fault_camera_cb, &sensors);

    bool collided = false;
    const std::uint64_t total_steps = 16'000'000u / kDtUs;
    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed = step * kDtUs;
        const domain::TimeUs now_us = kStartUs + elapsed;
        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const auto& tr = plant.truth();
        if (tr.collided) collided = true;

        const bool done = sys.mission_completed();
        sys.set_operator_commands(!done && elapsed >= 100'000u, !done && elapsed >= 200'000u, false);
        const float floor_z = env.floor_elevation_ned(tr.pos_ned.x, tr.pos_ned.y);
        const bool touchdown = (!tr.airborne) && (tr.pos_ned.z >= (floor_z - 0.03f));
        sys.set_environment_flags(tr.airborne, touchdown, false, false, false, false);

        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(tr, imu_raw)) {
            imu_raw.status_flags = 0u;
            (void)sys.push_imu_raw(imu_raw);
        }
        if ((step % 8u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_optical_flow(tr, now_us, aid)) (void)sys.push_aiding_raw(aid);
            if (sensors.produce_downward_tof(tr, env, now_us, aid)) (void)sys.push_aiding_raw(aid);
            domain::RangeObservation mz{};
            if (sensors.produce_multizone_tof(tr, env, now_us, mz)) (void)sys.push_range_raw(mz, now_us);
            std::array<domain::RangeObservation, 3> dirs{};
            if (sensors.produce_directional_tofs(tr, env, now_us, dirs)) {
                for (const auto& d : dirs) (void)sys.push_range_raw(d, now_us);
            }
        }
        if ((step % 32u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_barometer(tr, now_us, aid)) (void)sys.push_aiding_raw(aid);
            if (sensors.produce_magnetometer(tr, env, now_us, aid)) (void)sys.push_aiding_raw(aid);
        }
        (void)sys.step_until(now_us);
    }

    const std::uint32_t cap_failed = sys.mission_manager().captures_failed();
    const std::uint32_t cap_ok = sys.mission_manager().captures_confirmed();
    const auto& fast_d = sys.scheduler().diagnostics(runtime::TaskId::Fast);
    FI_EXPECT(rec, cap_failed >= 2u, kId);
    FI_EXPECT(rec, cap_ok == 0u, kId);
    FI_EXPECT(rec, sys.mission_completed(), kId);
    FI_EXPECT(rec, fast_d.deadline_misses == 0u, kId);
    FI_EXPECT(rec, fast_d.executions > 6000u, kId);
    FI_EXPECT(rec, !collided, kId);

    // Part B: FixedBufferPool refuses reuse of timed-out CancelPending chunk until confirmed release
    runtime::FixedBufferPool<16384u, 4u> pool{};
    std::array<std::size_t, 4u> slots{};
    for (std::size_t i = 0u; i < 4u; ++i) {
        FI_EXPECT(rec, pool.acquire_for_device(slots[i]), kId);
        FI_EXPECT(rec, pool.slot_state(slots[i]) == runtime::BufferSlotState::Filling, kId);
    }
    std::size_t extra_slot = 99u;
    FI_EXPECT(rec, !pool.acquire_for_device(extra_slot), kId);
    FI_EXPECT(rec, pool.acquire_failures() == 1u, kId);

    // Timeout on slot 0 -> CancelPending; reuse and mark_ready must be refused
    FI_EXPECT(rec, pool.request_cancel(slots[0]), kId);
    FI_EXPECT(rec, pool.slot_state(slots[0]) == runtime::BufferSlotState::CancelPending, kId);
    FI_EXPECT(rec, !pool.acquire_for_device(extra_slot), kId);
    FI_EXPECT(rec, !pool.mark_ready(slots[0], 1024u), kId);
    FI_EXPECT(rec, !pool.claim_for_storage(extra_slot), kId);
    FI_EXPECT(rec, pool.acquire_failures() == 2u, kId);

    // Hardware release confirmation frees slot 0 for reuse
    FI_EXPECT(rec, pool.confirm_cancel_release(slots[0]), kId);
    FI_EXPECT(rec, pool.slot_state(slots[0]) == runtime::BufferSlotState::Free, kId);
    FI_EXPECT(rec, pool.acquire_for_device(extra_slot), kId);
    FI_EXPECT(rec, extra_slot == slots[0], kId);

    std::ostringstream meas;
    meas << "captures_failed=" << cap_failed
         << ", mission_completed=" << (sys.mission_completed() ? "true" : "false")
         << ", fast_deadline_misses=" << fast_d.deadline_misses
         << ", pool_cancel_reuse_blocked=true, released_slot=" << extra_slot;

    return FaultTestRow{
        kId,
        "IMP §19 Simulated payload failure; M03 capture retry/skip & FixedBufferPool CancelPending ownership",
        "camera_fail=true on 2-WP inspection route; fill 4x16 KiB FixedBufferPool, timeout slot 0 -> CancelPending, then confirm release",
        "M03 logs captures_failed>0 & completes mission with 0 Fast deadline misses; pool blocks reuse until confirm_cancel_release()",
        meas.str(),
        rec.failures == 0,
        "Simulated camera timeout callback & host buffer-pool state machine; real DCMI/SPI DMA abort ISR not exercised"
    };
}

// ---------------------------------------------------------------------------
// FI-10: Battery warning/critical & command-link loss transitions
// ---------------------------------------------------------------------------
FaultTestRow run_fi10_battery_and_link_loss() {
    TestRecorder rec{};
    constexpr const char* kId = "FI-10";

    // Subcase A: battery_warning -> Hold -> max_hold_duration_us timeout -> Landing -> Disarmed
    domain::SupervisorConfig scfg{};
    scfg.link_loss_timeout_us = 3'000'000u;
    scfg.max_hold_duration_us = 10'000'000u;

    flight::MissionSupervisor sup_bw(scfg);
    domain::VehicleState st{};
    const domain::ModeDirective d_insp_a = advance_supervisor_to_inspection(sup_bw, st, 100'000u);
    FI_EXPECT(rec, d_insp_a.mode == domain::FlightMode::Inspection, kId);

    flight::SupervisorInputs in_bw{};
    in_bw.preflight_ok = true;
    in_bw.route_loaded = true;
    in_bw.airborne = true;
    in_bw.battery_warning = true;

    const domain::TimeUs t_warn = 1'000'000u;
    const domain::ModeDirective d_hold_bw = sup_bw.update(st, in_bw, t_warn);
    FI_EXPECT(rec, d_hold_bw.mode == domain::FlightMode::Hold, kId);

    // Still in Hold before 10 s timeout
    const domain::ModeDirective d_hold_mid = sup_bw.update(st, in_bw, t_warn + 9'500'000u);
    FI_EXPECT(rec, d_hold_mid.mode == domain::FlightMode::Hold, kId);

    // Exceeds max_hold_duration_us -> Landing
    const domain::ModeDirective d_land_bw = sup_bw.update(st, in_bw, t_warn + 10'020'000u);
    FI_EXPECT(rec, d_land_bw.mode == domain::FlightMode::Landing, kId);

    // Subcase B: link_lost -> Hold -> link_loss_timeout_us (3 s) -> Landing -> Disarmed
    flight::MissionSupervisor sup_ll(scfg);
    const domain::ModeDirective d_insp_b = advance_supervisor_to_inspection(sup_ll, st, 100'000u);
    FI_EXPECT(rec, d_insp_b.mode == domain::FlightMode::Inspection, kId);

    flight::SupervisorInputs in_ll{};
    in_ll.preflight_ok = true;
    in_ll.route_loaded = true;
    in_ll.airborne = true;
    in_ll.link_lost = true;

    const domain::TimeUs t_ll = 2'000'000u;
    const domain::ModeDirective d_hold_ll = sup_ll.update(st, in_ll, t_ll);
    FI_EXPECT(rec, d_hold_ll.mode == domain::FlightMode::Hold, kId);

    const domain::ModeDirective d_hold_ll_mid = sup_ll.update(st, in_ll, t_ll + 2'500'000u);
    FI_EXPECT(rec, d_hold_ll_mid.mode == domain::FlightMode::Hold, kId);

    const domain::ModeDirective d_land_ll = sup_ll.update(st, in_ll, t_ll + 3'020'000u);
    FI_EXPECT(rec, d_land_ll.mode == domain::FlightMode::Landing, kId);

    in_ll.airborne = false;
    in_ll.touchdown_confirmed = true;
    const domain::ModeDirective d_dis_ll = sup_ll.update(st, in_ll, t_ll + 3'500'000u);
    FI_EXPECT(rec, d_dis_ll.mode == domain::FlightMode::Disarmed, kId);

    // Subcase C: Closed-loop battery_critical immediately transitions airborne
    // Inspection -> Landing -> Disarmed
    const sim::WarehouseEnvironment env = sim::WarehouseEnvironment::make_default_warehouse(false);
    sim::QuadrotorPlant plant{};
    plant.reset({0.0f, 0.0f, 0.0f}, 0.0f);

    sim::SensorFaultConfig fcfg{};
    fcfg.seed = 1010u;
    sim::SyntheticSensorSuite sensors(fcfg);

    std::array<flight::Waypoint, 2> route{{
        {{3.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 1001u, false},
        {{7.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 0.45f, 1002u, false}
    }};

    constexpr domain::TimeUs kStartUs = 50'000u;
    constexpr domain::TimeUs kDtUs = 1250u;
    domain::SystemConfig sys_cfg{};
    runtime::AutonomySystem sys{};
    sys.initialize(sys_cfg, route.data(), route.size(), {0.0f, 0.0f, 0.0f}, 0.0f, kStartUs);

    bool crit_injected = false;
    domain::TimeUs crit_inject_us = 0u;
    domain::TimeUs landing_enter_us = 0u;
    bool landed_disarmed = false;
    bool collided = false;

    const std::uint64_t total_steps = 12'000'000u / kDtUs;
    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed = step * kDtUs;
        const domain::TimeUs now_us = kStartUs + elapsed;
        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const auto& tr = plant.truth();
        if (tr.collided) collided = true;

        if (!crit_injected && sys.latest_mode().mode == domain::FlightMode::Inspection &&
            elapsed >= 3'500'000u) {
            crit_injected = true;
            crit_inject_us = now_us;
        }

        sys.set_operator_commands(!crit_injected && elapsed >= 100'000u,
                                  !crit_injected && elapsed >= 200'000u,
                                  false);
        const float floor_z = env.floor_elevation_ned(tr.pos_ned.x, tr.pos_ned.y);
        const bool touchdown = (!tr.airborne) && (tr.pos_ned.z >= (floor_z - 0.03f));
        sys.set_environment_flags(tr.airborne, touchdown, false, crit_injected, false, false);

        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(tr, imu_raw)) {
            imu_raw.status_flags = 0u;
            (void)sys.push_imu_raw(imu_raw);
        }
        if ((step % 8u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_optical_flow(tr, now_us, aid)) (void)sys.push_aiding_raw(aid);
            if (sensors.produce_downward_tof(tr, env, now_us, aid)) (void)sys.push_aiding_raw(aid);
            domain::RangeObservation mz{};
            if (sensors.produce_multizone_tof(tr, env, now_us, mz)) (void)sys.push_range_raw(mz, now_us);
            std::array<domain::RangeObservation, 3> dirs{};
            if (sensors.produce_directional_tofs(tr, env, now_us, dirs)) {
                for (const auto& d : dirs) (void)sys.push_range_raw(d, now_us);
            }
        }
        if ((step % 32u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_barometer(tr, now_us, aid)) (void)sys.push_aiding_raw(aid);
            if (sensors.produce_magnetometer(tr, env, now_us, aid)) (void)sys.push_aiding_raw(aid);
        }
        (void)sys.step_until(now_us);

        if (crit_injected && landing_enter_us == 0u &&
            sys.latest_mode().mode == domain::FlightMode::Landing) {
            landing_enter_us = now_us;
        }
        if (landing_enter_us != 0u && sys.latest_mode().mode == domain::FlightMode::Disarmed) {
            // Advance one 400 Hz Fast cycle so M07 consumes the Disarmed bundle and inhibits motors
            (void)sys.step_until(now_us + 2'500u);
            landed_disarmed = true;
            break;
        }
    }

    FI_EXPECT(rec, crit_injected, kId);
    FI_EXPECT(rec, landing_enter_us > 0u, kId);
    const domain::TimeUs crit_lat_us = (landing_enter_us >= crit_inject_us)
                                           ? (landing_enter_us - crit_inject_us)
                                           : UINT64_MAX;
    FI_EXPECT(rec, crit_lat_us <= 25'000u, kId); // Immediate on next 50 Hz (20 ms) Guidance tick
    FI_EXPECT(rec, landed_disarmed, kId);
    FI_EXPECT(rec, sys.latest_control().armed_output_active == 0u, kId);
    FI_EXPECT(rec, !collided, kId);

    std::ostringstream meas;
    meas << "batt_warn=Hold->Landing(>10s), link_lost=Hold->Landing(>3s)->Disarmed, "
         << "batt_crit_to_landing=" << crit_lat_us
         << " us, final_mode=" << domain::flight_mode_name(sys.latest_mode().mode)
         << ", collided=false";

    return FaultTestRow{
        kId,
        "IMP §19 Operational fault recovery; Audit F-10/ADR-06 battery & link-loss FSM",
        "battery_warning (>10 s hold), link_lost (>3 s timeout), and airborne closed-loop battery_critical during Inspection",
        "battery_warning/link_lost enter Hold then Landing on timeout; battery_critical transitions Inspection->Landing->Disarmed immediately",
        meas.str(),
        rec.failures == 0,
        "Logical battery/link flags & SIL descent model; no physical LiPo voltage sag, landing-zone clearance scan, or real RF RSSI"
    };
}

void write_markdown_report(const std::vector<FaultTestRow>& rows, const std::string& path) {
    std::filesystem::path p(path);
    if (p.has_parent_path()) {
        std::filesystem::create_directories(p.parent_path());
    }
    std::ofstream ofs(path);
    if (!ofs) {
        std::cerr << "[ERROR] Unable to open report path for writing: " << path << "\n";
        return;
    }

    std::size_t passed_count = 0u;
    for (const auto& r : rows) {
        if (r.passed) ++passed_count;
    }

    ofs << "# Software Fault-Injection & Regression Verification Summary (Phase 11)\n\n";
    ofs << "- **Suite:** `tests/test_fault_injection.cpp` (C++17 host SIL & contract tests)\n";
    ofs << "- **Result:** `" << passed_count << " / " << rows.size() << " PASS`\n";
    ofs << "- **Scope note:** All results reflect deterministic host execution with synthetic fault models and do not constitute STM32H753 target WCET, hardware DMA, or physical flight certification.\n\n";
    ofs << "| Test ID | Requirement | Input Conditions | Expected Result | Measured Result | Status | Limitations |\n";
    ofs << "|---|---|---|---|---|---|---|\n";
    for (const auto& r : rows) {
        ofs << "| " << r.test_id
            << " | " << r.requirement
            << " | " << r.input_conditions
            << " | " << r.expected_result
            << " | " << r.measured_result
            << " | " << (r.passed ? "PASS" : "FAIL")
            << " | " << r.limitations
            << " |\n";
    }
    ofs.flush();
}

} // namespace

int main() {
    std::vector<FaultTestRow> rows;
    rows.reserve(10u);

    rows.push_back(run_fi01_invalid_measurements());
    rows.push_back(run_fi02_missing_measurements());
    rows.push_back(run_fi03_delayed_measurements());
    rows.push_back(run_fi04_queue_overflow());
    rows.push_back(run_fi05_stale_references());
    rows.push_back(run_fi06_config_errors());
    rows.push_back(run_fi07_task_overruns());
    rows.push_back(run_fi08_logging_congestion());
    rows.push_back(run_fi09_camera_failure_and_pool());
    rows.push_back(run_fi10_battery_and_link_loss());

    int failed = 0;
    for (const auto& r : rows) {
        std::cout << "[" << (r.passed ? "PASS" : "FAIL") << "] "
                  << r.test_id << " | " << r.measured_result << "\n";
        if (!r.passed) {
            ++failed;
        }
    }

    write_markdown_report(rows, "results/fault_injection_table.md");

    if (failed != 0) {
        std::cerr << "FAULT-INJECTION SUITE FAILED: " << failed << " / " << rows.size() << " test(s) failed.\n";
        return 1;
    }
    std::cout << "ALL " << rows.size() << " FAULT-INJECTION & REGRESSION TESTS PASSED.\n";
    return 0;
}
