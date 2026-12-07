#include "autonomy/avoidance.hpp"
#include "autonomy/estimation.hpp"
#include "autonomy/perception.hpp"
#include "autonomy/tracking.hpp"
#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "flight/mission.hpp"
#include "flight/sensor_processing.hpp"
#include "flight/stabilization.hpp"
#include "flight/supervisor.hpp"
#include "runtime/channels.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace uav::autonomy;
using namespace uav::domain;
using namespace uav::flight;
using namespace uav::runtime;

#define CHECK(x) do { \
    if (!(x)) { \
        std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " << #x << '\n'; \
        std::exit(1); \
    } \
} while (false)

namespace {

bool approx(float a, float b, float tol = 1e-4f) noexcept {
    return std::fabs(a - b) <= tol;
}

VehicleState make_valid_state(TimeUs now_us,
                              Vec3f pos_ned = {0.0f, 0.0f, -2.0f},
                              Vec3f vel_ned = {0.0f, 0.0f, 0.0f},
                              float yaw_rad = 0.0f,
                              std::uint32_t caps = cap::kFullMission,
                              std::uint32_t reset_epoch = 1u) noexcept {
    VehicleState s{};
    s.header.sample_time_us = now_us;
    s.header.publish_time_us = now_us;
    s.header.sequence = 1u;
    s.header.validity_flags = kValid;
    s.header.frame_id = FrameId::LocalNed;
    s.header.source_id = SourceId::M02Estimator;
    s.pos_ned_m = pos_ned;
    s.vel_ned_mps = vel_ned;
    s.att_body_to_ned = euler_to_quat(0.0f, 0.0f, yaw_rad);
    s.body_rate_rps = {0.0f, 0.0f, 0.0f};
    s.h_agl_m = -pos_ned.z;
    s.h_terrain_m = 0.0f;
    s.capabilities = caps;
    s.state_reset_epoch = reset_epoch;
    return s;
}

ModeDirective make_mode(FlightMode mode,
                        TimeUs now_us,
                        std::uint32_t mode_epoch = 1u,
                        std::uint32_t caps = cap::kFullMission,
                        bool armed = true,
                        bool mission = false) noexcept {
    ModeDirective d{};
    d.header.sample_time_us = now_us;
    d.header.publish_time_us = now_us;
    d.header.sequence = 1u;
    d.header.validity_flags = kValid;
    d.header.frame_id = FrameId::Unknown;
    d.header.source_id = SourceId::M08Supervisor;
    d.valid_until_us = now_us + kAuthorityAgeUs;
    d.mode_epoch = mode_epoch;
    d.capabilities = caps;
    d.mode = mode;
    d.armed_permitted = armed ? 1u : 0u;
    d.mission_permitted = mission ? 1u : 0u;
    return d;
}

ClearanceModel make_uniform_clearance(TimeUs sample_us,
                                      TimeUs now_us,
                                      SectorState st,
                                      float dist_m) noexcept {
    ClearanceModel cm{};
    cm.header.sample_time_us = sample_us;
    cm.header.publish_time_us = now_us;
    cm.header.sequence = 1u;
    cm.header.validity_flags = (st != SectorState::Unknown) ? kValid : 0u;
    cm.header.frame_id = FrameId::BodyFrd;
    cm.header.source_id = SourceId::M04Perception;
    cm.oldest_valid_sample_us = (st != SectorState::Unknown) ? sample_us : 0u;
    cm.valid_sector_mask = 0u;
    for (std::size_t i = 0u; i < ClearanceModel::kHorizSectors; ++i) {
        cm.sectors[i].sample_time_us = (st != SectorState::Unknown) ? sample_us : 0u;
        cm.sectors[i].distance_m = (st != SectorState::Unknown) ? dist_m : 0.0f;
        cm.sectors[i].state = st;
        cm.sectors[i].quality = (st != SectorState::Unknown) ? 200u : 0u;
        if (st != SectorState::Unknown) {
            cm.valid_sector_mask |= (std::uint32_t{1u} << i);
        }
    }
    return cm;
}

// ===========================================================================
// M01: Sensor Acquisition & Conditioning
// ===========================================================================
void test_m01_sensor_processing() {
    ImuConditioner imu{};

    // 1. Raw-to-SI scaling: -2048 raw accel -> -9.80665 m/s^2 (-1 g)
    ImuRawSample s1{};
    s1.sample_time_us = 10'000u;
    s1.accel_raw[0] = 0;
    s1.accel_raw[1] = 2048;
    s1.accel_raw[2] = -2048;
    s1.gyro_raw[0] = 16384;  // +1000 deg/s
    s1.gyro_raw[1] = -8192;  // -500 deg/s
    s1.gyro_raw[2] = 0;
    s1.status_flags = 0u;
    s1.sequence = 1u;
    s1.dt_us = 1250u;

    const ImuIncrement inc1 = imu.condition(s1);
    CHECK(inc1.valid);
    CHECK(inc1.sample_time_us == 10'000u);
    CHECK(approx(inc1.dt_s, 0.00125f, 1e-6f));
    CHECK(approx(inc1.accel_mps2.x, 0.0f, 1e-5f));
    CHECK(approx(inc1.accel_mps2.y, kGravity, 1e-4f));
    CHECK(approx(inc1.accel_mps2.z, -kGravity, 1e-4f));

    const float expected_gx = 1000.0f * (kPi / 180.0f);
    const float expected_gy = -500.0f * (kPi / 180.0f);
    CHECK(approx(inc1.gyro_rps.x, expected_gx, 1e-3f));
    CHECK(approx(inc1.gyro_rps.y, expected_gy, 1e-3f));
    CHECK(imu.gap_count() == 0u);
    CHECK(imu.invalid_count() == 0u);

    // 2. Filtered gyro first-order LPF (alpha = 0.35)
    CHECK(approx(imu.filtered_body_rate().x, 0.35f * expected_gx, 1e-3f));
    CHECK(approx(imu.filtered_body_rate().y, 0.35f * expected_gy, 1e-3f));
    CHECK(imu.last_rate_time_us() == 10'000u);

    ImuRawSample s2 = s1;
    s2.sample_time_us = 11'250u;
    s2.sequence = 2u;
    const ImuIncrement inc2 = imu.condition(s2);
    CHECK(inc2.valid);
    CHECK(imu.gap_count() == 0u);
    const float after_two = 0.35f * expected_gx + 0.35f * (expected_gx - 0.35f * expected_gx);
    CHECK(approx(imu.filtered_body_rate().x, after_two, 1e-3f));

    // 3. Sequence gap detection
    ImuRawSample s_gap = s2;
    s_gap.sample_time_us = 15'000u;
    s_gap.sequence = 5u; // skipped 3 and 4
    CHECK(imu.condition(s_gap).valid);
    CHECK(imu.gap_count() == 1u);

    // Duplicate sequence also registers as non-consecutive gap
    ImuRawSample s_dup = s_gap;
    s_dup.sample_time_us = 16'250u;
    s_dup.sequence = 5u;
    CHECK(imu.condition(s_dup).valid);
    CHECK(imu.gap_count() == 2u);

    // 4. Invalid status / dt / zero-timestamp rejection without corrupting LPF
    const Vec3f rate_before = imu.filtered_body_rate();
    const TimeUs ts_before = imu.last_rate_time_us();

    ImuRawSample bad_status = s_dup;
    bad_status.sample_time_us = 17'500u;
    bad_status.sequence = 6u;
    bad_status.status_flags = 0x0004u;
    bad_status.gyro_raw[0] = -32767;
    CHECK(!imu.condition(bad_status).valid);
    CHECK(imu.invalid_count() == 1u);

    ImuRawSample bad_dt_zero = s_dup;
    bad_dt_zero.sample_time_us = 18'750u;
    bad_dt_zero.sequence = 7u;
    bad_dt_zero.dt_us = 0u;
    CHECK(!imu.condition(bad_dt_zero).valid);
    CHECK(imu.invalid_count() == 2u);

    ImuRawSample bad_dt_huge = s_dup;
    bad_dt_huge.sample_time_us = 20'000u;
    bad_dt_huge.sequence = 8u;
    bad_dt_huge.dt_us = 10'001u;
    CHECK(!imu.condition(bad_dt_huge).valid);
    CHECK(imu.invalid_count() == 3u);

    ImuRawSample bad_ts_zero = s_dup;
    bad_ts_zero.sample_time_us = 0u;
    bad_ts_zero.sequence = 9u;
    CHECK(!imu.condition(bad_ts_zero).valid);
    CHECK(imu.invalid_count() == 4u);

    CHECK(approx(imu.filtered_body_rate().x, rate_before.x, 1e-6f));
    CHECK(imu.last_rate_time_us() == ts_before);

    // 5. AidingConditioner: valid vs NaN / future / zero-timestamp / zone_count > 16
    AidingConditioner aiding{};
    const TimeUs now_us = 100'000u;

    AidingSample good_aid{};
    good_aid.sample_time_us = 90'000u;
    good_aid.publish_time_us = 95'000u;
    good_aid.v[0] = 0.5f;
    good_aid.v[1] = -0.2f;
    good_aid.v[2] = 0.0f;
    good_aid.quality = 200u;
    good_aid.kind = AidingKind::OpticalFlow;
    good_aid.valid = 1u;
    CHECK(aiding.validate_aiding(good_aid, now_us));
    CHECK(aiding.rejected_aiding() == 0u);

    auto bad_nan = good_aid;
    bad_nan.v[1] = std::numeric_limits<float>::quiet_NaN();
    CHECK(!aiding.validate_aiding(bad_nan, now_us));

    auto bad_future = good_aid;
    bad_future.publish_time_us = now_us + 1u;
    CHECK(!aiding.validate_aiding(bad_future, now_us));

    auto bad_order = good_aid;
    bad_order.sample_time_us = 96'000u;
    bad_order.publish_time_us = 95'000u;
    CHECK(!aiding.validate_aiding(bad_order, now_us));

    auto bad_zero_ts = good_aid;
    bad_zero_ts.sample_time_us = 0u;
    CHECK(!aiding.validate_aiding(bad_zero_ts, now_us));

    auto bad_flag = good_aid;
    bad_flag.valid = 0u;
    CHECK(!aiding.validate_aiding(bad_flag, now_us));
    CHECK(aiding.rejected_aiding() == 5u);

    RangeObservation good_rng{};
    good_rng.header.sample_time_us = 90'000u;
    good_rng.header.publish_time_us = 95'000u;
    good_rng.header.validity_flags = kValid;
    good_rng.mount_yaw_rad = 0.0f;
    good_rng.mount_pitch_rad = 0.0f;
    good_rng.max_range_m = 4.0f;
    good_rng.zone_count = 16u;
    CHECK(aiding.validate_range(good_rng, now_us));
    CHECK(aiding.rejected_ranges() == 0u);

    auto bad_zones_hi = good_rng;
    bad_zones_hi.zone_count = 17u;
    CHECK(!aiding.validate_range(bad_zones_hi, now_us));

    auto bad_zones_zero = good_rng;
    bad_zones_zero.zone_count = 0u;
    CHECK(!aiding.validate_range(bad_zones_zero, now_us));

    auto bad_rng_future = good_rng;
    bad_rng_future.header.publish_time_us = now_us + 500u;
    CHECK(!aiding.validate_range(bad_rng_future, now_us));

    auto bad_rng_nan = good_rng;
    bad_rng_nan.mount_yaw_rad = std::numeric_limits<float>::quiet_NaN();
    CHECK(!aiding.validate_range(bad_rng_nan, now_us));
    CHECK(aiding.rejected_ranges() == 4u);
}

// ===========================================================================
// M02: Delayed-Horizon ESKF State Estimation
// ===========================================================================
void test_m02_state_estimation() {
    static_assert(sizeof(DelayedHorizonEstimator) <= 32768u);
    CHECK(sizeof(DelayedHorizonEstimator) <= 32768u);

    EstimatorConfig cfg{};
    DelayedHorizonEstimator est(cfg);

    TimeUs t_us = 100'000u;
    est.initialize({0.0f, 0.0f, -2.0f}, 0.0f, t_us);
    CHECK(est.reset_epoch() == 1u);
    CHECK((est.state().header.validity_flags & kValid) != 0u);

    // 1. Hover propagation over 80 ms (64 IMU increments @ 800 Hz)
    for (int i = 0; i < 64; ++i) {
        t_us += 1250u;
        ImuIncrement inc{};
        inc.sample_time_us = t_us;
        inc.accel_mps2 = {0.0f, 0.0f, -kGravity};
        inc.gyro_rps = {0.0f, 0.0f, 0.0f};
        inc.dt_s = 0.00125f;
        inc.valid = true;
        est.push_imu(inc);
    }
    est.finalize_step(t_us, {0.0f, 0.0f, 0.0f});
    CHECK(approx(est.state().pos_ned_m.x, 0.0f, 1e-3f));
    CHECK(approx(est.state().pos_ned_m.y, 0.0f, 1e-3f));
    CHECK(approx(est.state().pos_ned_m.z, -2.0f, 1e-3f));
    CHECK(approx(est.state().vel_ned_mps.z, 0.0f, 1e-3f));
    CHECK(approx(est.state().h_agl_m, 2.0f, 1e-3f));
    CHECK((est.state().capabilities & cap::kHeading) != 0u);
    CHECK((est.state().capabilities & cap::kHorizVel) != 0u);
    CHECK((est.state().capabilities & cap::kHeight) != 0u);

    // 2. Delayed optical-flow velocity correction (40 ms behind t_now)
    // At h_agl = 2.0 m, angular flow (0.5, -0.25) rad/s -> measured vel (1.0, -0.5) m/s.
    AidingSample flow{};
    flow.sample_time_us = t_us - 40'000u;
    flow.publish_time_us = t_us;
    flow.v[0] = 0.5f;
    flow.v[1] = -0.25f;
    flow.v[2] = 0.0f;
    flow.quality = 200u;
    flow.kind = AidingKind::OpticalFlow;
    flow.valid = 1u;
    CHECK(est.fuse_aiding(flow, t_us));
    est.finalize_step(t_us, {0.0f, 0.0f, 0.0f});
    // Gain = 0.45 -> vel_x ~ 0.45 m/s, vel_y ~ -0.225 m/s
    CHECK(approx(est.state().vel_ned_mps.x, 0.45f, 1e-2f));
    CHECK(approx(est.state().vel_ned_mps.y, -0.225f, 1e-2f));

    // Late aiding (> max_aiding_lag_us = 65 ms) and low-quality flow are rejected
    AidingSample late_flow = flow;
    late_flow.sample_time_us = t_us - 70'000u;
    CHECK(!est.fuse_aiding(late_flow, t_us));
    CHECK(est.rejected_aiding() >= 1u);

    // 3. Downward-ToF warehouse pallet step absorption:
    // Sudden 0.8 m pallet beneath vehicle (range drops from 2.0 m to 1.2 m while vz ~ 0)
    const float facility_z_before = est.state().pos_ned_m.z;
    AidingSample tof_pallet{};
    tof_pallet.sample_time_us = t_us - 20'000u;
    tof_pallet.publish_time_us = t_us;
    tof_pallet.v[0] = 1.2f;
    tof_pallet.quality = 220u;
    tof_pallet.kind = AidingKind::DownwardToF;
    tof_pallet.valid = 1u;
    CHECK(est.fuse_aiding(tof_pallet, t_us));
    est.finalize_step(t_us, {0.0f, 0.0f, 0.0f});
    CHECK(est.terrain_step_events() >= 1u);
    CHECK(approx(est.state().pos_ned_m.z, facility_z_before, 1e-3f)); // Facility altitude preserved!
    CHECK(approx(est.state().h_terrain_m, 0.8f, 1e-2f));
    CHECK(approx(est.state().h_agl_m, 1.2f, 1e-2f));

    // 4. Magnetometer anomaly rejection (field-norm error & yaw innovation)
    AidingSample mag_bad_norm{};
    mag_bad_norm.sample_time_us = t_us - 10'000u;
    mag_bad_norm.publish_time_us = t_us;
    mag_bad_norm.v[0] = 0.05f;
    mag_bad_norm.v[1] = 0.40f; // > 0.15 tolerance
    mag_bad_norm.kind = AidingKind::Magnetometer;
    mag_bad_norm.valid = 1u;
    CHECK(!est.fuse_aiding(mag_bad_norm, t_us));
    CHECK(est.mag_rejections() == 1u);

    AidingSample mag_bad_innov = mag_bad_norm;
    mag_bad_innov.v[0] = 0.90f; // > 0.35 rad innovation
    mag_bad_innov.v[1] = 0.02f;
    CHECK(!est.fuse_aiding(mag_bad_innov, t_us));
    CHECK(est.mag_rejections() == 2u);

    // Valid mag sample accepted
    AidingSample mag_good = mag_bad_norm;
    mag_good.v[0] = 0.10f;
    mag_good.v[1] = 0.02f;
    CHECK(est.fuse_aiding(mag_good, t_us));
    est.finalize_step(t_us, {0.0f, 0.0f, 0.0f});
    CHECK((est.state().capabilities & cap::kHeading) != 0u);

    // 5. Unaided-yaw timeout clears cap::kHeading (> 120,000 ms without mag)
    const TimeUs timeout_us = t_us + 125'000'000u;
    est.finalize_step(timeout_us, {0.0f, 0.0f, 0.0f});
    CHECK(est.state().mag_unaided_ms > cfg.max_mag_unaided_ms);
    CHECK((est.state().capabilities & cap::kHeading) == 0u);

    // 6. Explicit coordinate reset increments state_reset_epoch and updates position
    const std::uint32_t epoch_before = est.reset_epoch();
    est.trigger_coordinate_reset({4.5f, -1.5f, -2.2f}, timeout_us + 2500u);
    CHECK(est.reset_epoch() == epoch_before + 1u);
    CHECK(est.state().state_reset_epoch == epoch_before + 1u);
    CHECK(approx(est.state().pos_ned_m.x, 4.5f, 1e-4f));
    CHECK(approx(est.state().pos_ned_m.y, -1.5f, 1e-4f));
    CHECK(approx(est.state().pos_ned_m.z, -2.2f, 1e-4f));

    // Non-finite reset coordinate must be ignored
    est.trigger_coordinate_reset({std::numeric_limits<float>::quiet_NaN(), 0.0f, -2.0f},
                                 timeout_us + 5000u);
    CHECK(est.reset_epoch() == epoch_before + 1u);
}

// ===========================================================================
// M03: Mission & Route Management
// ===========================================================================
void test_m03_mission_manager() {
    MissionManager mgr{};
    const MissionBoundsConfig bounds{};

    // 1. Route bounds validation: reject empty, nullptr, oversize, NaN, out-of-altitude, out-of-extent
    CHECK(!mgr.load_route(nullptr, 1u, bounds));
    Waypoint dummy{};
    dummy.pos_ned_m = {1.0f, 0.0f, -2.0f};
    CHECK(!mgr.load_route(&dummy, 0u, bounds));
    Waypoint too_many[17]{};
    for (auto& w : too_many) w.pos_ned_m = {1.0f, 0.0f, -2.0f};
    CHECK(!mgr.load_route(too_many, 17u, bounds));

    Waypoint bad_nan = dummy;
    bad_nan.pos_ned_m.x = std::numeric_limits<float>::quiet_NaN();
    CHECK(!mgr.load_route(&bad_nan, 1u, bounds));

    Waypoint bad_low = dummy;
    bad_low.pos_ned_m.z = -0.2f; // 0.2 m AGL < min 0.5 m
    CHECK(!mgr.load_route(&bad_low, 1u, bounds));

    Waypoint bad_high = dummy;
    bad_high.pos_ned_m.z = -7.5f; // 7.5 m AGL > max 6.0 m
    CHECK(!mgr.load_route(&bad_high, 1u, bounds));

    Waypoint bad_extent = dummy;
    bad_extent.pos_ned_m.x = 130.0f; // > max_route_extent_m 120 m
    CHECK(!mgr.load_route(&bad_extent, 1u, bounds));
    CHECK(!mgr.route_valid());

    // 2. Load valid 3-waypoint route: transit -> capture(confirm) -> capture(retry & skip)
    Waypoint route[3]{};
    route[0] = {{2.0f, 0.0f, -2.0f}, 0.0f, 1.2f, 0.45f, 10u, false};
    route[1] = {{5.0f, 0.0f, -2.0f}, 0.0f, 1.2f, 0.45f, 20u, true};
    route[2] = {{8.0f, 0.0f, -2.0f}, 0.0f, 1.2f, 0.45f, 30u, true};
    CHECK(mgr.load_route(route, 3u, bounds));
    CHECK(mgr.route_valid());
    CHECK(mgr.waypoint_count() == 3u);
    CHECK(mgr.active_index() == 0u);

    TimeUs now_us = 1'000'000u;
    const ModeDirective insp = make_mode(FlightMode::Inspection, now_us, 3u, cap::kFullMission, true, true);

    // Far from WP0 -> targets WP0, no capture requested
    VehicleState st = make_valid_state(now_us, {0.0f, 0.0f, -2.0f});
    NominalReference ref = mgr.update(st, insp, now_us);
    CHECK((ref.ref.header.validity_flags & kValid) != 0u);
    CHECK(ref.segment_id == 0u);
    CHECK(ref.capture_requested == 0u);
    CHECK(ref.vel_ned_mps.x > 0.5f);

    // Arrive within acceptance_radius_m of WP0 -> advances immediately to WP1
    now_us += 100'000u;
    st = make_valid_state(now_us, {1.8f, 0.0f, -2.0f});
    ref = mgr.update(st, insp, now_us);
    CHECK(mgr.active_index() == 1u);
    CHECK(ref.segment_id == 1u);
    CHECK(ref.target_id == 20u);

    // 3. Capture request gating at WP1: must NOT advance until CaptureOutcome::Persisted
    now_us += 100'000u;
    st = make_valid_state(now_us, {5.0f, 0.0f, -2.0f});
    ref = mgr.update(st, insp, now_us);
    CHECK(mgr.active_index() == 1u);
    CHECK(ref.capture_requested == 1u);
    CHECK(ref.target_id == 20u);

    // Non-persisted outcome does NOT advance WP1; increments failure count & allows retry
    CameraCaptureResult fail1{};
    fail1.completed_time_us = now_us + 20'000u;
    fail1.capture_id = 1u;
    fail1.target_id = 20u;
    fail1.outcome = CaptureOutcome::BusyDeferred;
    mgr.notify_capture_result(fail1);
    CHECK(mgr.captures_failed() == 1u);
    CHECK(mgr.captures_confirmed() == 0u);

    now_us += 100'000u;
    ref = mgr.update(st, insp, now_us);
    CHECK(mgr.active_index() == 1u);
    CHECK(ref.capture_requested == 1u); // Retry permitted

    // Wrong target_id Persisted must be ignored
    CameraCaptureResult wrong_tgt = fail1;
    wrong_tgt.target_id = 999u;
    wrong_tgt.outcome = CaptureOutcome::Persisted;
    mgr.notify_capture_result(wrong_tgt);
    CHECK(mgr.captures_confirmed() == 0u);
    CHECK(mgr.active_index() == 1u);

    // Correct target_id Persisted -> confirms capture and next update advances to WP2
    CameraCaptureResult ok_cap = fail1;
    ok_cap.target_id = 20u;
    ok_cap.outcome = CaptureOutcome::Persisted;
    mgr.notify_capture_result(ok_cap);
    CHECK(mgr.captures_confirmed() == 1u);

    now_us += 100'000u;
    ref = mgr.update(st, insp, now_us);
    CHECK(mgr.active_index() == 2u);
    CHECK(ref.segment_id == 2u);

    // 4. Capture failure retry & exhaustion counting at WP2 (policy: 2 attempts, skip when exhausted)
    mgr.set_capture_retry_policy(2u, true);
    now_us += 100'000u;
    st = make_valid_state(now_us, {8.0f, 0.0f, -2.0f});
    ref = mgr.update(st, insp, now_us);
    CHECK(ref.capture_requested == 1u);
    CHECK(!mgr.capture_exhausted());

    CameraCaptureResult wp2_fail{};
    wp2_fail.target_id = 30u;
    wp2_fail.outcome = CaptureOutcome::CameraTimeout;
    mgr.notify_capture_result(wp2_fail);
    CHECK(mgr.captures_failed() == 2u);
    CHECK(!mgr.capture_exhausted());

    now_us += 100'000u;
    ref = mgr.update(st, insp, now_us);
    CHECK(mgr.active_index() == 2u);
    CHECK(ref.capture_requested == 1u); // 2nd attempt requested

    wp2_fail.outcome = CaptureOutcome::StorageError;
    mgr.notify_capture_result(wp2_fail);
    CHECK(mgr.captures_failed() == 3u);
    CHECK(mgr.capture_exhausted());

    // Exhausted with skip_when_exhausted=true -> advances past final waypoint and completes
    now_us += 100'000u;
    ref = mgr.update(st, insp, now_us);
    CHECK(mgr.completed());
    CHECK((ref.ref.header.validity_flags & kValid) == 0u);
}

// ===========================================================================
// M04: Environmental Perception / Bounded Directional Clearance
// ===========================================================================
void test_m04_clearance_perception() {
    ClearancePerception perc(100'000u);
    AttitudeHistoryRing<16> att_hist{};

    const TimeUs t0 = 500'000u;
    att_hist.push({t0, euler_to_quat(0.0f, 0.0f, 0.0f), 0.0f});

    // 1. 4x4 forward multizone + directional ToF projection into 18 sectors
    RangeObservation obs[4]{};

    // Forward 4x4 multizone (sensor_index = 0): mix of Occupied and ObservedFree
    obs[0].header.sample_time_us = t0;
    obs[0].header.publish_time_us = t0;
    obs[0].header.validity_flags = kValid;
    obs[0].sensor_index = 0u;
    obs[0].zone_count = 16u;
    obs[0].mount_yaw_rad = 0.0f;
    obs[0].mount_pitch_rad = 0.0f;
    obs[0].max_range_m = 4.0f;
    for (std::size_t z = 0u; z < 16u; ++z) {
        obs[0].range_mm[z] = 3500u;
        obs[0].zone_status[z] = 2u; // ObservedFree
    }
    // Place one closer occupied zone in row=1, col=2 (az = +0.11 rad -> sector 0)
    obs[0].range_mm[6] = 1600u;
    obs[0].zone_status[6] = 1u; // Occupied

    // Right directional ToF (sensor_index = 1, mount_yaw = +pi/2 -> sector 4)
    obs[1].header.sample_time_us = t0;
    obs[1].header.publish_time_us = t0;
    obs[1].header.validity_flags = kValid;
    obs[1].sensor_index = 1u;
    obs[1].zone_count = 1u;
    obs[1].mount_yaw_rad = kPi * 0.5f;
    obs[1].mount_pitch_rad = 0.0f;
    obs[1].range_mm[0] = 2200u;
    obs[1].zone_status[0] = 1u; // Occupied

    // Upward directional ToF (mount_pitch = -pi/2 -> dir_body.z = -1 -> sector 16 Up)
    obs[2].header.sample_time_us = t0;
    obs[2].header.publish_time_us = t0;
    obs[2].header.validity_flags = kValid;
    obs[2].sensor_index = 2u;
    obs[2].zone_count = 1u;
    obs[2].mount_yaw_rad = 0.0f;
    obs[2].mount_pitch_rad = -kPi * 0.5f;
    obs[2].range_mm[0] = 2800u;
    obs[2].zone_status[0] = 2u; // ObservedFree

    // Downward directional ToF (mount_pitch = +pi/2 -> dir_body.z = +1 -> sector 17 Down)
    obs[3].header.sample_time_us = t0;
    obs[3].header.publish_time_us = t0;
    obs[3].header.validity_flags = kValid;
    obs[3].sensor_index = 3u;
    obs[3].zone_count = 1u;
    obs[3].mount_yaw_rad = 0.0f;
    obs[3].mount_pitch_rad = kPi * 0.5f;
    obs[3].range_mm[0] = 1900u;
    obs[3].zone_status[0] = 1u; // Occupied

    perc.update(obs, 4u, att_hist, t0);
    const auto& v1 = perc.view();
    CHECK((v1.header.validity_flags & kValid) != 0u);
    CHECK(v1.sectors[0].state == SectorState::Occupied);
    CHECK(v1.sectors[0].distance_m < 1.65f); // Conservative min-distance + Occupied dominated ObservedFree
    CHECK(v1.sectors[4].state == SectorState::Occupied);
    CHECK(approx(v1.sectors[4].distance_m, 2.2f, 0.02f));
    CHECK(v1.sectors[ClearancePerception::kSectorUp].state == SectorState::ObservedFree);
    CHECK(approx(v1.sectors[ClearancePerception::kSectorUp].distance_m, 2.8f, 0.02f));
    CHECK(v1.sectors[ClearancePerception::kSectorDown].state == SectorState::Occupied);
    CHECK(approx(v1.sectors[ClearancePerception::kSectorDown].distance_m, 1.9f, 0.02f));
    // Rear sector 8 was unobserved -> must remain Unknown
    CHECK(v1.sectors[8].state == SectorState::Unknown);
    CHECK((v1.valid_sector_mask & (std::uint32_t{1u} << 8u)) == 0u);

    // 2. Conservative min-distance merge at same timestamp (both orderings)
    perc.reset();
    RangeObservation merge_obs[2]{};
    merge_obs[0].header.sample_time_us = t0;
    merge_obs[0].header.publish_time_us = t0;
    merge_obs[0].header.validity_flags = kValid;
    merge_obs[0].sensor_index = 1u;
    merge_obs[0].zone_count = 1u;
    merge_obs[0].mount_yaw_rad = 0.1f; // sector 0
    merge_obs[0].range_mm[0] = 3200u;
    merge_obs[0].zone_status[0] = 2u; // ObservedFree

    merge_obs[1] = merge_obs[0];
    merge_obs[1].range_mm[0] = 1400u;
    merge_obs[1].zone_status[0] = 1u; // Occupied (closer)

    perc.update(merge_obs, 2u, att_hist, t0);
    CHECK(perc.view().sectors[0].state == SectorState::Occupied);
    CHECK(approx(perc.view().sectors[0].distance_m, 1.4f, 1e-3f));

    // Reverse order: Occupied first, farther ObservedFree second -> Occupied & 1.4 m still wins
    perc.reset();
    RangeObservation rev_obs[2] = {merge_obs[1], merge_obs[0]};
    perc.update(rev_obs, 2u, att_hist, t0);
    CHECK(perc.view().sectors[0].state == SectorState::Occupied);
    CHECK(approx(perc.view().sectors[0].distance_m, 1.4f, 1e-3f));

    // 3. Tilted-pitch attitude compensation via AttitudeHistoryRing<16>
    perc.reset();
    const TimeUs t1 = 600'000u;
    const float pitch_mod = 0.35f; // ~20 deg nose-up
    att_hist.push({t1, euler_to_quat(0.0f, pitch_mod, 0.0f), 0.0f});

    RangeObservation fwd_ray{};
    fwd_ray.header.sample_time_us = t1;
    fwd_ray.header.publish_time_us = t1;
    fwd_ray.header.validity_flags = kValid;
    fwd_ray.sensor_index = 1u;
    fwd_ray.zone_count = 1u;
    fwd_ray.mount_yaw_rad = 0.05f;
    fwd_ray.mount_pitch_rad = 0.0f;
    fwd_ray.range_mm[0] = 2000u;
    fwd_ray.zone_status[0] = 1u;

    perc.update(&fwd_ray, 1u, att_hist, t1);
    CHECK(perc.view().sectors[0].state == SectorState::Occupied);
    CHECK(approx(perc.view().sectors[0].distance_m, 2.0f * std::cos(pitch_mod), 0.02f));

    // Steep pitch (> 45 deg nose-up) redirects body-forward ray into vertical kSectorUp cone
    perc.reset();
    const TimeUs t2 = 700'000u;
    const float pitch_steep = 0.90f; // > pi/4
    att_hist.push({t2, euler_to_quat(0.0f, pitch_steep, 0.0f), 0.0f});
    fwd_ray.header.sample_time_us = t2;
    fwd_ray.header.publish_time_us = t2;
    fwd_ray.mount_yaw_rad = 0.0f;

    perc.update(&fwd_ray, 1u, att_hist, t2);
    CHECK(perc.view().sectors[0].state == SectorState::Unknown);
    CHECK(perc.view().sectors[ClearancePerception::kSectorUp].state == SectorState::Occupied);
    CHECK(approx(perc.view().sectors[ClearancePerception::kSectorUp].distance_m,
                 2.0f * std::sin(pitch_steep), 0.02f));

    // 4. Strict expiration of stale sectors (> 100 ms) back to Unknown; invalid zones never become Free
    // At exact 100 ms boundary (t2 + 100'000), still valid
    perc.update(nullptr, 0u, att_hist, t2 + 100'000u);
    CHECK(perc.view().sectors[ClearancePerception::kSectorUp].state == SectorState::Occupied);

    // At 100.001 ms (t2 + 100'001), expires strictly to Unknown
    perc.update(nullptr, 0u, att_hist, t2 + 100'001u);
    CHECK(perc.view().sectors[ClearancePerception::kSectorUp].state == SectorState::Unknown);
    CHECK(perc.view().valid_sector_mask == 0u);
    CHECK((perc.view().header.validity_flags & kValid) == 0u);

    // Invalid zone_status (0) must never synthesize ObservedFree
    RangeObservation unk_obs = fwd_ray;
    unk_obs.header.sample_time_us = t2 + 120'000u;
    unk_obs.header.publish_time_us = t2 + 120'000u;
    unk_obs.zone_status[0] = 0u; // invalid/unknown
    perc.update(&unk_obs, 1u, att_hist, t2 + 120'000u);
    for (std::size_t i = 0u; i < ClearanceModel::kTotalSectors; ++i) {
        CHECK(perc.view().sectors[i].state == SectorState::Unknown);
    }
}

// ===========================================================================
// M05: Bounded Reactive Local Obstacle Avoidance
// ===========================================================================
void test_m05_local_avoidance() {
    AvoidanceConfig cfg{};
    LocalAvoidance avoid(cfg);

    const TimeUs now_us = 1'000'000u;
    const TimeUs sample_us = now_us - 40'000u; // clearance_expiry = now_us + 60'000u
    const VehicleState st = make_valid_state(now_us, {0.0f, 0.0f, -2.0f}, {0.0f, 0.0f, 0.0f}, 0.0f);
    const ModeDirective mode = make_mode(FlightMode::Inspection, now_us, 4u, cap::kFullMission, true, true);

    NominalReference nom{};
    nom.ref.header.sample_time_us = now_us;
    nom.ref.header.publish_time_us = now_us;
    nom.ref.header.validity_flags = kValid;
    nom.ref.header.frame_id = FrameId::LocalNed;
    nom.ref.header.source_id = SourceId::M03Mission;
    nom.ref.valid_until_us = now_us + 250'000u;
    nom.ref.reference_id = 1u;
    nom.ref.mode_epoch = 4u;
    nom.ref.state_reset_epoch = 1u;
    nom.pos_ned_m = {5.0f, 0.0f, -2.0f};
    nom.vel_ned_mps = {1.0f, 0.0f, 0.0f};
    nom.yaw_rad = 0.0f;
    nom.max_speed_mps = 1.5f;

    // 1. Nominal acceptance in clear corridor + inherited expiry <= clearance_expiry
    ClearanceModel clear_cm = make_uniform_clearance(sample_us, now_us, SectorState::ObservedFree, 4.0f);
    LocalReference res = avoid.update(st, nom, clear_cm, mode, now_us);
    CHECK(res.status == AvoidanceStatus::NominalAccepted);
    CHECK(res.selected_candidate == 0u);
    CHECK((res.ref.header.validity_flags & kValid) != 0u);
    const TimeUs expected_clearance_expiry = sample_us + cfg.clearance_max_age_us;
    CHECK(res.ref.valid_until_us == expected_clearance_expiry);
    CHECK(res.ref.valid_until_us <= expected_clearance_expiry);

    // Earlier nominal expiry also restricts inherited expiry
    NominalReference short_nom = nom;
    short_nom.ref.valid_until_us = now_us + 25'000u;
    LocalReference res_short = avoid.update(st, short_nom, clear_cm, mode, now_us);
    CHECK(res_short.status == AvoidanceStatus::NominalAccepted);
    CHECK(res_short.ref.valid_until_us == now_us + 25'000u);

    // 2. +/-1 adjacent swept-width check: sector 0 is ObservedFree (4.0 m),
    //    but adjacent sector 1 is Occupied at 0.50 m (< 0.85 * req_clear for cand 0 & 1).
    //    Nominal candidates 0 & 1 MUST be rejected and a left detour (cand 3) selected!
    avoid.reset();
    ClearanceModel adj_cm = clear_cm;
    adj_cm.sectors[1].state = SectorState::Occupied;
    adj_cm.sectors[1].distance_m = 0.50f;
    LocalReference res_adj = avoid.update(st, nom, adj_cm, mode, now_us);
    CHECK(res_adj.status == AvoidanceStatus::DetourSelected);
    CHECK(res_adj.selected_candidate == 3u); // Left detour avoids occupied adjacent sec 1

    // Forward obstacle in sector 0 at 0.50 m rejects cand 0, cand 1, AND adjacent cand 2 (sec 1)
    avoid.reset();
    ClearanceModel fwd_blk = clear_cm;
    fwd_blk.sectors[0].state = SectorState::Occupied;
    fwd_blk.sectors[0].distance_m = 0.50f;
    LocalReference res_fwd = avoid.update(st, nom, fwd_blk, mode, now_us);
    CHECK(res_fwd.status == AvoidanceStatus::DetourSelected);
    CHECK(res_fwd.selected_candidate == 3u); // Cand 2 (sec 1) rejected by +/-1 check against sec 0

    // 3. Rejection of motion into SectorState::Unknown (only rear sector 8 observed)
    avoid.reset();
    ClearanceModel unk_cm = make_uniform_clearance(sample_us, now_us, SectorState::Unknown, 0.0f);
    unk_cm.header.sample_time_us = sample_us;
    unk_cm.header.validity_flags = kValid;
    unk_cm.oldest_valid_sample_us = sample_us;
    unk_cm.valid_sector_mask = (std::uint32_t{1u} << 8u);
    unk_cm.sectors[8].sample_time_us = sample_us;
    unk_cm.sectors[8].distance_m = 4.0f;
    unk_cm.sectors[8].state = SectorState::ObservedFree;
    LocalReference res_unk = avoid.update(st, nom, unk_cm, mode, now_us);
    CHECK(res_unk.status == AvoidanceStatus::BrakingHold);
    CHECK(res_unk.selected_candidate == 8u);
    CHECK(approx(res_unk.vel_ned_mps.x, 0.0f, 1e-4f));
    CHECK(approx(res_unk.vel_ned_mps.y, 0.0f, 1e-4f));

    // 4. Sticky-side hysteresis preventing left/right oscillation
    // Step A: Block sectors 0, 15, and 2 at 0.45 m (< 0.48 m stop threshold) ->
    // forces wide left detour cand 5 (sec 13, -0.85 rad, last_side_sign_ = -1).
    avoid.reset();
    ClearanceModel left_only = clear_cm;
    left_only.sectors[0].state = SectorState::Occupied;
    left_only.sectors[0].distance_m = 0.45f;
    left_only.sectors[15].state = SectorState::Occupied;
    left_only.sectors[15].distance_m = 0.45f;
    left_only.sectors[2].state = SectorState::Occupied;
    left_only.sectors[2].distance_m = 0.45f;
    LocalReference step_a = avoid.update(st, nom, left_only, mode, now_us);
    CHECK(step_a.status == AvoidanceStatus::DetourSelected);
    CHECK(step_a.selected_candidate == 5u); // Wide left (-0.85 rad)

    // Step B: Clear sector 2 so cand 4 (right, sec 2) and cand 5 (left, sec 13) have
    // equal geometric cost. Without hysteresis cand 4 wins first; WITH sticky-side
    // hysteresis (+0.4 penalty on opposite side), cand 5 (left) MUST remain selected!
    ClearanceModel sym_blk = clear_cm;
    sym_blk.sectors[0].state = SectorState::Occupied;
    sym_blk.sectors[0].distance_m = 0.45f;
    sym_blk.sectors[15].state = SectorState::Occupied;
    sym_blk.sectors[15].distance_m = 0.45f;
    LocalReference step_b = avoid.update(st, nom, sym_blk, mode, now_us + 40'000u);
    CHECK(step_b.status == AvoidanceStatus::DetourSelected);
    CHECK(step_b.selected_candidate == 5u);

    // Confirm symmetric case from fresh reset picks cand 4 (proving hysteresis caused the difference)
    LocalAvoidance fresh_avoid(cfg);
    LocalReference fresh_sym = fresh_avoid.update(st, nom, sym_blk, mode, now_us + 40'000u);
    CHECK(fresh_sym.status == AvoidanceStatus::DetourSelected);
    CHECK(fresh_sym.selected_candidate == 4u);

    // 5. Infeasible when all candidates (including stop) are blocked inside margin
    ClearanceModel boxed_cm = make_uniform_clearance(sample_us, now_us, SectorState::Occupied, 0.30f);
    LocalReference res_inf = avoid.update(st, nom, boxed_cm, mode, now_us);
    CHECK(res_inf.status == AvoidanceStatus::Infeasible);
    CHECK((res_inf.ref.header.validity_flags & kValid) == 0u);
}

// ===========================================================================
// M06: Cascaded Trajectory Tracking
// ===========================================================================
void test_m06_trajectory_tracking() {
    TrajectoryTracker trk{};
    TimeUs now_us = 2'000'000u;
    const VehicleState st = make_valid_state(now_us, {0.0f, 0.0f, -2.0f}, {0.0f, 0.0f, 0.0f}, 0.0f);
    const LocalReference empty_ref{};
    ControlStatus ctrl{};

    // 1. Disarmed / Initializing / FaultLatched / unpermitted -> zero thrust, invalid bundle
    const FlightMode zero_modes[3] = {
        FlightMode::Disarmed, FlightMode::Initializing, FlightMode::FaultLatched
    };
    for (FlightMode m : zero_modes) {
        const ModeDirective d = make_mode(m, now_us, 1u, cap::kFullMission, false, false);
        const GuidanceBundle gb = trk.update(empty_ref, st, d, ctrl, now_us);
        CHECK(approx(gb.thrust_norm, 0.0f, 1e-6f));
        CHECK((gb.ref.header.validity_flags & kValid) == 0u);
    }
    {
        const ModeDirective unperm = make_mode(FlightMode::Inspection, now_us, 1u, cap::kFullMission, false, true);
        const GuidanceBundle gb = trk.update(empty_ref, st, unperm, ctrl, now_us);
        CHECK(approx(gb.thrust_norm, 0.0f, 1e-6f));
        CHECK((gb.ref.header.validity_flags & kValid) == 0u);
    }

    // 2. Armed / Takeoff / Hold / Landing / Degraded outputs
    now_us += 20'000u;
    {
        const ModeDirective d = make_mode(FlightMode::Armed, now_us, 2u, cap::kFullMission, true, false);
        const GuidanceBundle gb = trk.update(empty_ref, st, d, ctrl, now_us);
        CHECK((gb.ref.header.validity_flags & kValid) != 0u);
        CHECK(approx(gb.thrust_norm, 0.12f, 1e-4f));
    }
    now_us += 20'000u;
    {
        const ModeDirective d = make_mode(FlightMode::Takeoff, now_us, 3u, cap::kFullMission, true, false);
        const GuidanceBundle gb = trk.update(empty_ref, st, d, ctrl, now_us);
        CHECK((gb.ref.header.validity_flags & kValid) != 0u);
        CHECK(gb.thrust_norm > 0.50f); // Climb thrust > hover
    }
    now_us += 20'000u;
    {
        const VehicleState moving_st = make_valid_state(now_us, {0.0f, 0.0f, -2.0f}, {0.8f, 0.0f, 0.0f}, 0.0f);
        const ModeDirective d = make_mode(FlightMode::Hold, now_us, 4u, cap::kFullMission, true, false);
        const GuidanceBundle gb = trk.update(empty_ref, moving_st, d, ctrl, now_us);
        CHECK((gb.ref.header.validity_flags & kValid) != 0u);
        CHECK(approx(gb.thrust_norm, 0.50f, 1e-3f));
        float r = 0.0f, p = 0.0f, y = 0.0f;
        quat_to_euler(gb.att_sp, r, p, y);
        CHECK(p > 0.05f); // Nose-up braking pitch against +X velocity
    }
    now_us += 20'000u;
    {
        const ModeDirective d = make_mode(FlightMode::Landing, now_us, 5u, cap::kFullMission, true, false);
        const GuidanceBundle gb = trk.update(empty_ref, st, d, ctrl, now_us);
        CHECK((gb.ref.header.validity_flags & kValid) != 0u);
        CHECK(gb.thrust_norm < 0.50f); // Controlled descent
    }
    now_us += 20'000u;
    {
        const ModeDirective d = make_mode(FlightMode::Degraded, now_us, 6u, cap::kAttitude | cap::kHeight, true, false);
        const GuidanceBundle gb = trk.update(empty_ref, st, d, ctrl, now_us);
        CHECK((gb.ref.header.validity_flags & kValid) != 0u);
        CHECK(gb.thrust_norm < 0.50f);
    }

    // 3. 160 ms level-hover epoch-transition handoff on entering Inspection
    const TimeUs enter_us = 3'000'000u;
    const ModeDirective insp_m = make_mode(FlightMode::Inspection, enter_us, 7u, cap::kFullMission, true, true);
    LocalReference stale_epoch_ref{};
    stale_epoch_ref.ref.header.sample_time_us = enter_us - 10'000u;
    stale_epoch_ref.ref.header.publish_time_us = enter_us - 10'000u;
    stale_epoch_ref.ref.header.validity_flags = kValid;
    stale_epoch_ref.ref.valid_until_us = enter_us + 200'000u;
    stale_epoch_ref.ref.mode_epoch = 6u; // Old mode_epoch while Avoidance catches up
    stale_epoch_ref.ref.state_reset_epoch = 1u;

    const GuidanceBundle ho_start = trk.update(stale_epoch_ref, st, insp_m, ctrl, enter_us);
    CHECK((ho_start.ref.header.validity_flags & kValid) != 0u);
    CHECK(approx(ho_start.thrust_norm, 0.50f, 1e-3f));

    const GuidanceBundle ho_edge = trk.update(stale_epoch_ref, st, insp_m, ctrl, enter_us + 160'000u);
    CHECK((ho_edge.ref.header.validity_flags & kValid) != 0u);

    const GuidanceBundle ho_expired = trk.update(stale_epoch_ref, st, insp_m, ctrl, enter_us + 160'001u);
    CHECK((ho_expired.ref.header.validity_flags & kValid) == 0u);

    // 4. Cascaded tracking in Inspection + inherited expiry propagation
    const TimeUs t_trk = enter_us + 200'000u;
    LocalReference lref{};
    lref.ref.header.sample_time_us = t_trk - 30'000u;
    lref.ref.header.publish_time_us = t_trk - 5'000u;
    lref.ref.header.validity_flags = kValid;
    lref.ref.valid_until_us = t_trk + 18'000u; // Shorter than 40 ms guidance lease
    lref.ref.reference_id = 12u;
    lref.ref.mode_epoch = 7u;
    lref.ref.state_reset_epoch = 1u;
    lref.pos_ned_m = {2.0f, 0.0f, -3.0f}; // Forward (+X) and climb (-Z)
    lref.vel_ned_mps = {1.0f, 0.0f, -0.2f};
    lref.acc_ff_mps2 = {0.0f, 0.0f, 0.0f};
    lref.yaw_rad = 0.0f;
    lref.status = AvoidanceStatus::NominalAccepted;

    const GuidanceBundle gb1 = trk.update(lref, st, insp_m, ctrl, t_trk);
    CHECK((gb1.ref.header.validity_flags & kValid) != 0u);
    CHECK(gb1.ref.valid_until_us == t_trk + 18'000u); // Inherited expiry NOT extended
    CHECK(gb1.ref.header.sample_time_us == lref.ref.header.sample_time_us);
    {
        float r = 0.0f, p = 0.0f, y = 0.0f;
        quat_to_euler(gb1.att_sp, r, p, y);
        CHECK(p < -0.05f); // Nose-down pitch to accelerate forward in +X
    }
    CHECK(gb1.thrust_norm > 0.50f); // Climb thrust

    // 5. Saturation-gated anti-windup: integrator grows when unsaturated, freezes when saturated
    lref.ref.valid_until_us = t_trk + 200'000u;
    const GuidanceBundle gb_u1 = trk.update(lref, st, insp_m, ctrl, t_trk + 20'000u);
    const GuidanceBundle gb_u2 = trk.update(lref, st, insp_m, ctrl, t_trk + 40'000u);
    CHECK(gb_u2.thrust_norm > gb_u1.thrust_norm); // Integrator accumulated (vel_int_.z more negative -> higher thrust)

    ctrl.saturated_axes = 0x01u;
    const GuidanceBundle gb_s1 = trk.update(lref, st, insp_m, ctrl, t_trk + 60'000u);
    const GuidanceBundle gb_s2 = trk.update(lref, st, insp_m, ctrl, t_trk + 80'000u);
    CHECK(approx(gb_s1.thrust_norm, gb_u2.thrust_norm, 1e-6f)); // Frozen!
    CHECK(approx(gb_s2.thrust_norm, gb_s1.thrust_norm, 1e-6f)); // Still frozen!

    ctrl.saturated_axes = 0x00u;
    const GuidanceBundle gb_resumed = trk.update(lref, st, insp_m, ctrl, t_trk + 100'000u);
    CHECK(gb_resumed.thrust_norm > gb_s2.thrust_norm); // Resumed integrating
}

// ===========================================================================
// M07: Flight Stabilization, Allocation & Final Gate
// ===========================================================================
void test_m07_flight_stabilization() {
    FlightStabilizer stab{};
    UrgentAbortLatch abort_latch{};
    const TimeUs now_us = 4'000'000u;

    VehicleState st = make_valid_state(now_us, {0.0f, 0.0f, -2.0f}, {0.0f, 0.0f, 0.0f}, 0.0f, cap::kFullMission, 2u);
    GuidanceBundle gb{};
    gb.ref.header.sample_time_us = now_us - 45'000u;
    gb.ref.header.publish_time_us = now_us - 5'000u;
    gb.ref.header.validity_flags = kValid;
    gb.ref.valid_until_us = now_us + 35'000u;
    gb.ref.mode_epoch = 5u;
    gb.ref.state_reset_epoch = 2u;
    gb.att_sp = euler_to_quat(0.0f, 0.0f, 0.0f);
    gb.thrust_norm = 0.50f;
    gb.yaw_rate_ff_rps = 0.0f;
    gb.capabilities = cap::kFullMission;
    gb.mode = FlightMode::Inspection;
    gb.armed_permitted = 1u;

    // 1. Valid level hover command -> bounded Quad-X motor outputs (~0.50), no saturation
    const ControlStatus cs_ok = stab.update(gb, st, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    CHECK(cs_ok.last_reject == Reject::None);
    CHECK(cs_ok.armed_output_active == 1u);
    CHECK(cs_ok.fallback_active == 0u);
    CHECK(cs_ok.saturated_axes == 0u);
    for (int i = 0; i < 4; ++i) {
        CHECK(approx(cs_ok.motor_cmd[i], 0.50f, 1e-4f));
    }
    CHECK(stab.max_inspection_clearance_age_us() == 45'000u);

    // 2. Extreme thrust + attitude demand -> saturation bitmask set & outputs clamped to [0, 1]
    GuidanceBundle gb_sat = gb;
    gb_sat.thrust_norm = 0.95f;
    gb_sat.att_sp = euler_to_quat(0.5f, 0.5f, 0.0f);
    const ControlStatus cs_sat = stab.update(gb_sat, st, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    CHECK(cs_sat.last_reject == Reject::None);
    CHECK(cs_sat.saturated_axes != 0u);
    for (int i = 0; i < 4; ++i) {
        CHECK(cs_sat.motor_cmd[i] >= 0.0f && cs_sat.motor_cmd[i] <= 1.0f);
    }

    // 3. Immediate rejection on live M02 state_reset_epoch mismatch (even when bundle matches old epoch)
    VehicleState st_reset = st;
    st_reset.state_reset_epoch = 3u; // M02 reset ahead of 50 Hz GuidanceBundle (epoch 2)
    const ControlStatus cs_reset_air = stab.update(gb, st_reset, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    CHECK(cs_reset_air.last_reject == Reject::ResetMismatch);
    // Airborne with valid attitude -> level damped descent fallback (thrust ~0.44)
    CHECK(cs_reset_air.fallback_active == 1u);
    CHECK(cs_reset_air.armed_output_active == 1u);
    for (int i = 0; i < 4; ++i) {
        CHECK(approx(cs_reset_air.motor_cmd[i], 0.44f, 1e-3f));
    }

    // Same mismatch on ground -> motors inhibited
    const ControlStatus cs_reset_gnd = stab.update(gb, st_reset, {0.0f, 0.0f, 0.0f}, abort_latch, false, now_us);
    CHECK(cs_reset_gnd.last_reject == Reject::ResetMismatch);
    CHECK(cs_reset_gnd.fallback_active == 0u);
    CHECK(cs_reset_gnd.armed_output_active == 0u);
    for (int i = 0; i < 4; ++i) {
        CHECK(approx(cs_reset_gnd.motor_cmd[i], 0.0f, 1e-6f));
    }

    // 4. Immediate rejection on UrgentAbortLatch (ground inhibit vs airborne damped descent)
    abort_latch.latch(99u, now_us);
    const ControlStatus cs_abort_gnd = stab.update(gb, st, {0.0f, 0.0f, 0.0f}, abort_latch, false, now_us);
    CHECK(cs_abort_gnd.last_reject == Reject::AbortLatched);
    CHECK(cs_abort_gnd.armed_output_active == 0u);
    CHECK(cs_abort_gnd.fallback_active == 0u);
    for (int i = 0; i < 4; ++i) {
        CHECK(approx(cs_abort_gnd.motor_cmd[i], 0.0f, 1e-6f));
    }

    const ControlStatus cs_abort_air = stab.update(gb, st, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    CHECK(cs_abort_air.last_reject == Reject::AbortLatched);
    CHECK(cs_abort_air.fallback_active == 1u);
    CHECK(cs_abort_air.armed_output_active == 1u);
    for (int i = 0; i < 4; ++i) {
        CHECK(approx(cs_abort_air.motor_cmd[i], 0.44f, 1e-3f));
    }

    // Airborne WITHOUT usable attitude -> must inhibit outputs (cannot stabilize)
    VehicleState st_no_att = st;
    st_no_att.capabilities &= ~cap::kAttitude;
    const ControlStatus cs_no_att = stab.update(gb, st_no_att, {0.0f, 0.0f, 0.0f}, abort_latch, true, now_us);
    CHECK(cs_no_att.armed_output_active == 0u);
    CHECK(cs_no_att.fallback_active == 0u);
    CHECK(stab.gate_rejections() == 5u);
}

// ===========================================================================
// M08: Capability-Based Mission Supervisor (9-state FSM)
// ===========================================================================
void test_m08_mission_supervisor() {
    SupervisorConfig cfg{};
    MissionSupervisor sup(cfg);
    TimeUs t_us = 100'000u;

    CHECK(sup.mode() == FlightMode::Initializing);
    VehicleState st = make_valid_state(t_us, {0.0f, 0.0f, 0.0f});
    SupervisorInputs in{};
    in.preflight_ok = true;
    in.route_loaded = false;

    // 1. Initializing -> Disarmed
    ModeDirective d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Disarmed);
    CHECK(d.armed_permitted == 0u);
    CHECK(d.mission_permitted == 0u);

    // Arming rejected when route is not loaded
    t_us += 20'000u;
    in.operator_arm_cmd = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Disarmed);

    // 2. Disarmed -> Armed (with route loaded)
    t_us += 20'000u;
    in.route_loaded = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Armed);
    CHECK(d.armed_permitted == 1u);
    CHECK(d.mission_permitted == 0u);

    // 3. Armed -> Takeoff
    t_us += 20'000u;
    in.operator_start_cmd = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Takeoff);
    CHECK(d.armed_permitted == 1u);

    // 4. Takeoff -> Inspection once altitude >= 1.2 m with full localization caps
    t_us += 100'000u;
    st.pos_ned_m.z = -1.5f;
    in.airborne = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Inspection);
    CHECK(d.mission_permitted == 1u);

    // 5. Inspection -> Hold -> Inspection (battery warning, link loss, infeasible avoidance)
    t_us += 20'000u;
    in.battery_warning = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Hold);
    CHECK(d.mission_permitted == 0u);

    t_us += 20'000u;
    in.battery_warning = false;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Inspection);

    t_us += 20'000u;
    in.link_lost = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Hold);

    t_us += 20'000u;
    in.link_lost = false;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Inspection);

    t_us += 20'000u;
    in.avoidance_status = AvoidanceStatus::Infeasible;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Hold);

    t_us += 20'000u;
    in.avoidance_status = AvoidanceStatus::NominalAccepted;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Inspection);

    // 6. Hold timeout -> Landing -> touchdown -> Disarmed
    t_us += 20'000u;
    in.battery_warning = true;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Hold);

    // Exceed max_hold_duration_us (10 s)
    t_us += cfg.max_hold_duration_us + 100'000u;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Landing);

    t_us += 100'000u;
    in.battery_warning = false;
    in.touchdown_confirmed = true;
    in.airborne = false;
    d = sup.update(st, in, t_us);
    CHECK(d.mode == FlightMode::Disarmed);
    CHECK(d.armed_permitted == 0u);

    // 7. Inspection -> Degraded on optical-flow loss (cap::kHorizVel cleared) -> touchdown -> FaultLatched
    sup.reset();
    t_us = 100'000u;
    st = make_valid_state(t_us, {0.0f, 0.0f, -1.5f});
    in = SupervisorInputs{};
    in.preflight_ok = true;
    in.route_loaded = true;
    in.operator_arm_cmd = true;
    in.operator_start_cmd = true;
    in.airborne = true;
    CHECK(sup.update(st, in, t_us).mode == FlightMode::Disarmed);
    CHECK(sup.update(st, in, t_us + 20'000u).mode == FlightMode::Armed);
    CHECK(sup.update(st, in, t_us + 40'000u).mode == FlightMode::Takeoff);
    CHECK(sup.update(st, in, t_us + 60'000u).mode == FlightMode::Inspection);

    st.capabilities &= ~cap::kHorizVel;
    d = sup.update(st, in, t_us + 80'000u);
    CHECK(d.mode == FlightMode::Degraded);
    CHECK(d.armed_permitted == 1u);
    CHECK(d.mission_permitted == 0u);

    in.touchdown_confirmed = true;
    in.airborne = false;
    d = sup.update(st, in, t_us + 100'000u);
    CHECK(d.mode == FlightMode::FaultLatched);
    CHECK(d.armed_permitted == 0u);

    // Non-rearmable FaultLatched: stays latched even after clearing faults and sending arm command
    st.capabilities = cap::kFullMission;
    in.touchdown_confirmed = false;
    in.abort_latched = false;
    in.operator_arm_cmd = true;
    d = sup.update(st, in, t_us + 200'000u);
    CHECK(d.mode == FlightMode::FaultLatched);
    CHECK(d.armed_permitted == 0u);

    // 8. Abort while airborne -> Landing -> FaultLatched on touchdown
    sup.reset();
    t_us = 100'000u;
    st = make_valid_state(t_us, {0.0f, 0.0f, -1.5f});
    in = SupervisorInputs{};
    in.preflight_ok = true;
    in.route_loaded = true;
    in.operator_arm_cmd = true;
    in.operator_start_cmd = true;
    in.airborne = true;
    CHECK(sup.update(st, in, t_us).mode == FlightMode::Disarmed);
    CHECK(sup.update(st, in, t_us + 20'000u).mode == FlightMode::Armed);
    CHECK(sup.update(st, in, t_us + 40'000u).mode == FlightMode::Takeoff);
    CHECK(sup.update(st, in, t_us + 60'000u).mode == FlightMode::Inspection);

    in.abort_latched = true;
    d = sup.update(st, in, t_us + 80'000u);
    CHECK(d.mode == FlightMode::Landing);
    CHECK(d.fault_code == 2u);

    in.touchdown_confirmed = true;
    in.airborne = false;
    d = sup.update(st, in, t_us + 100'000u);
    CHECK(d.mode == FlightMode::FaultLatched);
    CHECK(d.armed_permitted == 0u);

    // 9. Abort on ground (Disarmed -> FaultLatched directly)
    sup.reset();
    in = SupervisorInputs{};
    in.preflight_ok = true;
    CHECK(sup.update(st, in, t_us).mode == FlightMode::Disarmed);
    in.abort_latched = true;
    CHECK(sup.update(st, in, t_us + 20'000u).mode == FlightMode::FaultLatched);
}

} // namespace

int main() {
    test_m01_sensor_processing();
    test_m02_state_estimation();
    test_m03_mission_manager();
    test_m04_clearance_perception();
    test_m05_local_avoidance();
    test_m06_trajectory_tracking();
    test_m07_flight_stabilization();
    test_m08_mission_supervisor();
    std::cout << "ALL 8 MODULE UNIT TESTS (M01-M08) PASSED\n";
    return 0;
}
