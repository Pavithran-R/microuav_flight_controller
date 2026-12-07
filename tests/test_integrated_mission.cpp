#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "runtime/autonomy_system.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"
#include "simulation/scenarios/scenario_config.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>

namespace {

using namespace uav;

int g_failures = 0;

void check(bool cond, const char* expr, const char* test_name, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << test_name << ":" << line << " -> " << expr << "\n";
        ++g_failures;
    }
}

#define EXPECT(cond) check((cond), #cond, __func__, __LINE__)

struct IntegratedRunResult {
    domain::FlightMode final_mode{domain::FlightMode::Initializing};
    bool route_complete{false};
    bool collided{false};
    bool entered_degraded{false};
    bool entered_inspection{false};
    bool abort_latched{false};
    float final_pos_err_m{0.0f};
    float min_hazard_clearance_m{99.0f};
    domain::TimeUs max_clearance_age_us{0u};
    std::uint32_t inspection_gate_rejections{0u};
    std::uint32_t avoidance_detours{0u};
    std::uint32_t mag_rejections{0u};
    std::uint32_t terrain_step_events{0u};
    std::uint32_t stale_cycles_after_reset{0u};
    std::uint32_t reset_mismatch_rejections{0u};
    domain::TimeUs abort_to_latch_latency_us{0u};
    std::uint32_t log_records_drained{0u};
    std::uint32_t log_records_dropped{0u};
    std::uint32_t log_high_watermark{0u};
    std::uint32_t captures_confirmed{0u};
    std::uint32_t deadline_misses{0u};
};

domain::CameraCaptureResult test_camera_cb(
    const domain::CameraCaptureRequest& req,
    domain::TimeUs now_us,
    void* ud) noexcept {
    auto* sensors = static_cast<sim::SyntheticSensorSuite*>(ud);
    return sensors->simulate_camera_capture(req, now_us);
}

IntegratedRunResult run_integrated_scenario(const char* base_scenario,
                                            bool inject_reset,
                                            bool inject_sd_stall_abort,
                                            std::uint32_t seed_override = 0u,
                                            domain::TimeUs duration_override = 0u) {
    sim::ScenarioSpec spec = sim::make_scenario(base_scenario);
    if (seed_override != 0u) {
        spec.seed            = seed_override;
        spec.sensor_cfg.seed = seed_override;
    }
    if (duration_override != 0u) {
        spec.duration_us = duration_override;
    }

    const sim::WarehouseEnvironment env =
        sim::WarehouseEnvironment::make_default_warehouse(spec.include_unexpected_pillar);

    sim::QuadrotorPlant plant{};
    const domain::Vec3f launch_pos{0.0f, 0.0f, 0.0f};
    const float launch_yaw = 0.0f;
    plant.reset(launch_pos, launch_yaw);

    sim::SyntheticSensorSuite sensors(spec.sensor_cfg);

    std::array<flight::Waypoint, flight::MissionManager::kMaxWaypoints> route{};
    const std::size_t route_len =
        std::min(spec.waypoint_count, flight::MissionManager::kMaxWaypoints);
    for (std::size_t i = 0u; i < route_len; ++i) {
        route[i].pos_ned_m           = spec.waypoints[i].pos_ned;
        route[i].yaw_rad             = spec.waypoints[i].yaw_rad;
        route[i].max_speed_mps       = spec.waypoints[i].max_speed_mps;
        route[i].acceptance_radius_m = 0.45f;
        route[i].target_id           = spec.waypoints[i].target_id;
        route[i].capture_image       = spec.waypoints[i].capture;
    }

    constexpr domain::TimeUs kStartUs = 50'000u;
    constexpr domain::TimeUs kDtUs    = 1'250u;

    domain::SystemConfig cfg{};
    // Calibrate stopping-distance envelope to closed-loop QuadrotorPlant + M06 dynamics
    cfg.avoidance.vehicle_margin_m        = 0.85f;
    cfg.avoidance.conservative_decel_mps2 = 1.0f;
    cfg.avoidance.reaction_delay_s        = 0.12f;
    runtime::AutonomySystem sys{};
    sys.initialize(cfg, route.data(), route_len, launch_pos, launch_yaw, kStartUs);
    sys.set_camera_handler(&test_camera_cb, &sensors);

    IntegratedRunResult res{};
    bool reset_done     = false;
    bool abort_injected = false;

    const std::uint64_t total_steps = spec.duration_us / kDtUs;
    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed_us = step * kDtUs;
        const domain::TimeUs now_us     = kStartUs + elapsed_us;

        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const sim::GroundTruthState& gt = plant.truth();

        if (gt.collided) {
            res.collided = true;
        }
        if (gt.airborne) {
            const float clr = env.min_hazard_clearance(gt.pos_ned);
            if (clr < res.min_hazard_clearance_m) {
                res.min_hazard_clearance_m = clr;
            }
        }

        const bool mission_done = sys.mission_completed();
        const bool arm_cmd      = (!mission_done) && (elapsed_us >= 100'000u);
        const bool start_cmd    = (!mission_done) && (elapsed_us >= 200'000u);
        sys.set_operator_commands(arm_cmd, start_cmd, false);

        const float floor_z = env.floor_elevation_ned(gt.pos_ned.x, gt.pos_ned.y);
        const bool touchdown =
            (!gt.airborne) && (gt.pos_ned.z >= (floor_z - 0.03f));
        const bool sd_stalled =
            inject_sd_stall_abort &&
            (elapsed_us >= 5'000'000u) && (elapsed_us < 5'500'000u);
        sys.set_environment_flags(gt.airborne, touchdown, false, false, false, sd_stalled);

        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(gt, imu_raw)) {
            imu_raw.status_flags =
                (imu_raw.status_flags == static_cast<std::uint16_t>(domain::kValid))
                    ? 0u
                    : imu_raw.status_flags;
            (void)sys.push_imu_raw(imu_raw);
        }

        if ((step % 8u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_optical_flow(gt, now_us, aid)) {
                (void)sys.push_aiding_raw(aid);
            }
            if (sensors.produce_downward_tof(gt, env, now_us, aid)) {
                (void)sys.push_aiding_raw(aid);
            }
            domain::RangeObservation mz{};
            if (sensors.produce_multizone_tof(gt, env, now_us, mz)) {
                (void)sys.push_range_raw(mz, now_us);
            }
            std::array<domain::RangeObservation, 3> dirs{};
            if (sensors.produce_directional_tofs(gt, env, now_us, dirs)) {
                for (const auto& d : dirs) {
                    (void)sys.push_range_raw(d, now_us);
                }
            }
        }

        if ((step % 32u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_barometer(gt, now_us, aid)) {
                (void)sys.push_aiding_raw(aid);
            }
            if (sensors.produce_magnetometer(gt, env, now_us, aid)) {
                (void)sys.push_aiding_raw(aid);
            }
        }

        if (inject_reset && !reset_done && elapsed_us >= 5'000'000u &&
            sys.latest_mode().mode == domain::FlightMode::Inspection) {
            sys.inject_estimator_reset(gt.pos_ned, now_us);
            reset_done = true;
        }

        if (inject_sd_stall_abort && !abort_injected && elapsed_us >= 5'200'000u) {
            sys.inject_operator_abort(99u, now_us);
            abort_injected = true;
        }

        (void)sys.step_until(now_us);

        if (sys.latest_mode().mode == domain::FlightMode::Degraded) {
            res.entered_degraded = true;
        }
        if (sys.latest_mode().mode == domain::FlightMode::Inspection) {
            res.entered_inspection = true;
        }
    }

    const auto& gt  = plant.truth();
    const auto& est = sys.latest_state();
    const float dx  = est.pos_ned_m.x - gt.pos_ned.x;
    const float dy  = est.pos_ned_m.y - gt.pos_ned.y;
    const float dz  = est.pos_ned_m.z - gt.pos_ned.z;

    res.final_mode                 = sys.latest_mode().mode;
    res.route_complete             = sys.mission_completed();
    res.abort_latched              = sys.abort_latch().is_latched();
    res.final_pos_err_m            = std::sqrt(dx * dx + dy * dy + dz * dz);
    res.max_clearance_age_us       = sys.max_inspection_clearance_age_us();
    res.inspection_gate_rejections = sys.inspection_gate_rejections();
    res.avoidance_detours          = sys.avoidance_detours();
    res.mag_rejections             = sys.estimator().mag_rejections();
    res.terrain_step_events        = sys.estimator().terrain_step_events();
    res.stale_cycles_after_reset   = sys.stale_cycles_after_reset();
    res.reset_mismatch_rejections  = sys.reset_mismatch_rejections();
    res.abort_to_latch_latency_us  = sys.abort_to_latch_latency_us();
    res.log_records_drained        = sys.log_records_drained();
    res.log_records_dropped        = sys.fast_log_ring().dropped_records();
    res.log_high_watermark         = sys.fast_log_ring().high_watermark();
    res.captures_confirmed         = sys.captures_confirmed();
    res.deadline_misses            = sys.scheduler().total_deadline_misses();
    return res;
}

void test_nominal_warehouse() {
    const auto r = run_integrated_scenario("nominal_warehouse", false, false);
    EXPECT(r.entered_inspection);
    EXPECT(r.route_complete);
    EXPECT(r.deadline_misses == 0u);
    EXPECT(r.max_clearance_age_us > 0u);
    EXPECT(r.max_clearance_age_us <= 90'000u);
    EXPECT(r.inspection_gate_rejections == 0u);
    EXPECT(r.log_records_dropped == 0u);
    EXPECT(r.log_records_drained > 1000u);
    EXPECT(r.captures_confirmed >= 1u);
    EXPECT(!r.collided);
    std::cout << "[PASS] test_nominal_warehouse (clr_age=" << r.max_clearance_age_us
              << " us, imgs=" << r.captures_confirmed
              << ", err=" << r.final_pos_err_m << " m)\n";
}

void test_unexpected_pillar() {
    const auto r = run_integrated_scenario("unexpected_pillar", false, false);
    EXPECT(r.entered_inspection);
    EXPECT(r.avoidance_detours > 0u);
    EXPECT(!r.collided);
    EXPECT(r.min_hazard_clearance_m >= 0.25f);
    EXPECT(r.deadline_misses == 0u);
    std::cout << "[PASS] test_unexpected_pillar (detours=" << r.avoidance_detours
              << ", min_clr=" << r.min_hazard_clearance_m
              << " m, done=" << (r.route_complete ? "yes" : "no") << ")\n";
}

void test_flow_dropout() {
    const auto r = run_integrated_scenario("flow_dropout", false, false);
    EXPECT(r.entered_inspection);
    EXPECT(r.entered_degraded);
    EXPECT(r.final_mode == domain::FlightMode::Degraded ||
           r.final_mode == domain::FlightMode::FaultLatched);
    EXPECT(!r.collided);
    EXPECT(r.deadline_misses == 0u);
    std::cout << "[PASS] test_flow_dropout (final_mode="
              << domain::flight_mode_name(r.final_mode) << ")\n";
}

void test_magnetic_and_pallet() {
    const auto r = run_integrated_scenario("magnetic_and_pallet", false, false);
    EXPECT(r.entered_inspection);
    EXPECT(r.mag_rejections > 10u);
    EXPECT(r.terrain_step_events >= 1u);
    EXPECT(!r.collided);
    EXPECT(r.deadline_misses == 0u);
    std::cout << "[PASS] test_magnetic_and_pallet (mag_rej=" << r.mag_rejections
              << ", terrain_steps=" << r.terrain_step_events
              << ", done=" << (r.route_complete ? "yes" : "no") << ")\n";
}

void test_estimator_reset() {
    const auto r = run_integrated_scenario("nominal_warehouse", true, false, 606u);
    EXPECT(r.entered_inspection);
    EXPECT(r.stale_cycles_after_reset == 0u);
    EXPECT(r.reset_mismatch_rejections > 0u);
    EXPECT(!r.collided);
    EXPECT(r.deadline_misses == 0u);
    std::cout << "[PASS] test_estimator_reset (stale_after_reset=" << r.stale_cycles_after_reset
              << ", mismatch_caught=" << r.reset_mismatch_rejections << ")\n";
}

void test_sd_stall_abort() {
    const auto r = run_integrated_scenario("nominal_warehouse", false, true, 707u, 14'000'000u);
    EXPECT(r.entered_inspection);
    EXPECT(r.abort_latched);
    EXPECT(r.abort_to_latch_latency_us > 0u);
    EXPECT(r.abort_to_latch_latency_us <= 15'000u);
    EXPECT(r.log_records_dropped == 0u);
    EXPECT(r.log_high_watermark > 10'000u); // Confirms 500 ms stall actually buffered in ring
    EXPECT(r.final_mode == domain::FlightMode::FaultLatched);
    EXPECT(r.deadline_misses == 0u);
    std::cout << "[PASS] test_sd_stall_abort (abort_lat=" << r.abort_to_latch_latency_us
              << " us, hwm=" << r.log_high_watermark << " B, drops="
              << r.log_records_dropped << ")\n";
}

} // namespace

int main() {
    test_nominal_warehouse();
    test_unexpected_pillar();
    test_flow_dropout();
    test_magnetic_and_pallet();
    test_estimator_reset();
    test_sd_stall_abort();

    if (g_failures != 0) {
        std::cerr << "INTEGRATED MISSION TESTS FAILED: " << g_failures << " failure(s).\n";
        return 1;
    }
    std::cout << "ALL 6 INTEGRATED MISSION TESTS PASSED.\n";
    return 0;
}
