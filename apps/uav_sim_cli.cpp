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
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace {

using namespace uav;

struct SimMetrics {
    std::string scenario_name{};
    domain::FlightMode final_mode{domain::FlightMode::Initializing};
    bool route_complete{false};
    bool collided{false};
    float final_pos_err_m{0.0f};
    domain::TimeUs max_clearance_age_us{0u};
    std::uint32_t inspection_gate_rejections{0u};
    std::uint32_t avoidance_detours{0u};
    float min_obstacle_clearance_m{99.0f};
    std::uint32_t mag_rejections{0u};
    std::uint32_t terrain_step_events{0u};
    std::uint32_t stale_cycles_after_reset{0u};
    std::uint32_t reset_mismatch_rejections{0u};
    domain::TimeUs abort_to_latch_latency_us{0u};
    std::uint32_t log_records_drained{0u};
    std::uint32_t log_records_dropped{0u};
    std::uint32_t images_persisted{0u};
    std::uint32_t deadline_misses{0u};
};

domain::CameraCaptureResult sim_camera_callback(
    const domain::CameraCaptureRequest& req,
    domain::TimeUs now_us,
    void* ud) noexcept {
    auto* sensors = static_cast<sim::SyntheticSensorSuite*>(ud);
    return sensors->simulate_camera_capture(req, now_us);
}

sim::ScenarioSpec build_scenario_spec(const std::string& name,
                                      bool& inject_reset,
                                      bool& inject_sd_stall_abort) {
    inject_reset          = false;
    inject_sd_stall_abort = false;

    if (name == "estimator_reset") {
        inject_reset = true;
        sim::ScenarioSpec spec = sim::make_scenario("nominal_warehouse");
        spec.name              = "estimator_reset";
        spec.seed              = 606u;
        spec.sensor_cfg.seed   = spec.seed;
        spec.duration_us       = 20'000'000u;
        return spec;
    }
    if (name == "sd_stall_abort") {
        inject_sd_stall_abort = true;
        sim::ScenarioSpec spec = sim::make_scenario("nominal_warehouse");
        spec.name              = "sd_stall_abort";
        spec.seed              = 707u;
        spec.sensor_cfg.seed   = spec.seed;
        spec.duration_us       = 14'000'000u;
        return spec;
    }
    return sim::make_scenario(name.c_str());
}

SimMetrics run_scenario(const std::string& name, const std::string& trace_csv_path) {
    bool inject_reset          = false;
    bool inject_sd_stall_abort = false;
    const sim::ScenarioSpec spec = build_scenario_spec(name, inject_reset, inject_sd_stall_abort);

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

    constexpr domain::TimeUs kStartUs = 50'000u; // > 40 ms delayed-fusion horizon
    constexpr domain::TimeUs kDtUs    = 1'250u;  // 800 Hz IMU base cadence

    domain::SystemConfig cfg{};
    // Calibrate stopping-distance envelope to closed-loop QuadrotorPlant + M06 dynamics
    cfg.avoidance.vehicle_margin_m        = 0.85f;
    cfg.avoidance.conservative_decel_mps2 = 1.0f;
    cfg.avoidance.reaction_delay_s        = 0.12f;
    runtime::AutonomySystem sys{};
    sys.initialize(cfg, route.data(), route_len, launch_pos, launch_yaw, kStartUs);
    sys.set_camera_handler(&sim_camera_callback, &sensors);

    std::ofstream csv{};
    if (!trace_csv_path.empty()) {
        csv.open(trace_csv_path);
        if (csv.is_open()) {
            csv << "t_s,mode,gt_x,gt_y,gt_z,est_x,est_y,est_z,gt_vx,gt_vy,gt_vz,"
                   "hazard_clear_m,collided,fallback,reject,detours,log_used\n";
        }
    }

    bool ever_collided       = false;
    float min_hazard_clear_m = 99.0f;
    bool reset_done          = false;
    bool abort_injected      = false;

    const std::uint64_t total_steps = spec.duration_us / kDtUs;
    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed_us = step * kDtUs;
        const domain::TimeUs now_us     = kStartUs + elapsed_us;

        // 1. Advance simulated physics plant
        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const sim::GroundTruthState& gt = plant.truth();

        if (gt.collided) {
            ever_collided = true;
        }
        if (gt.airborne) {
            const float clr = env.min_hazard_clearance(gt.pos_ned);
            if (clr < min_hazard_clear_m) {
                min_hazard_clear_m = clr;
            }
        }

        // 2. Update operator commands & hardware/environment status flags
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

        // 3. Generate synthetic sensor measurements & push through external ports
        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(gt, imu_raw)) {
            // Translate SyntheticSensorSuite kValid (1) -> ImuConditioner fault-mask (0 = healthy)
            imu_raw.status_flags =
                (imu_raw.status_flags == static_cast<std::uint16_t>(domain::kValid))
                    ? 0u
                    : imu_raw.status_flags;
            (void)sys.push_imu_raw(imu_raw);
        }

        // 100 Hz aiding & range sensors (aligned to 10 ms Sensor task)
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

        // 25 Hz barometer & magnetometer
        if ((step % 32u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_barometer(gt, now_us, aid)) {
                (void)sys.push_aiding_raw(aid);
            }
            if (sensors.produce_magnetometer(gt, env, now_us, aid)) {
                (void)sys.push_aiding_raw(aid);
            }
        }

        // 4. Scenario-specific runtime fault/event injections
        if (inject_reset && !reset_done && elapsed_us >= 5'000'000u &&
            sys.latest_mode().mode == domain::FlightMode::Inspection) {
            const domain::Vec3f reloc_pos{
                gt.pos_ned.x,
                gt.pos_ned.y,
                gt.pos_ned.z
            };
            sys.inject_estimator_reset(reloc_pos, now_us);
            reset_done = true;
        }

        if (inject_sd_stall_abort && !abort_injected && elapsed_us >= 5'200'000u) {
            sys.inject_operator_abort(99u, now_us);
            abort_injected = true;
        }

        // 5. Execute all due scheduled tasks in deterministic virtual time
        (void)sys.step_until(now_us);

        // 6. Optional 20 Hz CSV trace logging
        if (csv.is_open() && (step % 40u) == 0u) {
            const auto& st   = sys.latest_state();
            const auto& ctrl = sys.latest_control();
            csv << std::fixed << std::setprecision(4)
                << (static_cast<double>(elapsed_us) * 1e-6) << ','
                << domain::flight_mode_name(sys.latest_mode().mode) << ','
                << gt.pos_ned.x << ',' << gt.pos_ned.y << ',' << gt.pos_ned.z << ','
                << st.pos_ned_m.x << ',' << st.pos_ned_m.y << ',' << st.pos_ned_m.z << ','
                << gt.vel_ned.x << ',' << gt.vel_ned.y << ',' << gt.vel_ned.z << ','
                << env.min_hazard_clearance(gt.pos_ned) << ','
                << (gt.collided ? 1 : 0) << ','
                << static_cast<unsigned>(ctrl.fallback_active) << ','
                << domain::reject_name(ctrl.last_reject) << ','
                << sys.avoidance_detours() << ','
                << sys.fast_log_ring().used_bytes() << '\n';
        }
    }

    const auto& gt  = plant.truth();
    const auto& est = sys.latest_state();
    const float dx  = est.pos_ned_m.x - gt.pos_ned.x;
    const float dy  = est.pos_ned_m.y - gt.pos_ned.y;
    const float dz  = est.pos_ned_m.z - gt.pos_ned.z;

    SimMetrics m{};
    m.scenario_name              = spec.name;
    m.final_mode                 = sys.latest_mode().mode;
    m.route_complete             = sys.mission_completed();
    m.collided                   = ever_collided;
    m.final_pos_err_m            = std::sqrt(dx * dx + dy * dy + dz * dz);
    m.max_clearance_age_us       = sys.max_inspection_clearance_age_us();
    m.inspection_gate_rejections = sys.inspection_gate_rejections();
    m.avoidance_detours          = sys.avoidance_detours();
    m.min_obstacle_clearance_m   = min_hazard_clear_m;
    m.mag_rejections             = sys.estimator().mag_rejections();
    m.terrain_step_events        = sys.estimator().terrain_step_events();
    m.stale_cycles_after_reset   = sys.stale_cycles_after_reset();
    m.reset_mismatch_rejections  = sys.reset_mismatch_rejections();
    m.abort_to_latch_latency_us  = sys.abort_to_latch_latency_us();
    m.log_records_drained        = sys.log_records_drained();
    m.log_records_dropped        = sys.fast_log_ring().dropped_records();
    m.images_persisted           = sys.captures_confirmed();
    m.deadline_misses            = sys.scheduler().total_deadline_misses();
    return m;
}

void print_table(const std::vector<SimMetrics>& results) {
    std::cout
        << std::left << std::setw(21) << "Scenario"
        << std::setw(14) << "FinalMode"
        << std::right
        << std::setw(6) << "Done"
        << std::setw(6) << "Coll"
        << std::setw(8) << "PosErr"
        << std::setw(9) << "ClrAgeMs"
        << std::setw(7) << "Detour"
        << std::setw(8) << "MinClr"
        << std::setw(7) << "MagRej"
        << std::setw(6) << "HAGL"
        << std::setw(9) << "AbortMs"
        << std::setw(11) << "LogDr/Dp"
        << std::setw(5) << "Img"
        << std::setw(6) << "DLMis"
        << '\n';
    std::cout << std::string(123u, '-') << '\n';

    for (const auto& m : results) {
        std::string log_str =
            std::to_string(m.log_records_drained) + "/" + std::to_string(m.log_records_dropped);
        std::cout
            << std::left << std::setw(21) << m.scenario_name
            << std::setw(14) << domain::flight_mode_name(m.final_mode)
            << std::right
            << std::setw(6) << (m.route_complete ? "YES" : "NO")
            << std::setw(6) << (m.collided ? "YES" : "NO")
            << std::setw(8) << std::fixed << std::setprecision(3) << m.final_pos_err_m
            << std::setw(9) << std::fixed << std::setprecision(2)
            << (static_cast<double>(m.max_clearance_age_us) * 1e-3)
            << std::setw(7) << m.avoidance_detours
            << std::setw(8) << std::fixed << std::setprecision(2) << m.min_obstacle_clearance_m
            << std::setw(7) << m.mag_rejections
            << std::setw(6) << m.terrain_step_events
            << std::setw(9) << std::fixed << std::setprecision(2)
            << (static_cast<double>(m.abort_to_latch_latency_us) * 1e-3)
            << std::setw(11) << log_str
            << std::setw(5) << m.images_persisted
            << std::setw(6) << m.deadline_misses
            << '\n';
    }
}

void print_usage(const char* argv0) {
    std::cerr << "Usage: " << argv0
              << " [--scenario nominal_warehouse|unexpected_pillar|flow_dropout|"
                 "magnetic_and_pallet|sensor_fault_burst|sd_stall_abort|estimator_reset|all]"
                 " [--trace-csv <path>]\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string scenario_arg = "all";
    std::string trace_csv{};

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--scenario") == 0 && (i + 1) < argc) {
            scenario_arg = argv[++i];
        } else if (std::strcmp(argv[i], "--trace-csv") == 0 && (i + 1) < argc) {
            trace_csv = argv[++i];
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            print_usage(argv[0]);
            return 1;
        }
    }

    static const std::array<const char*, 7> kAllScenarios = {{
        "nominal_warehouse",
        "unexpected_pillar",
        "flow_dropout",
        "magnetic_and_pallet",
        "sensor_fault_burst",
        "sd_stall_abort",
        "estimator_reset"
    }};

    std::vector<SimMetrics> results{};
    if (scenario_arg == "all") {
        for (const char* sc : kAllScenarios) {
            std::string csv_for_sc{};
            if (!trace_csv.empty()) {
                csv_for_sc = trace_csv + "." + sc + ".csv";
            }
            results.push_back(run_scenario(sc, csv_for_sc));
        }
    } else {
        bool known = false;
        for (const char* sc : kAllScenarios) {
            if (scenario_arg == sc) {
                known = true;
                break;
            }
        }
        if (!known) {
            std::cerr << "Unknown scenario: " << scenario_arg << "\n";
            print_usage(argv[0]);
            return 1;
        }
        results.push_back(run_scenario(scenario_arg, trace_csv));
    }

    print_table(results);
    return 0;
}
