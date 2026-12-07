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
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

using namespace uav;

std::uint64_t host_clock_ns() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    const auto ns  = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    return (ns > 0) ? static_cast<std::uint64_t>(ns) : 0u;
}

double safe_f(double v) noexcept {
    if (!std::isfinite(v)) {
        return 0.0;
    }
    return (v == 0.0) ? 0.0 : v;
}

double safe_f(float v) noexcept {
    return safe_f(static_cast<double>(v));
}

void write_num(std::ostream& os, double v, int prec = 4) {
    os << std::fixed << std::setprecision(prec) << safe_f(v);
}

void write_json_str(std::ostream& os, const std::string& s) {
    os << '"';
    for (const char c : s) {
        switch (c) {
            case '"':  os << "\\\""; break;
            case '\\': os << "\\\\"; break;
            case '\b': os << "\\b";  break;
            case '\f': os << "\\f";  break;
            case '\n': os << "\\n";  break;
            case '\r': os << "\\r";  break;
            case '\t': os << "\\t";  break;
            default:
                if (static_cast<unsigned char>(c) < 0x20u) {
                    os << ' ';
                } else {
                    os << c;
                }
                break;
        }
    }
    os << '"';
}

const char* avoidance_status_name(domain::AvoidanceStatus s) noexcept {
    switch (s) {
        case domain::AvoidanceStatus::NominalAccepted: return "NOMINAL";
        case domain::AvoidanceStatus::DetourSelected:  return "DETOUR";
        case domain::AvoidanceStatus::BrakingHold:     return "BRAKING_HOLD";
        case domain::AvoidanceStatus::Infeasible:      return "INFEASIBLE";
        case domain::AvoidanceStatus::InvalidInputs:   return "INVALID_INPUTS";
    }
    return "UNKNOWN";
}

const char* task_id_name(runtime::TaskId id) noexcept {
    switch (id) {
        case runtime::TaskId::Fast:           return "Fast";
        case runtime::TaskId::Sensor:         return "Sensor";
        case runtime::TaskId::Guidance:       return "Guidance";
        case runtime::TaskId::Avoidance:      return "Avoidance";
        case runtime::TaskId::Mission:        return "Mission";
        case runtime::TaskId::Telemetry:      return "Telemetry";
        case runtime::TaskId::StoragePayload: return "Storage/Payload";
        case runtime::TaskId::Count:          break;
    }
    return "Unknown";
}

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

struct TimelineItem {
    std::uint8_t task_id{0u};
    const char* name{"task"};
    double release_ms{0.0};
    double start_ms{0.0};
    double finish_ms{0.0};
    bool deadline_missed{false};
};

struct EventItem {
    double t_s{0.0};
    std::string kind{};
    std::string detail{};
};

struct SectorSample {
    double d{0.0};
    std::uint8_t s{0u};
};

struct FrameItem {
    double t_s{0.0};
    std::array<double, 10> gt{};
    std::array<double, 11> est{};
    // sensors
    double baro_alt{0.0};
    double down_tof{0.0};
    double flow_vx{0.0};
    bool flow_valid{false};
    double mag_yaw{0.0};
    double mag_norm_err{0.0};
    // ref
    double nom_x{0.0};
    double nom_y{0.0};
    double nom_z{0.0};
    double loc_x{0.0};
    double loc_y{0.0};
    double loc_z{0.0};
    double loc_vx{0.0};
    double loc_vy{0.0};
    const char* avoid_status{"INVALID_INPUTS"};
    std::uint8_t cand{0u};
    // ctrl
    std::array<double, 4> motors{};
    std::uint8_t sat{0u};
    const char* rej{"NONE"};
    bool fallback{false};
    bool armed{false};
    // health
    const char* mode{"INITIALIZING"};
    std::uint32_t mode_epoch{0u};
    std::uint32_t reset_epoch{1u};
    std::uint32_t caps{0u};
    std::size_t active_wp{0u};
    double clr_age_ms{0.0};
    std::uint32_t log_used{0u};
    std::uint32_t log_drops{0u};
    std::uint32_t imu_hwm{0u};
    // 16 horizontal clearance sectors
    std::array<SectorSample, domain::ClearanceModel::kHorizSectors> sectors{};
};

struct CustomWp {
    float x{0.0f};
    float y{0.0f};
    float alt_m{1.6f};
    float speed_mps{1.1f};
    bool capture{false};
};

struct CustomPillar {
    float x{4.0f};
    float y{0.0f};
};

struct ExportOverrides {
    bool has_seed{false};
    std::uint32_t seed{0u};
    bool has_duration{false};
    double duration_s{20.0};
    std::vector<CustomPillar> pillars{};
    std::vector<CustomWp> waypoints{};
    bool disable_default_pillar{false};
    bool has_flow_drop{false};
    double flow_start_s{0.0};
    double flow_end_s{0.0};
    bool has_baro_spike{false};
    double baro_start_s{0.0};
    double baro_end_s{0.0};
    float baro_spike_m{12.0f};
    bool has_sd_stall{false};
    double sd_start_s{0.0};
    double sd_dur_s{0.5};
    bool has_abort{false};
    double abort_at_s{0.0};
    bool has_reset{false};
    double reset_at_s{0.0};
};

bool parse_wp(const char* s, CustomWp& out) {
    // Format: x,y,alt_m,speed_mps,capture(0|1)
    std::stringstream ss(s);
    std::string tok;
    std::vector<double> vals;
    while (std::getline(ss, tok, ',')) {
        char* endp = nullptr;
        const double v = std::strtod(tok.c_str(), &endp);
        if (endp == tok.c_str() || *endp != '\0' || !std::isfinite(v)) return false;
        vals.push_back(v);
    }
    if (vals.size() < 2u || vals.size() > 5u) return false;
    out.x         = std::clamp(static_cast<float>(vals[0]), -0.4f, 11.4f);
    out.y         = std::clamp(static_cast<float>(vals[1]), -2.8f, 2.8f);
    out.alt_m     = (vals.size() >= 3u) ? std::clamp(static_cast<float>(vals[2]), 0.6f, 3.8f) : 1.6f;
    out.speed_mps = (vals.size() >= 4u) ? std::clamp(static_cast<float>(vals[3]), 0.3f, 2.0f) : 1.1f;
    out.capture   = (vals.size() >= 5u) ? (vals[4] >= 0.5) : false;
    return true;
}

bool parse_pair(const char* s, double& a, double& b) {
    char* end1 = nullptr;
    a = std::strtod(s, &end1);
    if (end1 == s || *end1 != ',') return false;
    char* end2 = nullptr;
    b = std::strtod(end1 + 1, &end2);
    return (end2 != end1 + 1) && (*end2 == '\0') && std::isfinite(a) && std::isfinite(b);
}

bool parse_triple(const char* s, double& a, double& b, double& c) {
    char* end1 = nullptr;
    a = std::strtod(s, &end1);
    if (end1 == s || *end1 != ',') return false;
    char* end2 = nullptr;
    b = std::strtod(end1 + 1, &end2);
    if (end2 == end1 + 1 || *end2 != ',') return false;
    char* end3 = nullptr;
    c = std::strtod(end2 + 1, &end3);
    return (end3 != end2 + 1) && (*end3 == '\0') &&
           std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

bool export_scenario_json(const std::string& scenario_name,
                          const ExportOverrides& ov,
                          std::ostream& os) {
    bool inject_reset          = false;
    bool inject_sd_stall_abort = false;
    sim::ScenarioSpec spec =
        build_scenario_spec(scenario_name, inject_reset, inject_sd_stall_abort);

    if (ov.has_seed) {
        spec.seed = ov.seed;
        spec.sensor_cfg.seed = ov.seed;
    }
    if (ov.has_duration) {
        spec.duration_us = static_cast<domain::TimeUs>(std::clamp(ov.duration_s, 5.0, 60.0) * 1e6);
    }
    if (ov.disable_default_pillar) {
        spec.include_unexpected_pillar = false;
    }
    if (ov.has_flow_drop && ov.flow_end_s > ov.flow_start_s) {
        spec.sensor_cfg.flow_dropout_start_us =
            50'000u + static_cast<domain::TimeUs>(std::max(0.0, ov.flow_start_s) * 1e6);
        spec.sensor_cfg.flow_dropout_end_us =
            50'000u + static_cast<domain::TimeUs>(std::max(0.0, ov.flow_end_s) * 1e6);
    }
    if (ov.has_baro_spike && ov.baro_end_s > ov.baro_start_s) {
        spec.sensor_cfg.baro_spike_start_us =
            50'000u + static_cast<domain::TimeUs>(std::max(0.0, ov.baro_start_s) * 1e6);
        spec.sensor_cfg.baro_spike_end_us =
            50'000u + static_cast<domain::TimeUs>(std::max(0.0, ov.baro_end_s) * 1e6);
        spec.sensor_cfg.baro_spike_m = std::clamp(ov.baro_spike_m, -30.0f, 30.0f);
    }

    sim::WarehouseEnvironment env =
        sim::WarehouseEnvironment::make_default_warehouse(spec.include_unexpected_pillar);
    for (std::size_t pi = 0u; pi < ov.pillars.size() && pi < 6u; ++pi) {
        const float px = std::clamp(ov.pillars[pi].x, 0.5f, 10.8f);
        const float py = std::clamp(ov.pillars[pi].y, -2.6f, 2.6f);
        (void)env.add_obstacle(sim::BoxObstacle{
            {px - 0.3f, py - 0.3f, -5.0f},
            {px + 0.3f, py + 0.3f, 0.0f},
            "custom_pillar",
            false
        });
    }

    const domain::TimeUs sd_start_us =
        ov.has_sd_stall ? static_cast<domain::TimeUs>(std::max(0.0, ov.sd_start_s) * 1e6)
                        : 5'000'000u;
    const domain::TimeUs sd_end_us =
        ov.has_sd_stall ? (sd_start_us + static_cast<domain::TimeUs>(std::clamp(ov.sd_dur_s, 0.05, 5.0) * 1e6))
                        : 5'500'000u;
    const bool enable_sd_stall = inject_sd_stall_abort || ov.has_sd_stall;

    const bool enable_abort = inject_sd_stall_abort || ov.has_abort;
    const domain::TimeUs abort_at_us =
        ov.has_abort ? static_cast<domain::TimeUs>(std::max(0.25, ov.abort_at_s) * 1e6)
                     : 5'200'000u;

    const bool enable_reset = inject_reset || ov.has_reset;
    const domain::TimeUs reset_at_us =
        ov.has_reset ? static_cast<domain::TimeUs>(std::max(0.5, ov.reset_at_s) * 1e6)
                     : 5'000'000u;

    sim::QuadrotorPlant plant{};
    const domain::Vec3f launch_pos{0.0f, 0.0f, 0.0f};
    const float launch_yaw = 0.0f;
    plant.reset(launch_pos, launch_yaw);

    sim::SyntheticSensorSuite sensors(spec.sensor_cfg);

    std::array<flight::Waypoint, flight::MissionManager::kMaxWaypoints> route{};
    std::size_t route_len = 0u;
    if (!ov.waypoints.empty()) {
        route_len = std::min(ov.waypoints.size(), flight::MissionManager::kMaxWaypoints);
        for (std::size_t i = 0u; i < route_len; ++i) {
            route[i].pos_ned_m           = domain::Vec3f{ov.waypoints[i].x, ov.waypoints[i].y, -ov.waypoints[i].alt_m};
            route[i].yaw_rad             = 0.0f;
            route[i].max_speed_mps       = ov.waypoints[i].speed_mps;
            route[i].acceptance_radius_m = 0.45f;
            route[i].target_id           = static_cast<std::uint16_t>(901u + i);
            route[i].capture_image       = ov.waypoints[i].capture;
        }
    } else {
        route_len = std::min(spec.waypoint_count, flight::MissionManager::kMaxWaypoints);
        for (std::size_t i = 0u; i < route_len; ++i) {
            route[i].pos_ned_m           = spec.waypoints[i].pos_ned;
            route[i].yaw_rad             = spec.waypoints[i].yaw_rad;
            route[i].max_speed_mps       = spec.waypoints[i].max_speed_mps;
            route[i].acceptance_radius_m = 0.45f;
            route[i].target_id           = spec.waypoints[i].target_id;
            route[i].capture_image       = spec.waypoints[i].capture;
        }
    }

    constexpr domain::TimeUs kStartUs   = 50'000u; // > 40 ms delayed-fusion horizon
    constexpr domain::TimeUs kDtUs      = 1'250u;  // 800 Hz IMU base cadence
    constexpr std::uint64_t  kFrameStep = 40u;     // 800 Hz / 40 = 20 Hz (50 ms)

    domain::SystemConfig cfg{};
    // Calibrate stopping-distance envelope identically to uav_sim_cli.cpp
    cfg.avoidance.vehicle_margin_m        = 0.85f;
    cfg.avoidance.conservative_decel_mps2 = 1.0f;
    cfg.avoidance.reaction_delay_s        = 0.12f;

    runtime::AutonomySystem sys(&host_clock_ns);
    sys.initialize(cfg, route.data(), route_len, launch_pos, launch_yaw, kStartUs);
    sys.set_camera_handler(&sim_camera_callback, &sensors);

    std::vector<TimelineItem> timeline{};
    timeline.reserve(128u);
    bool timeline_captured = false;

    std::vector<EventItem> events{};
    events.reserve(128u);

    const std::uint64_t total_steps = spec.duration_us / kDtUs;
    std::vector<FrameItem> frames{};
    frames.reserve(static_cast<std::size_t>((total_steps / kFrameStep) + 2u));

    // Latest synthetic sensor values for frame telemetry
    double last_baro_alt     = 0.0;
    double last_down_tof     = 0.0;
    double last_flow_vx      = 0.0;
    bool   last_flow_valid   = false;
    double last_mag_yaw      = 0.0;
    double last_mag_norm_err = 0.0;

    // Event edge-tracking state
    domain::FlightMode prev_mode             = sys.latest_mode().mode;
    std::uint32_t prev_reset_epoch           = sys.latest_state().state_reset_epoch;
    std::uint32_t prev_captures_confirmed    = 0u;
    std::uint32_t prev_captures_failed       = 0u;
    std::uint32_t prev_terrain_steps         = 0u;
    std::uint32_t prev_mag_rejections        = 0u;
    domain::TimeUs last_mag_event_us         = 0u;
    domain::AvoidanceStatus prev_avoid_stat  = domain::AvoidanceStatus::InvalidInputs;
    domain::Reject prev_reject               = domain::Reject::None;
    bool prev_abort_latched                  = false;
    bool prev_sd_stalled                     = false;
    bool prev_mission_done                   = false;
    bool prev_flow_dropout_win               = false;
    bool prev_baro_spike_win                 = false;
    bool prev_down_tof_dropout_win           = false;
    bool prev_range_dropout_win              = false;

    bool ever_collided       = false;
    float min_hazard_clear_m = 99.0f;
    bool reset_done          = false;
    bool abort_injected      = false;

    const auto in_win = [](domain::TimeUs t, domain::TimeUs s, domain::TimeUs e) noexcept {
        return (e > s) && (t >= s) && (t < e);
    };

    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed_us = step * kDtUs;
        const domain::TimeUs now_us     = kStartUs + elapsed_us;
        const double t_s                = static_cast<double>(elapsed_us) * 1e-6;

        // 1. Advance simulated physics plant
        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const sim::GroundTruthState& gt = plant.truth();

        if (gt.collided) {
            if (!ever_collided) {
                events.push_back(EventItem{t_s, "FAULT", "Collision detected with obstacle/wall"});
            }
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
            enable_sd_stall &&
            (elapsed_us >= sd_start_us) && (elapsed_us < sd_end_us);
        sys.set_environment_flags(gt.airborne, touchdown, false, false, false, sd_stalled);

        if (sd_stalled != prev_sd_stalled) {
            events.push_back(EventItem{
                t_s,
                sd_stalled ? "FAULT" : "INFO",
                sd_stalled ? "SD card storage stall started (500 ms window)"
                           : "SD card storage stall cleared; draining buffered logs"
            });
            prev_sd_stalled = sd_stalled;
        }

        // Log configured sensor fault windows
        const bool flow_drop_now = in_win(now_us, spec.sensor_cfg.flow_dropout_start_us,
                                          spec.sensor_cfg.flow_dropout_end_us);
        if (flow_drop_now != prev_flow_dropout_win) {
            events.push_back(EventItem{
                t_s,
                flow_drop_now ? "FAULT" : "INFO",
                flow_drop_now ? "Optical flow dropout window started"
                              : "Optical flow recovered"
            });
            prev_flow_dropout_win = flow_drop_now;
        }
        const bool baro_spike_now = in_win(now_us, spec.sensor_cfg.baro_spike_start_us,
                                           spec.sensor_cfg.baro_spike_end_us);
        if (baro_spike_now != prev_baro_spike_win) {
            events.push_back(EventItem{
                t_s,
                baro_spike_now ? "FAULT" : "INFO",
                baro_spike_now ? "Barometer +12 m pressure spike injected"
                               : "Barometer spike ended"
            });
            prev_baro_spike_win = baro_spike_now;
        }
        const bool dtof_drop_now = in_win(now_us, spec.sensor_cfg.down_tof_dropout_start_us,
                                          spec.sensor_cfg.down_tof_dropout_end_us);
        if (dtof_drop_now != prev_down_tof_dropout_win) {
            events.push_back(EventItem{
                t_s,
                dtof_drop_now ? "FAULT" : "INFO",
                dtof_drop_now ? "Downward ToF dropout started"
                              : "Downward ToF recovered"
            });
            prev_down_tof_dropout_win = dtof_drop_now;
        }
        const bool rng_drop_now = in_win(now_us, spec.sensor_cfg.range_dropout_start_us,
                                         spec.sensor_cfg.range_dropout_end_us);
        if (rng_drop_now != prev_range_dropout_win) {
            events.push_back(EventItem{
                t_s,
                rng_drop_now ? "FAULT" : "INFO",
                rng_drop_now ? "Obstacle ToF range array dropout started"
                             : "Obstacle ToF range array recovered"
            });
            prev_range_dropout_win = rng_drop_now;
        }

        // 3. Generate synthetic sensor measurements & push through external ports
        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(gt, imu_raw)) {
            imu_raw.status_flags =
                (imu_raw.status_flags == static_cast<std::uint16_t>(domain::kValid))
                    ? 0u
                    : imu_raw.status_flags;
            (void)sys.push_imu_raw(imu_raw);
        }

        // 100 Hz aiding & range sensors
        if ((step % 8u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_optical_flow(gt, now_us, aid)) {
                last_flow_valid = (aid.valid != 0u);
                const float h_scale = std::max(0.15f, sys.latest_state().h_agl_m);
                last_flow_vx = last_flow_valid ? safe_f(aid.v[0] * h_scale) : 0.0;
                (void)sys.push_aiding_raw(aid);
            }
            if (sensors.produce_downward_tof(gt, env, now_us, aid)) {
                last_down_tof = (aid.valid != 0u) ? safe_f(aid.v[0]) : 0.0;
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
                last_baro_alt = safe_f(aid.v[0]);
                (void)sys.push_aiding_raw(aid);
            }
            if (sensors.produce_magnetometer(gt, env, now_us, aid)) {
                last_mag_yaw      = safe_f(aid.v[0]);
                last_mag_norm_err = safe_f(aid.v[1]);
                (void)sys.push_aiding_raw(aid);
            }
        }

        // 4. Scenario-specific runtime fault/event injections
        if (enable_reset && !reset_done && elapsed_us >= reset_at_us &&
            sys.latest_mode().mode == domain::FlightMode::Inspection) {
            const domain::Vec3f reloc_pos{gt.pos_ned.x, gt.pos_ned.y, gt.pos_ned.z};
            sys.inject_estimator_reset(reloc_pos, now_us);
            reset_done = true;
        }

        if (enable_abort && !abort_injected && elapsed_us >= abort_at_us) {
            sys.inject_operator_abort(99u, now_us);
            abort_injected = true;
            events.push_back(EventItem{
                t_s, "ABORT", "Operator abort injected via Telemetry latch"
            });
        }

        // 5. Execute all due scheduled tasks in deterministic virtual time
        (void)sys.step_until(now_us);

        // Capture first 100 ms hyperperiod before VirtualScheduler<4096> trace ring wraps
        if (!timeline_captured && elapsed_us >= 100'000u) {
            const auto& sched = sys.scheduler();
            const std::size_t n = sched.trace_count();
            for (std::size_t i = 0u; i < n; ++i) {
                const auto& tr = sched.trace_at(i);
                if (tr.release_time_us < kStartUs ||
                    tr.release_time_us >= (kStartUs + 100'000u)) {
                    continue;
                }
                TimelineItem ti{};
                ti.task_id         = static_cast<std::uint8_t>(tr.id);
                ti.name            = task_id_name(tr.id);
                ti.release_ms      = static_cast<double>(tr.release_time_us - kStartUs) * 1e-3;
                ti.start_ms        = static_cast<double>(tr.start_time_us - kStartUs) * 1e-3;
                ti.finish_ms       = static_cast<double>(tr.finish_time_us - kStartUs) * 1e-3;
                ti.deadline_missed = (tr.deadline_missed != 0u);
                timeline.push_back(ti);
            }
            timeline_captured = true;
        }

        // Track discrete system events
        const auto& mode_dir = sys.latest_mode();
        const auto& st       = sys.latest_state();
        const auto& ctrl     = sys.latest_control();
        const auto& local    = sys.latest_local();

        if (mode_dir.mode != prev_mode) {
            std::ostringstream oss;
            oss << domain::flight_mode_name(prev_mode) << " -> "
                << domain::flight_mode_name(mode_dir.mode)
                << " (epoch " << mode_dir.mode_epoch << ")";
            events.push_back(EventItem{t_s, "MODE", oss.str()});
            prev_mode = mode_dir.mode;
        }

        if (st.state_reset_epoch != prev_reset_epoch) {
            std::ostringstream oss;
            oss << "Estimator coordinate reset -> state_reset_epoch=" << st.state_reset_epoch;
            events.push_back(EventItem{t_s, "RESET", oss.str()});
            prev_reset_epoch = st.state_reset_epoch;
        }

        if (sys.abort_latch().is_latched() && !prev_abort_latched) {
            std::ostringstream oss;
            oss << "UrgentAbortLatch engaged (reason=" << sys.abort_latch().reason()
                << ", latency=" << std::fixed << std::setprecision(2)
                << (static_cast<double>(sys.abort_to_latch_latency_us()) * 1e-3) << " ms)";
            events.push_back(EventItem{t_s, "ABORT", oss.str()});
            prev_abort_latched = true;
        }

        if (sys.captures_confirmed() > prev_captures_confirmed) {
            prev_captures_confirmed = sys.captures_confirmed();
            std::ostringstream oss;
            oss << "Inspection image persisted (#" << prev_captures_confirmed << ")";
            events.push_back(EventItem{t_s, "CAPTURE", oss.str()});
        }

        if (sys.mission_manager().captures_failed() > prev_captures_failed) {
            prev_captures_failed = sys.mission_manager().captures_failed();
            std::ostringstream oss;
            oss << "Camera capture timeout/failed (total failures=" << prev_captures_failed << ")";
            events.push_back(EventItem{t_s, "FAULT", oss.str()});
        }

        if (sys.estimator().terrain_step_events() > prev_terrain_steps) {
            prev_terrain_steps = sys.estimator().terrain_step_events();
            std::ostringstream oss;
            oss << "Downward ToF pallet/terrain step absorbed (h_terrain="
                << std::fixed << std::setprecision(2) << safe_f(st.h_terrain_m) << " m)";
            events.push_back(EventItem{t_s, "TERRAIN", oss.str()});
        }

        if (sys.estimator().mag_rejections() > prev_mag_rejections) {
            prev_mag_rejections = sys.estimator().mag_rejections();
            if (last_mag_event_us == 0u || (now_us - last_mag_event_us) >= 1'000'000u) {
                std::ostringstream oss;
                oss << "Magnetic disturbance rejected by innovation/norm gate (count="
                    << prev_mag_rejections << ")";
                events.push_back(EventItem{t_s, "MAG_REJECT", oss.str()});
                last_mag_event_us = now_us;
            }
        }

        if (local.status != prev_avoid_stat) {
            if (local.status == domain::AvoidanceStatus::DetourSelected ||
                local.status == domain::AvoidanceStatus::BrakingHold ||
                local.status == domain::AvoidanceStatus::Infeasible) {
                std::ostringstream oss;
                oss << "Avoidance switched to " << avoidance_status_name(local.status)
                    << " (candidate #" << static_cast<unsigned>(local.selected_candidate) << ")";
                events.push_back(EventItem{t_s, "AVOIDANCE", oss.str()});
            }
            prev_avoid_stat = local.status;
        }

        if (ctrl.last_reject != prev_reject) {
            if (ctrl.last_reject != domain::Reject::None &&
                (gt.airborne || ctrl.last_reject == domain::Reject::ResetMismatch ||
                 ctrl.last_reject == domain::Reject::AbortLatched)) {
                std::ostringstream oss;
                oss << "Actuator safety gate rejected command: "
                    << domain::reject_name(ctrl.last_reject);
                events.push_back(EventItem{t_s, "GATE_REJECT", oss.str()});
            }
            prev_reject = ctrl.last_reject;
        }

        if (sys.mission_completed() && !prev_mission_done) {
            prev_mission_done = true;
            events.push_back(EventItem{t_s, "MISSION", "All inspection waypoints completed"});
        }

        // 6. Record 20 Hz frame snapshot
        if ((step % kFrameStep) == 0u) {
            FrameItem f{};
            f.t_s = t_s;

            f.gt = {{
                safe_f(gt.pos_ned.x), safe_f(gt.pos_ned.y), safe_f(gt.pos_ned.z),
                safe_f(gt.vel_ned.x), safe_f(gt.vel_ned.y), safe_f(gt.vel_ned.z),
                safe_f(gt.roll),      safe_f(gt.pitch),     safe_f(gt.yaw),
                safe_f(gt.true_agl_m)
            }};

            float est_r = 0.0f;
            float est_p = 0.0f;
            float est_y = 0.0f;
            domain::quat_to_euler(st.att_body_to_ned, est_r, est_p, est_y);
            f.est = {{
                safe_f(st.pos_ned_m.x),   safe_f(st.pos_ned_m.y),   safe_f(st.pos_ned_m.z),
                safe_f(st.vel_ned_mps.x), safe_f(st.vel_ned_mps.y), safe_f(st.vel_ned_mps.z),
                safe_f(est_r),            safe_f(est_p),            safe_f(est_y),
                safe_f(st.h_agl_m),       safe_f(st.h_terrain_m)
            }};

            f.baro_alt     = last_baro_alt;
            f.down_tof     = last_down_tof;
            f.flow_vx      = last_flow_vx;
            f.flow_valid   = last_flow_valid;
            f.mag_yaw      = last_mag_yaw;
            f.mag_norm_err = last_mag_norm_err;

            const auto& nom = sys.latest_nominal();
            f.nom_x        = safe_f(nom.pos_ned_m.x);
            f.nom_y        = safe_f(nom.pos_ned_m.y);
            f.nom_z        = safe_f(nom.pos_ned_m.z);
            f.loc_x        = safe_f(local.pos_ned_m.x);
            f.loc_y        = safe_f(local.pos_ned_m.y);
            f.loc_z        = safe_f(local.pos_ned_m.z);
            f.loc_vx       = safe_f(local.vel_ned_mps.x);
            f.loc_vy       = safe_f(local.vel_ned_mps.y);
            f.avoid_status = avoidance_status_name(local.status);
            f.cand         = local.selected_candidate;

            f.motors = {{
                safe_f(ctrl.motor_cmd[0]), safe_f(ctrl.motor_cmd[1]),
                safe_f(ctrl.motor_cmd[2]), safe_f(ctrl.motor_cmd[3])
            }};
            f.sat      = ctrl.saturated_axes;
            f.rej      = domain::reject_name(ctrl.last_reject);
            f.fallback = (ctrl.fallback_active != 0u);
            f.armed    = (ctrl.armed_output_active != 0u);

            f.mode        = domain::flight_mode_name(mode_dir.mode);
            f.mode_epoch  = mode_dir.mode_epoch;
            f.reset_epoch = st.state_reset_epoch;
            f.caps        = st.capabilities;
            f.active_wp   = sys.mission_manager().active_index();

            const auto& bundle = sys.latest_guidance();
            const auto& clr    = sys.latest_clearance();
            double clr_age_ms  = 0.0;
            if (bundle.ref.header.sample_time_us > 0u &&
                now_us >= bundle.ref.header.sample_time_us) {
                clr_age_ms = static_cast<double>(now_us - bundle.ref.header.sample_time_us) * 1e-3;
            } else if (clr.oldest_valid_sample_us > 0u &&
                       now_us >= clr.oldest_valid_sample_us) {
                clr_age_ms = static_cast<double>(now_us - clr.oldest_valid_sample_us) * 1e-3;
            }
            f.clr_age_ms = safe_f(clr_age_ms);
            f.log_used   = sys.fast_log_ring().used_bytes();
            f.log_drops  = sys.fast_log_ring().dropped_records();
            f.imu_hwm    = sys.imu_fifo().high_watermark();

            for (std::size_t s_i = 0u; s_i < domain::ClearanceModel::kHorizSectors; ++s_i) {
                f.sectors[s_i].d = safe_f(clr.sectors[s_i].distance_m);
                f.sectors[s_i].s = static_cast<std::uint8_t>(clr.sectors[s_i].state);
            }

            frames.push_back(f);
        }
    }

    // Serialize strict valid JSON
    os << "{\n";

    // 1. meta
    os << "  \"meta\": {";
    os << "\"scenario\": "; write_json_str(os, spec.name);
    os << ", \"seed\": " << spec.seed;
    os << ", \"duration_s\": "; write_num(os, static_cast<double>(spec.duration_us) * 1e-6, 3);
    os << ", \"sample_hz\": 20";
    os << "},\n";

    // 2. warehouse
    const auto& rmin = env.room_min_ned();
    const auto& rmax = env.room_max_ned();
    os << "  \"warehouse\": {\n";
    os << "    \"x_min\": "; write_num(os, rmin.x, 3);
    os << ", \"x_max\": ";   write_num(os, rmax.x, 3);
    os << ", \"y_min\": ";   write_num(os, rmin.y, 3);
    os << ", \"y_max\": ";   write_num(os, rmax.y, 3);
    os << ", \"z_min\": ";   write_num(os, rmin.z, 3);
    os << ", \"z_max\": ";   write_num(os, rmax.z, 3);
    os << ",\n";

    os << "    \"obstacles\": [\n";
    for (std::size_t i = 0u; i < env.obstacle_count(); ++i) {
        const auto& ob = env.obstacle(i);
        os << "      {\"name\": "; write_json_str(os, ob.name ? ob.name : "");
        os << ", \"is_pallet\": " << (ob.is_pallet ? "true" : "false");
        os << ", \"min\": [";
        write_num(os, ob.min_ned.x, 3); os << ", ";
        write_num(os, ob.min_ned.y, 3); os << ", ";
        write_num(os, ob.min_ned.z, 3);
        os << "], \"max\": [";
        write_num(os, ob.max_ned.x, 3); os << ", ";
        write_num(os, ob.max_ned.y, 3); os << ", ";
        write_num(os, ob.max_ned.z, 3);
        os << "]}" << ((i + 1u < env.obstacle_count()) ? "," : "") << "\n";
    }
    os << "    ],\n";

    os << "    \"mag_zones\": [\n";
    for (std::size_t i = 0u; i < env.mag_zone_count(); ++i) {
        const auto& mz = env.mag_zone(i);
        os << "      {\"name\": "; write_json_str(os, mz.name ? mz.name : "");
        os << ", \"center\": [";
        write_num(os, mz.center_ned.x, 3); os << ", ";
        write_num(os, mz.center_ned.y, 3); os << ", ";
        write_num(os, mz.center_ned.z, 3);
        os << "], \"radius\": ";         write_num(os, mz.radius_m, 3);
        os << ", \"yaw_bias\": ";        write_num(os, mz.yaw_bias_rad, 3);
        os << ", \"field_norm_err\": ";  write_num(os, mz.field_norm_err, 3);
        os << "}" << ((i + 1u < env.mag_zone_count()) ? "," : "") << "\n";
    }
    os << "    ],\n";

    os << "    \"waypoints\": [\n";
    for (std::size_t i = 0u; i < route_len; ++i) {
        const auto& wp = route[i];
        os << "      {\"x\": "; write_num(os, wp.pos_ned_m.x, 3);
        os << ", \"y\": ";      write_num(os, wp.pos_ned_m.y, 3);
        os << ", \"z\": ";      write_num(os, wp.pos_ned_m.z, 3);
        os << ", \"yaw\": ";    write_num(os, wp.yaw_rad, 3);
        os << ", \"target_id\": " << wp.target_id;
        os << ", \"capture\": " << (wp.capture_image ? "true" : "false");
        os << "}" << ((i + 1u < route_len) ? "," : "") << "\n";
    }
    os << "    ]\n";
    os << "  },\n";

    // 3. tasks
    const auto& sched = sys.scheduler();
    os << "  \"tasks\": [\n";
    for (std::size_t i = 0u; i < static_cast<std::size_t>(runtime::TaskId::Count); ++i) {
        const auto tid = static_cast<runtime::TaskId>(i);
        const auto& d  = sched.diagnostics(tid);
        const double mean_host_ns =
            (d.executions > 0u)
                ? (static_cast<double>(d.host_exec_ns_sum) / static_cast<double>(d.executions))
                : 0.0;
        os << "    {\"name\": "; write_json_str(os, d.name ? d.name : task_id_name(tid));
        os << ", \"prio\": " << static_cast<unsigned>(d.priority);
        os << ", \"period_ms\": ";       write_num(os, static_cast<double>(d.period_us) * 1e-3, 3);
        os << ", \"phase_ms\": ";        write_num(os, static_cast<double>(d.phase_us) * 1e-3, 3);
        os << ", \"budget_ms\": ";       write_num(os, static_cast<double>(d.budget_us) * 1e-3, 3);
        os << ", \"execs\": " << d.executions;
        os << ", \"misses\": " << d.deadline_misses;
        os << ", \"max_sim_resp_ms\": "; write_num(os, static_cast<double>(d.max_simulated_response_us) * 1e-3, 3);
        os << ", \"mean_host_ns\": ";    write_num(os, mean_host_ns, 1);
        os << "}" << ((i + 1u < static_cast<std::size_t>(runtime::TaskId::Count)) ? "," : "") << "\n";
    }
    os << "  ],\n";

    // 4. timeline (first 100 ms hyperperiod)
    os << "  \"timeline\": [\n";
    for (std::size_t i = 0u; i < timeline.size(); ++i) {
        const auto& ti = timeline[i];
        os << "    {\"task_id\": " << static_cast<unsigned>(ti.task_id);
        os << ", \"name\": "; write_json_str(os, ti.name);
        os << ", \"release_ms\": "; write_num(os, ti.release_ms, 3);
        os << ", \"start_ms\": ";   write_num(os, ti.start_ms, 3);
        os << ", \"finish_ms\": ";  write_num(os, ti.finish_ms, 3);
        os << ", \"deadline_missed\": " << (ti.deadline_missed ? "true" : "false");
        os << "}" << ((i + 1u < timeline.size()) ? "," : "") << "\n";
    }
    os << "  ],\n";

    // 5. summary
    os << "  \"summary\": {";
    os << "\"final_mode\": "; write_json_str(os, domain::flight_mode_name(sys.latest_mode().mode));
    os << ", \"route_complete\": " << (sys.mission_completed() ? "true" : "false");
    os << ", \"collided\": " << (ever_collided ? "true" : "false");
    os << ", \"max_clearance_age_ms\": ";
    write_num(os, static_cast<double>(sys.max_inspection_clearance_age_us()) * 1e-3, 3);
    os << ", \"detours\": " << sys.avoidance_detours();
    os << ", \"min_clearance_m\": "; write_num(os, min_hazard_clear_m, 3);
    os << ", \"mag_rejections\": " << sys.estimator().mag_rejections();
    os << ", \"terrain_steps\": " << sys.estimator().terrain_step_events();
    os << ", \"abort_latency_ms\": ";
    write_num(os, static_cast<double>(sys.abort_to_latch_latency_us()) * 1e-3, 3);
    os << ", \"log_drained\": " << sys.log_records_drained();
    os << ", \"log_dropped\": " << sys.fast_log_ring().dropped_records();
    os << ", \"log_hwm_bytes\": " << sys.fast_log_ring().high_watermark();
    os << ", \"captures_confirmed\": " << sys.captures_confirmed();
    os << ", \"deadline_misses\": " << sched.total_deadline_misses();
    os << "},\n";

    // 6. events
    os << "  \"events\": [\n";
    for (std::size_t i = 0u; i < events.size(); ++i) {
        const auto& ev = events[i];
        os << "    {\"t_s\": "; write_num(os, ev.t_s, 3);
        os << ", \"kind\": ";   write_json_str(os, ev.kind);
        os << ", \"detail\": "; write_json_str(os, ev.detail);
        os << "}" << ((i + 1u < events.size()) ? "," : "") << "\n";
    }
    os << "  ],\n";

    // 7. frames
    os << "  \"frames\": [\n";
    for (std::size_t i = 0u; i < frames.size(); ++i) {
        const auto& f = frames[i];
        os << "    {\"t_s\": "; write_num(os, f.t_s, 3);

        os << ", \"gt\": [";
        for (std::size_t j = 0u; j < f.gt.size(); ++j) {
            if (j > 0u) os << ',';
            write_num(os, f.gt[j], 4);
        }
        os << "]";

        os << ", \"est\": [";
        for (std::size_t j = 0u; j < f.est.size(); ++j) {
            if (j > 0u) os << ',';
            write_num(os, f.est[j], 4);
        }
        os << "]";

        os << ", \"sensors\": {";
        os << "\"baro_alt\": ";     write_num(os, f.baro_alt, 3);
        os << ", \"down_tof\": ";   write_num(os, f.down_tof, 3);
        os << ", \"flow_vx\": ";    write_num(os, f.flow_vx, 3);
        os << ", \"flow_valid\": " << (f.flow_valid ? "true" : "false");
        os << ", \"mag_yaw\": ";    write_num(os, f.mag_yaw, 4);
        os << ", \"mag_norm_err\": "; write_num(os, f.mag_norm_err, 3);
        os << "}";

        os << ", \"ref\": {";
        os << "\"nom_x\": ";  write_num(os, f.nom_x, 3);
        os << ", \"nom_y\": "; write_num(os, f.nom_y, 3);
        os << ", \"nom_z\": "; write_num(os, f.nom_z, 3);
        os << ", \"loc_x\": "; write_num(os, f.loc_x, 3);
        os << ", \"loc_y\": "; write_num(os, f.loc_y, 3);
        os << ", \"loc_z\": "; write_num(os, f.loc_z, 3);
        os << ", \"loc_vx\": "; write_num(os, f.loc_vx, 3);
        os << ", \"loc_vy\": "; write_num(os, f.loc_vy, 3);
        os << ", \"avoid_status\": "; write_json_str(os, f.avoid_status);
        os << ", \"cand\": " << static_cast<unsigned>(f.cand);
        os << "}";

        os << ", \"ctrl\": {";
        os << "\"motors\": [";
        write_num(os, f.motors[0], 3); os << ',';
        write_num(os, f.motors[1], 3); os << ',';
        write_num(os, f.motors[2], 3); os << ',';
        write_num(os, f.motors[3], 3);
        os << "], \"sat\": " << static_cast<unsigned>(f.sat);
        os << ", \"rej\": "; write_json_str(os, f.rej);
        os << ", \"fallback\": " << (f.fallback ? "true" : "false");
        os << ", \"armed\": " << (f.armed ? "true" : "false");
        os << "}";

        os << ", \"health\": {";
        os << "\"mode\": "; write_json_str(os, f.mode);
        os << ", \"mode_epoch\": " << f.mode_epoch;
        os << ", \"reset_epoch\": " << f.reset_epoch;
        os << ", \"caps\": " << f.caps;
        os << ", \"active_wp\": " << f.active_wp;
        os << ", \"clr_age_ms\": "; write_num(os, f.clr_age_ms, 2);
        os << ", \"log_used\": " << f.log_used;
        os << ", \"log_drops\": " << f.log_drops;
        os << ", \"imu_hwm\": " << f.imu_hwm;
        os << "}";

        os << ", \"sectors\": [";
        for (std::size_t s_i = 0u; s_i < f.sectors.size(); ++s_i) {
            if (s_i > 0u) os << ',';
            os << "{\"d\":"; write_num(os, f.sectors[s_i].d, 2);
            os << ",\"s\":" << static_cast<unsigned>(f.sectors[s_i].s) << '}';
        }
        os << "]";

        os << "}" << ((i + 1u < frames.size()) ? "," : "") << "\n";
    }
    os << "  ]\n";
    os << "}\n";
    return os.good();
}

void print_usage(const char* argv0) {
    std::cerr << "Usage: " << argv0
              << " --scenario <nominal_warehouse|unexpected_pillar|flow_dropout|"
                 "magnetic_and_pallet|sensor_fault_burst|sd_stall_abort|estimator_reset>"
                 " [--out <path>]\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string scenario_arg = "nominal_warehouse";
    std::string out_path{};
    ExportOverrides ov{};

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--scenario") == 0 && (i + 1) < argc) {
            scenario_arg = argv[++i];
        } else if (std::strcmp(argv[i], "--out") == 0 && (i + 1) < argc) {
            out_path = argv[++i];
        } else if (std::strcmp(argv[i], "--seed") == 0 && (i + 1) < argc) {
            ov.has_seed = true;
            ov.seed = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--duration") == 0 && (i + 1) < argc) {
            ov.has_duration = true;
            ov.duration_s = std::strtod(argv[++i], nullptr);
        } else if (std::strcmp(argv[i], "--wp") == 0 && (i + 1) < argc) {
            CustomWp wp{};
            if (!parse_wp(argv[++i], wp)) { print_usage(argv[0]); return 1; }
            if (ov.waypoints.size() < flight::MissionManager::kMaxWaypoints) {
                ov.waypoints.push_back(wp);
            }
        } else if (std::strcmp(argv[i], "--pillar") == 0 && (i + 1) < argc) {
            double x = 0.0, y = 0.0;
            if (!parse_pair(argv[++i], x, y)) { print_usage(argv[0]); return 1; }
            if (ov.pillars.size() < 6u) {
                ov.pillars.push_back(CustomPillar{static_cast<float>(x), static_cast<float>(y)});
            }
        } else if (std::strcmp(argv[i], "--no-default-pillar") == 0) {
            ov.disable_default_pillar = true;
        } else if (std::strcmp(argv[i], "--flow-drop") == 0 && (i + 1) < argc) {
            if (!parse_pair(argv[++i], ov.flow_start_s, ov.flow_end_s)) { print_usage(argv[0]); return 1; }
            ov.has_flow_drop = true;
        } else if (std::strcmp(argv[i], "--baro-spike") == 0 && (i + 1) < argc) {
            double m = 12.0;
            if (!parse_triple(argv[++i], ov.baro_start_s, ov.baro_end_s, m)) { print_usage(argv[0]); return 1; }
            ov.has_baro_spike = true;
            ov.baro_spike_m = static_cast<float>(m);
        } else if (std::strcmp(argv[i], "--sd-stall") == 0 && (i + 1) < argc) {
            if (!parse_pair(argv[++i], ov.sd_start_s, ov.sd_dur_s)) { print_usage(argv[0]); return 1; }
            ov.has_sd_stall = true;
        } else if (std::strcmp(argv[i], "--abort-at") == 0 && (i + 1) < argc) {
            ov.has_abort = true;
            ov.abort_at_s = std::strtod(argv[++i], nullptr);
        } else if (std::strcmp(argv[i], "--reset-at") == 0 && (i + 1) < argc) {
            ov.has_reset = true;
            ov.reset_at_s = std::strtod(argv[++i], nullptr);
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

    if (!out_path.empty()) {
        std::ofstream ofs(out_path);
        if (!ofs.is_open()) {
            std::cerr << "Failed to open output file: " << out_path << "\n";
            return 1;
        }
        if (!export_scenario_json(scenario_arg, ov, ofs)) {
            std::cerr << "Failed while writing JSON to: " << out_path << "\n";
            return 1;
        }
        return 0;
    }

    if (!export_scenario_json(scenario_arg, ov, std::cout)) {
        std::cerr << "Failed while writing JSON to stdout\n";
        return 1;
    }
    return 0;
}
