#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "runtime/autonomy_system.hpp"
#include "services/flight_logger.hpp"
#include "simulation/environments/warehouse.hpp"
#include "simulation/physics/quadrotor_plant.hpp"
#include "simulation/scenarios/scenario_config.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace {

using namespace uav;

constexpr domain::TimeUs kStartUs = 50'000u; // > 40 ms delayed-fusion horizon
constexpr domain::TimeUs kDtUs    = 1'250u;  // 800 Hz IMU base cadence
constexpr std::uint32_t kBuildId  = 0x20260402u;

domain::SystemConfig make_default_flight_config() noexcept {
    domain::SystemConfig cfg{};
    cfg.avoidance.vehicle_margin_m        = 0.85f;
    cfg.avoidance.conservative_decel_mps2 = 1.0f;
    cfg.avoidance.reaction_delay_s        = 0.12f;
    return cfg;
}

std::size_t build_route(const sim::ScenarioSpec& spec,
                        std::array<flight::Waypoint, flight::MissionManager::kMaxWaypoints>& route) noexcept {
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
    return route_len;
}

// Pure onboard airborne/touchdown detector derived strictly from AutonomySystem
// observables (zero dependency on QuadrotorPlant ground truth), ensuring exact
// parity between live closed-loop flight and offline deterministic replay.
void update_onboard_airborne(const runtime::AutonomySystem& sys, bool& airborne_est) noexcept {
    const auto& st  = sys.latest_state();
    const auto mode = sys.latest_mode().mode;
    if (!airborne_est) {
        if (st.h_agl_m > 0.12f &&
            mode != domain::FlightMode::Landing &&
            mode != domain::FlightMode::Disarmed &&
            mode != domain::FlightMode::FaultLatched) {
            airborne_est = true;
        }
    } else {
        const bool descending =
            (mode == domain::FlightMode::Landing) || (mode == domain::FlightMode::Degraded);
        if (descending && st.h_agl_m < 0.08f && std::fabs(st.vel_ned_mps.z) < 0.25f) {
            airborne_est = false;
        }
    }
}

domain::CameraCaptureResult deterministic_camera_fail_cb(
    const domain::CameraCaptureRequest& req,
    domain::TimeUs now_us,
    void*) noexcept {
    domain::CameraCaptureResult res{};
    res.completed_time_us = (now_us >= req.request_time_us) ? now_us : req.request_time_us;
    res.capture_id        = req.capture_id;
    res.target_id         = req.target_id;
    res.bytes_written     = 0u;
    res.outcome           = domain::CaptureOutcome::CameraTimeout;
    return res;
}

void apply_step_commands(runtime::AutonomySystem& sys,
                         domain::TimeUs now_us,
                         domain::TimeUs start_us,
                         bool& airborne_est) noexcept {
    const domain::TimeUs elapsed_us = (now_us >= start_us) ? (now_us - start_us) : 0u;
    update_onboard_airborne(sys, airborne_est);
    const bool mission_done = sys.mission_completed();
    const bool arm_cmd      = (!mission_done) && (elapsed_us >= 100'000u);
    const bool start_cmd    = (!mission_done) && (elapsed_us >= 200'000u);
    sys.set_operator_commands(arm_cmd, start_cmd, false);
    sys.set_environment_flags(airborne_est, !airborne_est, false, false, false, false);
}

struct LiveRecordSummary {
    bool ok{false};
    std::uint64_t flight_records{0u};
    std::uint64_t flight_bytes{0u};
    std::uint64_t gt_records{0u};
    std::uint64_t gt_bytes{0u};
    domain::TimeUs duration_us{0u};
    domain::FlightMode final_mode{domain::FlightMode::Initializing};
    bool route_complete{false};
    bool collided{false};
    std::uint32_t deadline_misses{0u};
};

LiveRecordSummary run_live_and_record(const sim::ScenarioSpec& spec,
                                      const std::string& flight_log_path,
                                      const std::string& gt_log_path) {
    LiveRecordSummary sum{};
    sum.duration_us = spec.duration_us;

    // Ensure output directories exist
    const auto fl_parent = std::filesystem::path(flight_log_path).parent_path();
    if (!fl_parent.empty()) {
        std::filesystem::create_directories(fl_parent);
    }
    const auto gt_parent = std::filesystem::path(gt_log_path).parent_path();
    if (!gt_parent.empty()) {
        std::filesystem::create_directories(gt_parent);
    }

    const sim::WarehouseEnvironment env =
        sim::WarehouseEnvironment::make_default_warehouse(spec.include_unexpected_pillar);

    sim::QuadrotorPlant plant{};
    const domain::Vec3f launch_pos{0.0f, 0.0f, 0.0f};
    const float launch_yaw = 0.0f;
    plant.reset(launch_pos, launch_yaw);

    sim::SyntheticSensorSuite sensors(spec.sensor_cfg);

    std::array<flight::Waypoint, flight::MissionManager::kMaxWaypoints> route{};
    const std::size_t route_len = build_route(spec, route);
    const domain::SystemConfig cfg = make_default_flight_config();

    runtime::AutonomySystem sys{};
    sys.initialize(cfg, route.data(), route_len, launch_pos, launch_yaw, kStartUs);
    if (spec.sensor_cfg.camera_fail) {
        sys.set_camera_handler(&deterministic_camera_fail_cb, nullptr);
    }

    services::LogFileHeader fl_hdr{};
    fl_hdr.flags         = services::kFlagFlightLog;
    fl_hdr.config_hash   = services::hash_config(cfg);
    fl_hdr.prng_seed     = spec.seed;
    fl_hdr.build_id      = kBuildId;
    fl_hdr.start_time_us = kStartUs;

    services::LogFileHeader gt_hdr = fl_hdr;
    gt_hdr.flags                   = services::kFlagGroundTruth;

    services::BinaryLogWriter fl_writer{};
    services::BinaryLogWriter gt_writer{};
    if (!fl_writer.open(flight_log_path.c_str(), fl_hdr)) {
        std::cerr << "ERROR: Failed to open flight log for writing: " << flight_log_path << "\n";
        return sum;
    }
    if (!gt_writer.open(gt_log_path.c_str(), gt_hdr)) {
        std::cerr << "ERROR: Failed to open ground-truth log for writing: " << gt_log_path << "\n";
        return sum;
    }

    bool airborne_est       = false;
    bool ever_collided      = false;
    bool has_mode           = false;
    domain::FlightMode prev_mode = domain::FlightMode::Initializing;
    std::uint32_t prev_mode_epoch = 0u;
    std::uint32_t prev_state_seq  = sys.latest_state().header.sequence;
    std::uint32_t prev_ctrl_seq   = sys.latest_control().header.sequence;
    std::uint32_t prev_mag_rej    = 0u;
    std::uint32_t prev_terr_step  = 0u;
    std::uint32_t prev_detours    = 0u;
    domain::Reject prev_reject    = domain::Reject::None;
    bool prev_abort_latched       = false;

    const std::uint64_t total_steps = spec.duration_us / kDtUs;
    for (std::uint64_t step = 0u; step <= total_steps; ++step) {
        const domain::TimeUs elapsed_us = step * kDtUs;
        const domain::TimeUs now_us     = kStartUs + elapsed_us;

        // 1. Advance closed-loop physics plant
        const float dt_s = (step == 0u) ? 0.0f : (static_cast<float>(kDtUs) * 1e-6f);
        plant.step(sys.latest_control(), dt_s, env, now_us);
        const sim::GroundTruthState& gt = plant.truth();
        if (gt.collided) {
            ever_collided = true;
        }

        // 2. Apply pure onboard commands and status flags
        apply_step_commands(sys, now_us, kStartUs, airborne_est);

        // 3. Produce synthetic sensors, feed AutonomySystem, and log every consumed input
        domain::ImuRawSample imu_raw{};
        if (sensors.sample_imu(gt, imu_raw)) {
            imu_raw.status_flags =
                (imu_raw.status_flags == static_cast<std::uint16_t>(domain::kValid))
                    ? 0u
                    : imu_raw.status_flags;
            if (sys.push_imu_raw(imu_raw)) {
                (void)fl_writer.write_imu_input(imu_raw, now_us);
            }
        }

        if ((step % 8u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_optical_flow(gt, now_us, aid)) {
                if (sys.push_aiding_raw(aid)) {
                    (void)fl_writer.write_aiding_input(aid, now_us);
                }
            }
            if (sensors.produce_downward_tof(gt, env, now_us, aid)) {
                if (sys.push_aiding_raw(aid)) {
                    (void)fl_writer.write_aiding_input(aid, now_us);
                }
            }
            domain::RangeObservation mz{};
            if (sensors.produce_multizone_tof(gt, env, now_us, mz)) {
                if (sys.push_range_raw(mz, now_us)) {
                    (void)fl_writer.write_range_input(mz, now_us);
                }
            }
            std::array<domain::RangeObservation, 3> dirs{};
            if (sensors.produce_directional_tofs(gt, env, now_us, dirs)) {
                for (const auto& d : dirs) {
                    if (sys.push_range_raw(d, now_us)) {
                        (void)fl_writer.write_range_input(d, now_us);
                    }
                }
            }
        }

        if ((step % 32u) == 0u) {
            domain::AidingSample aid{};
            if (sensors.produce_barometer(gt, now_us, aid)) {
                if (sys.push_aiding_raw(aid)) {
                    (void)fl_writer.write_aiding_input(aid, now_us);
                }
            }
            if (sensors.produce_magnetometer(gt, env, now_us, aid)) {
                if (sys.push_aiding_raw(aid)) {
                    (void)fl_writer.write_aiding_input(aid, now_us);
                }
            }
        }

        // 4. Execute deterministic virtual-time scheduler through now_us
        const std::uint32_t n_exec = sys.step_until(now_us);

        // 5. Log task execution trace records generated during this tick
        const std::size_t tc = sys.scheduler().trace_count();
        const std::size_t to_emit = std::min<std::size_t>(n_exec, tc);
        for (std::size_t i = tc - to_emit; i < tc; ++i) {
            const auto& tr = sys.scheduler().trace_at(i);
            (void)fl_writer.write_task_exec(
                services::TaskExecLogRecord::from_trace(tr), now_us);
        }

        // 6. Log StateEstimate & ControlOutput on every Fast task update (400 Hz)
        const auto& st = sys.latest_state();
        if (st.header.sequence != prev_state_seq) {
            prev_state_seq = st.header.sequence;
            (void)fl_writer.write_state_estimate(
                services::StateEstimateRecord::from_vehicle_state(st), now_us);

            // Log ground truth at matching 400 Hz cadence ONLY to the separate GT file
            services::GroundTruthRecord gtr{};
            gtr.timestamp_us   = gt.time_us;
            gtr.pos_ned_m[0]   = gt.pos_ned.x;
            gtr.pos_ned_m[1]   = gt.pos_ned.y;
            gtr.pos_ned_m[2]   = gt.pos_ned.z;
            gtr.vel_ned_mps[0] = gt.vel_ned.x;
            gtr.vel_ned_mps[1] = gt.vel_ned.y;
            gtr.vel_ned_mps[2] = gt.vel_ned.z;
            gtr.roll_rad       = gt.roll;
            gtr.pitch_rad      = gt.pitch;
            gtr.yaw_rad        = gt.yaw;
            gtr.agl_m          = gt.true_agl_m;
            gtr.collided       = gt.collided ? 1u : 0u;
            (void)gt_writer.write_ground_truth(gtr, now_us);
        }

        const auto& ctrl = sys.latest_control();
        if (ctrl.header.sequence != prev_ctrl_seq) {
            prev_ctrl_seq = ctrl.header.sequence;
            (void)fl_writer.write_control_output(
                services::ControlOutputRecord::from_control_status(ctrl), now_us);
        }

        // 7. Log discrete ModeTransition records on every mode / epoch change
        const auto& md = sys.latest_mode();
        if ((md.header.validity_flags & domain::kValid) != 0u &&
            (!has_mode || md.mode != prev_mode || md.mode_epoch != prev_mode_epoch)) {
            has_mode        = true;
            prev_mode       = md.mode;
            prev_mode_epoch = md.mode_epoch;
            (void)fl_writer.write_mode_transition(
                services::ModeTransitionRecord::from_mode_directive(md), now_us);
            if (md.fault_code != 0u) {
                (void)fl_writer.write_fault_event(
                    services::FaultEventRecord{
                        now_us, domain::SourceId::M08Supervisor, 2u, 801u, md.fault_code},
                    now_us);
            }
        }

        // 8. Log sparse FaultEvent / diagnostic events on state changes
        if (sys.estimator().mag_rejections() != prev_mag_rej) {
            prev_mag_rej = sys.estimator().mag_rejections();
            (void)fl_writer.write_fault_event(
                services::FaultEventRecord{
                    now_us, domain::SourceId::M02Estimator, 1u, 201u, prev_mag_rej},
                now_us);
        }
        if (sys.estimator().terrain_step_events() != prev_terr_step) {
            prev_terr_step = sys.estimator().terrain_step_events();
            (void)fl_writer.write_fault_event(
                services::FaultEventRecord{
                    now_us, domain::SourceId::M02Estimator, 0u, 202u, prev_terr_step},
                now_us);
        }
        if (sys.avoidance_detours() != prev_detours) {
            prev_detours = sys.avoidance_detours();
            (void)fl_writer.write_fault_event(
                services::FaultEventRecord{
                    now_us, domain::SourceId::M05Avoidance, 1u, 501u, prev_detours},
                now_us);
        }
        if (ctrl.last_reject != prev_reject) {
            prev_reject = ctrl.last_reject;
            if (prev_reject != domain::Reject::None && ctrl.armed_output_active != 0u) {
                (void)fl_writer.write_fault_event(
                    services::FaultEventRecord{
                        now_us, domain::SourceId::M07Stabilizer, 2u, 701u,
                        static_cast<std::uint32_t>(prev_reject)},
                    now_us);
            }
        }
        if (sys.abort_latch().is_latched() && !prev_abort_latched) {
            prev_abort_latched = true;
            (void)fl_writer.write_fault_event(
                services::FaultEventRecord{
                    now_us, domain::SourceId::Telemetry, 3u, 100u, sys.abort_latch().reason()},
                now_us);
        }

        // 9. Log CommDiag at 10 Hz (every 100 ms)
        if ((step % 80u) == 0u) {
            services::CommDiagRecord cd{};
            cd.timestamp_us   = now_us;
            cd.imu_drops      = sys.imu_fifo().dropped();
            cd.log_drops      = sys.fast_log_ring().dropped_records();
            cd.log_hwm        = sys.fast_log_ring().high_watermark();
            cd.max_clr_age_us = sys.max_inspection_clearance_age_us();
            (void)fl_writer.write_comm_diag(cd, now_us);
        }
    }

    fl_writer.close();
    gt_writer.close();

    sum.ok              = true;
    sum.flight_records  = fl_writer.records_written();
    sum.flight_bytes    = fl_writer.bytes_written();
    sum.gt_records      = gt_writer.records_written();
    sum.gt_bytes        = gt_writer.bytes_written();
    sum.final_mode      = sys.latest_mode().mode;
    sum.route_complete  = sys.mission_completed();
    sum.collided        = ever_collided;
    sum.deadline_misses = sys.scheduler().total_deadline_misses();
    return sum;
}

struct ReplayVerificationReport {
    bool open_ok{false};
    bool decode_ok{false};
    std::uint64_t total_records{0u};
    std::uint64_t total_bytes{0u};
    std::uint64_t crc_errors{0u};
    std::uint64_t sequence_gaps{0u};
    std::array<std::uint64_t, 11u> counts_by_type{};
    std::uint64_t state_comparisons{0u};
    std::uint64_t control_comparisons{0u};
    std::uint64_t mode_comparisons{0u};
    bool discrete_mode_exact_match{false};
    double max_pos_diff_m{0.0};
    double max_vel_diff_mps{0.0};
    double max_quat_diff{0.0};
    double max_motor_diff{0.0};
    std::uint64_t discrete_control_mismatches{0u};
    std::uint64_t discrete_state_mismatches{0u};
    double avg_bandwidth_kbps{0.0};
    domain::TimeUs span_us{0u};
    std::vector<services::ModeTransitionRecord> recorded_modes{};
    std::vector<services::ModeTransitionRecord> replayed_modes{};
};

// Pure offline replay: NO QuadrotorPlant and NO SyntheticSensorSuite!
ReplayVerificationReport verify_offline_replay(const sim::ScenarioSpec& spec,
                                               const std::string& flight_log_path) {
    ReplayVerificationReport rep{};

    services::BinaryLogReader reader{};
    services::LogFileHeader hdr{};
    services::DecodeStatus open_st = services::DecodeStatus::Ok;
    if (!reader.open(flight_log_path.c_str(), hdr, &open_st)) {
        std::cerr << "ERROR: BinaryLogReader failed to open " << flight_log_path
                  << " (" << services::decode_status_name(open_st) << ")\n";
        return rep;
    }
    rep.open_ok = true;

    std::array<flight::Waypoint, flight::MissionManager::kMaxWaypoints> route{};
    const std::size_t route_len    = build_route(spec, route);
    const domain::SystemConfig cfg = make_default_flight_config();

    // Brand-new AutonomySystem instance with zero physics plant or sensor suite
    runtime::AutonomySystem replay_sys{};
    replay_sys.initialize(cfg, route.data(), route_len, {0.0f, 0.0f, 0.0f}, 0.0f, hdr.start_time_us);
    if (spec.sensor_cfg.camera_fail) {
        replay_sys.set_camera_handler(&deterministic_camera_fail_cb, nullptr);
    }

    bool airborne_est       = false;
    bool replay_has_mode    = false;
    domain::FlightMode replay_prev_mode = domain::FlightMode::Initializing;
    std::uint32_t replay_prev_epoch     = 0u;

    auto execute_replay_tick = [&](domain::TimeUs tick_us) noexcept {
        apply_step_commands(replay_sys, tick_us, hdr.start_time_us, airborne_est);
        (void)replay_sys.step_until(tick_us);

        const auto& md = replay_sys.latest_mode();
        if ((md.header.validity_flags & domain::kValid) != 0u &&
            (!replay_has_mode || md.mode != replay_prev_mode || md.mode_epoch != replay_prev_epoch)) {
            replay_has_mode   = true;
            replay_prev_mode  = md.mode;
            replay_prev_epoch = md.mode_epoch;
            rep.replayed_modes.push_back(services::ModeTransitionRecord::from_mode_directive(md));
        }
    };

    domain::TimeUs cur_step_us   = hdr.start_time_us;
    bool cur_step_executed       = false;
    domain::TimeUs first_ts_us   = 0u;
    domain::TimeUs last_ts_us    = 0u;
    bool has_ts                  = false;
    bool all_modes_matched       = true;

    std::array<std::uint8_t, services::kMaxPayloadBytes> payload{};
    services::FrameHeader fhdr{};

    while (true) {
        const services::DecodeStatus st = reader.read_next(fhdr, payload.data(), payload.size());
        if (st == services::DecodeStatus::EndOfFile) {
            rep.decode_ok = true;
            break;
        }
        if (st != services::DecodeStatus::Ok) {
            std::cerr << "ERROR: Decode failure at record " << reader.records_read()
                      << ": " << services::decode_status_name(st) << "\n";
            rep.decode_ok = false;
            break;
        }

        const std::size_t tidx = static_cast<std::size_t>(fhdr.record_type);
        if (tidx < rep.counts_by_type.size()) {
            ++rep.counts_by_type[tidx];
        }

        if (!has_ts) {
            first_ts_us = fhdr.timestamp_us;
            has_ts      = true;
        }
        if (fhdr.timestamp_us > last_ts_us) {
            last_ts_us = fhdr.timestamp_us;
        }

        // Advance replay timeline cleanly up to fhdr.timestamp_us in 1250 us steps
        if (fhdr.timestamp_us > cur_step_us) {
            if (!cur_step_executed) {
                execute_replay_tick(cur_step_us);
            }
            cur_step_us += kDtUs;
            while (cur_step_us < fhdr.timestamp_us) {
                execute_replay_tick(cur_step_us);
                cur_step_us += kDtUs;
            }
            cur_step_us       = fhdr.timestamp_us;
            cur_step_executed = false;
        }

        switch (fhdr.record_type) {
            case services::LogRecordType::ImuInput: {
                domain::ImuRawSample imu{};
                if (services::decode_imu_input(payload.data(), fhdr.payload_len, imu) ==
                    services::DecodeStatus::Ok) {
                    (void)replay_sys.push_imu_raw(imu);
                }
                break;
            }
            case services::LogRecordType::AidingInput: {
                domain::AidingSample aid{};
                if (services::decode_aiding_input(payload.data(), fhdr.payload_len, aid) ==
                    services::DecodeStatus::Ok) {
                    (void)replay_sys.push_aiding_raw(aid);
                }
                break;
            }
            case services::LogRecordType::RangeInput: {
                domain::RangeObservation rng{};
                if (services::decode_range_input(payload.data(), fhdr.payload_len, rng) ==
                    services::DecodeStatus::Ok) {
                    (void)replay_sys.push_range_raw(rng, fhdr.timestamp_us);
                }
                break;
            }
            case services::LogRecordType::StateEstimate: {
                if (!cur_step_executed) {
                    execute_replay_tick(cur_step_us);
                    cur_step_executed = true;
                }
                services::StateEstimateRecord rec{};
                if (services::decode_state_estimate(payload.data(), fhdr.payload_len, rec) ==
                    services::DecodeStatus::Ok) {
                    const auto& rs = replay_sys.latest_state();
                    const double dx = static_cast<double>(rs.pos_ned_m.x) - static_cast<double>(rec.pos_ned_m[0]);
                    const double dy = static_cast<double>(rs.pos_ned_m.y) - static_cast<double>(rec.pos_ned_m[1]);
                    const double dz = static_cast<double>(rs.pos_ned_m.z) - static_cast<double>(rec.pos_ned_m[2]);
                    const double p_err = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (p_err > rep.max_pos_diff_m) rep.max_pos_diff_m = p_err;

                    const double dvx = static_cast<double>(rs.vel_ned_mps.x) - static_cast<double>(rec.vel_ned_mps[0]);
                    const double dvy = static_cast<double>(rs.vel_ned_mps.y) - static_cast<double>(rec.vel_ned_mps[1]);
                    const double dvz = static_cast<double>(rs.vel_ned_mps.z) - static_cast<double>(rec.vel_ned_mps[2]);
                    const double v_err = std::sqrt(dvx * dvx + dvy * dvy + dvz * dvz);
                    if (v_err > rep.max_vel_diff_mps) rep.max_vel_diff_mps = v_err;

                    const double qw = std::fabs(static_cast<double>(rs.att_body_to_ned.w) - static_cast<double>(rec.quat[0]));
                    const double qx = std::fabs(static_cast<double>(rs.att_body_to_ned.x) - static_cast<double>(rec.quat[1]));
                    const double qy = std::fabs(static_cast<double>(rs.att_body_to_ned.y) - static_cast<double>(rec.quat[2]));
                    const double qz = std::fabs(static_cast<double>(rs.att_body_to_ned.z) - static_cast<double>(rec.quat[3]));
                    const double q_err = std::max({qw, qx, qy, qz});
                    if (q_err > rep.max_quat_diff) rep.max_quat_diff = q_err;

                    if (rs.capabilities != rec.capabilities ||
                        rs.state_reset_epoch != rec.state_reset_epoch) {
                        ++rep.discrete_state_mismatches;
                    }
                    ++rep.state_comparisons;
                }
                break;
            }
            case services::LogRecordType::ControlOutput: {
                if (!cur_step_executed) {
                    execute_replay_tick(cur_step_us);
                    cur_step_executed = true;
                }
                services::ControlOutputRecord rec{};
                if (services::decode_control_output(payload.data(), fhdr.payload_len, rec) ==
                    services::DecodeStatus::Ok) {
                    const auto& rc = replay_sys.latest_control();
                    for (int m = 0; m < 4; ++m) {
                        const double md = std::fabs(
                            static_cast<double>(rc.motor_cmd[m]) - static_cast<double>(rec.motor_cmd[m]));
                        if (md > rep.max_motor_diff) rep.max_motor_diff = md;
                    }
                    if (rc.saturated_axes != rec.saturated_axes ||
                        rc.last_reject != rec.last_reject ||
                        rc.fallback_active != rec.fallback_active ||
                        rc.armed_output_active != rec.armed_output_active) {
                        ++rep.discrete_control_mismatches;
                    }
                    ++rep.control_comparisons;
                }
                break;
            }
            case services::LogRecordType::ModeTransition: {
                if (!cur_step_executed) {
                    execute_replay_tick(cur_step_us);
                    cur_step_executed = true;
                }
                services::ModeTransitionRecord rec{};
                if (services::decode_mode_transition(payload.data(), fhdr.payload_len, rec) ==
                    services::DecodeStatus::Ok) {
                    rep.recorded_modes.push_back(rec);
                    const auto& rm = replay_sys.latest_mode();
                    if (rm.mode != rec.mode ||
                        rm.mode_epoch != rec.mode_epoch ||
                        rm.armed_permitted != rec.armed_permitted ||
                        rm.mission_permitted != rec.mission_permitted ||
                        rm.fault_code != rec.fault_code) {
                        all_modes_matched = false;
                    }
                    ++rep.mode_comparisons;
                }
                break;
            }
            case services::LogRecordType::TaskExecRecord:
            case services::LogRecordType::FaultEvent:
            case services::LogRecordType::CommDiag: {
                if (!cur_step_executed) {
                    execute_replay_tick(cur_step_us);
                    cur_step_executed = true;
                }
                break;
            }
            case services::LogRecordType::GroundTruth:
                // Ground truth must never appear in the onboard flight log.
                all_modes_matched = false;
                break;
        }
    }

    reader.close();

    // Verify full discrete mode-transition sequence equality (count + every field)
    bool seq_match = all_modes_matched &&
                     (rep.recorded_modes.size() == rep.replayed_modes.size()) &&
                     (!rep.recorded_modes.empty());
    if (seq_match) {
        for (std::size_t i = 0u; i < rep.recorded_modes.size(); ++i) {
            const auto& a = rep.recorded_modes[i];
            const auto& b = rep.replayed_modes[i];
            if (a.timestamp_us != b.timestamp_us ||
                a.mode != b.mode ||
                a.mode_epoch != b.mode_epoch ||
                a.armed_permitted != b.armed_permitted ||
                a.mission_permitted != b.mission_permitted ||
                a.fault_code != b.fault_code) {
                seq_match = false;
                break;
            }
        }
    }

    rep.total_records             = reader.records_read();
    rep.total_bytes               = reader.bytes_read();
    rep.crc_errors                = reader.crc_errors();
    rep.sequence_gaps             = reader.sequence_gaps();
    rep.discrete_mode_exact_match = seq_match;
    rep.span_us                   = (has_ts && last_ts_us > first_ts_us) ? (last_ts_us - first_ts_us) : 0u;
    if (rep.span_us > 0u) {
        const double dur_s     = static_cast<double>(rep.span_us) * 1e-6;
        rep.avg_bandwidth_kbps = (static_cast<double>(rep.total_bytes) / 1000.0) / dur_s;
    }
    return rep;
}

void print_usage(const char* argv0) {
    std::cerr << "Usage: " << argv0
              << " [--scenario nominal_warehouse|unexpected_pillar|flow_dropout|"
                 "magnetic_and_pallet|sensor_fault_burst]"
                 " [--flight-log <path>] [--ground-truth <path>]\n";
}

} // namespace

int main(int argc, char** argv) {
    std::string scenario_name   = "nominal_warehouse";
    std::string flight_log_path = "results/m4_flight_log.bin";
    std::string gt_log_path     = "results/m4_ground_truth.bin";

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--scenario") == 0 && (i + 1) < argc) {
            scenario_name = argv[++i];
        } else if (std::strcmp(argv[i], "--flight-log") == 0 && (i + 1) < argc) {
            flight_log_path = argv[++i];
        } else if (std::strcmp(argv[i], "--ground-truth") == 0 && (i + 1) < argc) {
            gt_log_path = argv[++i];
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            print_usage(argv[0]);
            return 0;
        } else {
            print_usage(argv[0]);
            return 1;
        }
    }

    const sim::ScenarioSpec spec = sim::make_scenario(scenario_name.c_str());

    std::cout << "====================================================================\n";
    std::cout << "  Phase 12: Structured Binary Flight Logging & Deterministic Replay\n";
    std::cout << "====================================================================\n";
    std::cout << "Scenario         : " << spec.name << " (seed=" << spec.seed << ")\n";
    std::cout << "Flight log file  : " << flight_log_path << "\n";
    std::cout << "Ground truth file: " << gt_log_path << "\n\n";

    // Stage 1: Closed-loop live flight recording
    const LiveRecordSummary live = run_live_and_record(spec, flight_log_path, gt_log_path);
    if (!live.ok) {
        return 1;
    }

    // Stage 2: Offline deterministic replay into brand-new AutonomySystem
    const ReplayVerificationReport rep = verify_offline_replay(spec, flight_log_path);

    std::cout << "[Live Closed-Loop Recording]\n";
    std::cout << "  Final mode             : " << domain::flight_mode_name(live.final_mode) << "\n";
    std::cout << "  Route completed        : " << (live.route_complete ? "YES" : "NO") << "\n";
    std::cout << "  Collided               : " << (live.collided ? "YES" : "NO") << "\n";
    std::cout << "  Deadline misses        : " << live.deadline_misses << "\n";
    std::cout << "  Flight log written     : " << live.flight_records << " records ("
              << live.flight_bytes << " bytes)\n";
    std::cout << "  Ground truth written   : " << live.gt_records << " records ("
              << live.gt_bytes << " bytes, separate file)\n\n";

    std::cout << "[Deterministic Offline Replay Verification (No Plant / No Synthetic Sensors)]\n";
    std::cout << "  Total records decoded  : " << rep.total_records << "\n";
    std::cout << "  CRC32 errors           : " << rep.crc_errors << "\n";
    std::cout << "  Sequence gaps          : " << rep.sequence_gaps << "\n";
    std::cout << "  Discrete mode match    : " << (rep.discrete_mode_exact_match ? "YES" : "NO")
              << " (" << rep.recorded_modes.size() << " transitions)\n";
    std::cout << "  State comparisons      : " << rep.state_comparisons
              << " (discrete mismatches=" << rep.discrete_state_mismatches << ")\n";
    std::cout << "  Control comparisons    : " << rep.control_comparisons
              << " (discrete mismatches=" << rep.discrete_control_mismatches << ")\n";
    std::cout << std::scientific << std::setprecision(3);
    std::cout << "  Max pos divergence     : " << rep.max_pos_diff_m << " m\n";
    std::cout << "  Max vel divergence     : " << rep.max_vel_diff_mps << " m/s\n";
    std::cout << "  Max quat divergence    : " << rep.max_quat_diff << "\n";
    std::cout << "  Max motor divergence   : " << rep.max_motor_diff << "\n";
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  Avg logging bandwidth  : " << rep.avg_bandwidth_kbps << " kB/s\n\n";

    std::cout << "[Mode Transition Timeline]\n";
    for (const auto& m : rep.recorded_modes) {
        const double t_s = static_cast<double>(m.timestamp_us - kStartUs) * 1e-6;
        std::cout << "  t=" << std::setw(7) << std::fixed << std::setprecision(3) << t_s
                  << " s  epoch=" << std::setw(2) << m.mode_epoch
                  << "  mode=" << std::left << std::setw(14) << domain::flight_mode_name(m.mode)
                  << std::right << "  armed=" << static_cast<unsigned>(m.armed_permitted)
                  << "  mission=" << static_cast<unsigned>(m.mission_permitted)
                  << "  fault=" << static_cast<unsigned>(m.fault_code) << "\n";
    }

    std::cout << "\n[Per-Stream Record Counts]\n";
    for (std::uint16_t t = 1u; t <= 10u; ++t) {
        const auto rt = static_cast<services::LogRecordType>(t);
        if (rep.counts_by_type[t] > 0u) {
            std::cout << "  " << std::left << std::setw(16) << services::record_type_name(rt)
                      << std::right << std::setw(8) << rep.counts_by_type[t] << "\n";
        }
    }

    const bool passed = rep.open_ok &&
                        rep.decode_ok &&
                        (rep.crc_errors == 0u) &&
                        (rep.sequence_gaps == 0u) &&
                        rep.discrete_mode_exact_match &&
                        (rep.discrete_state_mismatches == 0u) &&
                        (rep.discrete_control_mismatches == 0u) &&
                        (rep.state_comparisons > 0u) &&
                        (rep.control_comparisons > 0u) &&
                        (rep.max_pos_diff_m < 1e-4) &&
                        (rep.max_vel_diff_mps < 1e-4) &&
                        (rep.max_motor_diff < 1e-4);

    std::cout << "\nREPLAY VERIFICATION RESULT: " << (passed ? "PASS" : "FAIL") << "\n";
    return passed ? 0 : 1;
}
