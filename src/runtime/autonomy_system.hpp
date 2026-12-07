#pragma once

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
#include "platform/virtual_clock.hpp"
#include "runtime/channels.hpp"
#include "runtime/virtual_scheduler.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace uav::runtime {

// ---------------------------------------------------------------------------
// Phase 7: Integrated 8-Module Autonomy Runtime Composition
//
// Composes M01..M08 strictly through explicit typed zero-allocation channels
// (StaticFifo, SeqlockSnapshot, UrgentAbortLatch, FramedSpscByteRing,
// AttitudeHistoryRing, FixedBufferPool) scheduled on the verified v2.0 7-task
// phased release grid (VirtualScheduler<4096>).
//
// Portable C++17 core: zero simulation includes, zero <iostream>/<thread>,
// zero heap allocation, compiles cleanly under -fno-exceptions -fno-rtti for
// both Linux x86_64 and ARM Cortex-M7 (STM32H753).
// ---------------------------------------------------------------------------

using CameraHandlerFn = domain::CameraCaptureResult (*)(
    const domain::CameraCaptureRequest& req,
    domain::TimeUs now_us,
    void* user_data) noexcept;

// Compact fixed-size binary log record emitted by Fast task into FramedSpscByteRing.
struct FastLogPayload {
    domain::TimeUs timestamp_us{0u};
    domain::Vec3f pos_ned_m{};
    domain::Vec3f vel_ned_mps{};
    float motor_cmd[4]{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint32_t state_reset_epoch{0u};
    std::uint32_t mode_epoch{0u};
    std::uint8_t mode{0u};
    std::uint8_t last_reject{0u};
    std::uint8_t fallback_active{0u};
    std::uint8_t armed_output_active{0u};
};
static_assert(std::is_trivially_copyable_v<FastLogPayload>);
static_assert(sizeof(FastLogPayload) <= 64u, "FastLogPayload exceeds 64 B ceiling");

struct OperatorAbortCmd {
    std::uint32_t reason{0u};
    domain::TimeUs injected_us{0u};
};
static_assert(std::is_trivially_copyable_v<OperatorAbortCmd>);

class AutonomySystem {
public:
    static constexpr std::size_t kTraceCapacity         = 4096u;
    static constexpr std::size_t kLogRingBytes          = 65536u;
    static constexpr std::size_t kCameraChunkBytes      = 16384u;
    static constexpr std::size_t kCameraChunkCount      = 4u;
    static constexpr std::size_t kRangeSensorCount      = 4u;
    static constexpr std::uint32_t kMaxImuDrainPerFast  = 4u;
    static constexpr std::uint32_t kMaxAidingDrainSens  = 16u;
    static constexpr std::uint32_t kMaxLogDrainPerTick  = 64u;
    static constexpr domain::TimeUs kSectorFreshCapUs   = 35'000u;

    explicit AutonomySystem(HostClockNsFn host_clock_ns = nullptr) noexcept
        : scheduler_(clock_, host_clock_ns) {
        bind_callbacks();
    }

    AutonomySystem(const AutonomySystem&) = delete;
    AutonomySystem& operator=(const AutonomySystem&) = delete;

    void initialize(const domain::SystemConfig& cfg,
                    const flight::Waypoint* route,
                    std::size_t route_len,
                    const domain::Vec3f& launch_pos_ned,
                    float launch_yaw_rad,
                    domain::TimeUs start_us) noexcept {
        cfg_     = cfg;
        cfg_err_ = domain::validate_config(cfg);

        // Reset all 8 core modules with validated configuration
        imu_cond_.reset();
        aiding_cond_.reset();

        estimator_ = autonomy::DelayedHorizonEstimator(cfg.estimator);
        estimator_.initialize(launch_pos_ned, launch_yaw_rad, start_us);

        mission_.reset();
        if (route != nullptr && route_len > 0u) {
            (void)mission_.load_route(route, route_len, cfg.mission);
        }

        const domain::TimeUs sector_max_age =
            std::min(cfg.avoidance.clearance_max_age_us, kSectorFreshCapUs);
        perception_ = autonomy::ClearancePerception(sector_max_age);
        avoidance_  = autonomy::LocalAvoidance(cfg.avoidance);
        tracker_.reset();
        stabilizer_.reset();
        supervisor_ = flight::MissionSupervisor(cfg.supervisor);

        // Reset all typed IPC channels
        imu_fifo_.reset_for_wrap_test(0u);
        aiding_rx_fifo_.reset_for_wrap_test(0u);
        flow_fifo_.reset_for_wrap_test(0u);
        down_tof_fifo_.reset_for_wrap_test(0u);
        baro_fifo_.reset_for_wrap_test(0u);
        mag_fifo_.reset_for_wrap_test(0u);
        abort_cmd_fifo_.reset_for_wrap_test(0u);
        cam_req_fifo_.reset_for_wrap_test(0u);
        cam_res_fifo_.reset_for_wrap_test(0u);
        diag_fifo_.reset_for_wrap_test(0u);

        abort_latch_.clear_when_disarmed();
        fast_log_ring_.reset_for_wrap_test(0u);
        att_history_ = AttitudeHistoryRing<16>{};
        camera_pool_ = FixedBufferPool<kCameraChunkBytes, kCameraChunkCount>{};

        // Reset snapshots and cached observables
        latest_state_     = estimator_.state();
        latest_control_   = domain::ControlStatus{};
        latest_mode_      = domain::ModeDirective{};
        latest_nominal_   = domain::NominalReference{};
        latest_local_     = domain::LocalReference{};
        latest_clearance_ = domain::ClearanceModel{};
        latest_guidance_  = domain::GuidanceBundle{};

        state_snap_.publish(latest_state_);
        control_snap_.publish(latest_control_);
        mode_snap_.publish(latest_mode_);
        nominal_snap_.publish(latest_nominal_);
        local_snap_.publish(latest_local_);
        clearance_snap_.publish(latest_clearance_);
        guidance_snap_.publish(latest_guidance_);
        for (std::size_t i = 0u; i < kRangeSensorCount; ++i) {
            range_snaps_[i].publish(domain::RangeObservation{});
        }

        att_history_.push(AttitudeStamp{
            start_us,
            latest_state_.att_body_to_ned,
            domain::wrap_pi(launch_yaw_rad)
        });

        // Reset external inputs, flags, and telemetry/observability counters
        op_arm_                     = false;
        op_start_                   = false;
        op_land_                    = false;
        airborne_                   = (launch_pos_ned.z < -0.05f);
        touchdown_                  = !airborne_;
        battery_warn_               = false;
        battery_crit_               = false;
        link_lost_                  = false;
        sd_stalled_                 = false;

        fast_tick_count_            = 0u;
        inspection_gate_rejections_ = 0u;
        avoidance_detours_          = 0u;
        stale_cycles_after_reset_   = 0u;
        reset_mismatch_rejections_  = 0u;
        abort_to_latch_latency_us_  = 0u;
        log_records_drained_        = 0u;
        next_capture_id_            = 0u;
        capture_in_flight_          = false;

        // Load verified v2.0 7-task phased release schedule and reset virtual clock
        scheduler_.load_schedule(make_v2_default_schedule());
        bind_callbacks();
        scheduler_.reset(start_us);
    }

    // -----------------------------------------------------------------------
    // External Sensor / Operator / Hardware-Port Ingestion Hooks
    // -----------------------------------------------------------------------

    bool push_imu_raw(const domain::ImuRawSample& raw) noexcept {
        return imu_fifo_.try_push(raw);
    }

    bool push_aiding_raw(const domain::AidingSample& s) noexcept {
        return aiding_rx_fifo_.try_push(s);
    }

    bool push_range_raw(const domain::RangeObservation& r,
                        domain::TimeUs now_us) noexcept {
        if (r.sensor_index >= kRangeSensorCount) {
            return false;
        }
        if (!aiding_cond_.validate_range(r, now_us)) {
            return false;
        }
        range_snaps_[r.sensor_index].publish(r);
        return true;
    }

    void set_operator_commands(bool arm, bool start, bool land) noexcept {
        op_arm_   = arm;
        op_start_ = start;
        op_land_  = land;
    }

    // Queues operator abort for P2 Telemetry task (100 Hz, +5.0 ms) so abort
    // latching is decoupled from P1 Storage/Payload SD stalls (Audit F-03).
    void inject_operator_abort(std::uint32_t reason,
                               domain::TimeUs injected_us) noexcept {
        (void)abort_cmd_fifo_.try_push(OperatorAbortCmd{reason, injected_us});
    }

    void set_environment_flags(bool airborne,
                               bool touchdown,
                               bool battery_warn,
                               bool battery_crit,
                               bool link_lost,
                               bool sd_stalled) noexcept {
        airborne_     = airborne;
        touchdown_    = touchdown;
        battery_warn_ = battery_warn;
        battery_crit_ = battery_crit;
        link_lost_    = link_lost;
        sd_stalled_   = sd_stalled;
    }

    // Triggers live M02 coordinate reset (increments state_reset_epoch immediately).
    void inject_estimator_reset(const domain::Vec3f& new_pos_ned,
                                domain::TimeUs now_us) noexcept {
        estimator_.trigger_coordinate_reset(new_pos_ned, now_us);
        latest_state_ = estimator_.state();
        state_snap_.publish(latest_state_);
    }

    void set_camera_handler(CameraHandlerFn fn, void* ud) noexcept {
        camera_handler_    = fn;
        camera_handler_ud_ = ud;
    }

    // Advances deterministic virtual-time scheduler through until_us (inclusive).
    std::uint32_t step_until(domain::TimeUs until_us) noexcept {
        return scheduler_.run_until(until_us);
    }

    // -----------------------------------------------------------------------
    // Read-Only Observability & Diagnostics Accessors
    // -----------------------------------------------------------------------

    const domain::VehicleState& latest_state() const noexcept { return latest_state_; }
    const domain::ControlStatus& latest_control() const noexcept { return latest_control_; }
    const domain::ModeDirective& latest_mode() const noexcept { return latest_mode_; }
    const domain::NominalReference& latest_nominal() const noexcept { return latest_nominal_; }
    const domain::LocalReference& latest_local() const noexcept { return latest_local_; }
    const domain::ClearanceModel& latest_clearance() const noexcept { return latest_clearance_; }
    const domain::GuidanceBundle& latest_guidance() const noexcept { return latest_guidance_; }

    const VirtualScheduler<kTraceCapacity>& scheduler() const noexcept { return scheduler_; }
    VirtualScheduler<kTraceCapacity>& scheduler() noexcept { return scheduler_; }

    const FramedSpscByteRing<kLogRingBytes>& fast_log_ring() const noexcept {
        return fast_log_ring_;
    }
    const FixedBufferPool<kCameraChunkBytes, kCameraChunkCount>& camera_pool() const noexcept {
        return camera_pool_;
    }
    const StaticFifo<domain::ImuRawSample, 8u>& imu_fifo() const noexcept { return imu_fifo_; }
    const UrgentAbortLatch& abort_latch() const noexcept { return abort_latch_; }
    const platform::VirtualClock& clock() const noexcept { return clock_; }

    domain::TimeUs max_inspection_clearance_age_us() const noexcept {
        return stabilizer_.max_inspection_clearance_age_us();
    }
    std::uint32_t inspection_gate_rejections() const noexcept {
        return inspection_gate_rejections_;
    }
    std::uint32_t avoidance_detours() const noexcept { return avoidance_detours_; }
    std::uint32_t stale_cycles_after_reset() const noexcept { return stale_cycles_after_reset_; }
    std::uint32_t reset_mismatch_rejections() const noexcept { return reset_mismatch_rejections_; }
    domain::TimeUs abort_to_latch_latency_us() const noexcept { return abort_to_latch_latency_us_; }
    std::uint32_t log_records_drained() const noexcept { return log_records_drained_; }
    std::uint32_t captures_confirmed() const noexcept { return mission_.captures_confirmed(); }
    bool mission_completed() const noexcept { return mission_.completed(); }
    domain::ConfigError config_error() const noexcept { return cfg_err_; }

    const autonomy::DelayedHorizonEstimator& estimator() const noexcept { return estimator_; }
    const flight::ImuConditioner& imu_conditioner() const noexcept { return imu_cond_; }
    const flight::AidingConditioner& aiding_conditioner() const noexcept { return aiding_cond_; }
    const flight::MissionManager& mission_manager() const noexcept { return mission_; }
    const flight::FlightStabilizer& stabilizer() const noexcept { return stabilizer_; }
    const flight::MissionSupervisor& supervisor() const noexcept { return supervisor_; }

private:
    void bind_callbacks() noexcept {
        scheduler_.set_callback(TaskId::Fast,           &AutonomySystem::on_fast_task,      this);
        scheduler_.set_callback(TaskId::Sensor,         &AutonomySystem::on_sensor_task,    this);
        scheduler_.set_callback(TaskId::Guidance,       &AutonomySystem::on_guidance_task,  this);
        scheduler_.set_callback(TaskId::Avoidance,      &AutonomySystem::on_avoidance_task, this);
        scheduler_.set_callback(TaskId::Mission,        &AutonomySystem::on_mission_task,   this);
        scheduler_.set_callback(TaskId::Telemetry,      &AutonomySystem::on_telemetry_task, this);
        scheduler_.set_callback(TaskId::StoragePayload, &AutonomySystem::on_storage_task,   this);
    }

    static void on_fast_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_fast(ctx);
    }
    static void on_sensor_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_sensor(ctx);
    }
    static void on_guidance_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_guidance(ctx);
    }
    static void on_avoidance_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_avoidance(ctx);
    }
    static void on_mission_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_mission(ctx);
    }
    static void on_telemetry_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_telemetry(ctx);
    }
    static void on_storage_task(const TaskContext& ctx, void* ud) noexcept {
        static_cast<AutonomySystem*>(ud)->run_storage(ctx);
    }

    // -----------------------------------------------------------------------
    // P7: Fast Task (400 Hz, 2.5 ms, phase 0.0 ms) — M01 IMU -> M02 -> M07
    // -----------------------------------------------------------------------
    void run_fast(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;

        // 1. Bounded drain of up to 4 IMU descriptors (never an unbounded loop)
        domain::ImuRawSample raw{};
        for (std::uint32_t i = 0u; i < kMaxImuDrainPerFast; ++i) {
            if (!imu_fifo_.try_pop(raw)) {
                break;
            }
            const domain::ImuIncrement inc = imu_cond_.condition(raw);
            if (inc.valid) {
                estimator_.push_imu(inc);
            }
        }

        // 2. Bounded aiding fusion: at most 1 due sample per modality per Fast release
        domain::AidingSample aid{};
        if (flow_fifo_.try_pop(aid)) {
            (void)estimator_.fuse_aiding(aid, now_us);
        }
        if (down_tof_fifo_.try_pop(aid)) {
            (void)estimator_.fuse_aiding(aid, now_us);
        }
        if (baro_fifo_.try_pop(aid)) {
            (void)estimator_.fuse_aiding(aid, now_us);
        }
        if (mag_fifo_.try_pop(aid)) {
            (void)estimator_.fuse_aiding(aid, now_us);
        }

        // 3. Finalize zero-rewind output predictor & publish VehicleState snapshot
        const domain::Vec3f body_rate = imu_cond_.filtered_body_rate();
        estimator_.finalize_step(now_us, body_rate);
        const domain::VehicleState& state = estimator_.state();
        latest_state_ = state;
        state_snap_.publish(state);

        // Record AttitudeHistoryRing at 200 Hz (5 ms spacing -> 75 ms span across 16 slots)
        // and publish via SeqlockSnapshot for race-free reads by Avoidance task.
        if ((fast_tick_count_ & 1u) == 0u) {
            float r = 0.0f;
            float p = 0.0f;
            float y = 0.0f;
            domain::quat_to_euler(state.att_body_to_ned, r, p, y);
            att_history_.push(AttitudeStamp{now_us, state.att_body_to_ned, y});
            att_history_snap_.publish(att_history_);
        }
        ++fast_tick_count_;

        // 4. Read GuidanceBundle & independent ModeDirective (DoubleBufferSnapshot) -> Final Gate
        domain::GuidanceBundle bundle{};
        const bool has_bundle = guidance_snap_.read(bundle);
        if (!has_bundle) {
            bundle = domain::GuidanceBundle{};
        }
        domain::ModeDirective gate_mode{};
        (void)gate_mode_snap_.read(gate_mode);

        const domain::ControlStatus ctrl = stabilizer_.update(
            bundle, gate_mode, state, body_rate, abort_latch_, airborne_, now_us);
        latest_control_ = ctrl;
        control_snap_.publish(ctrl);

        // Track safety invariants at actuator gate
        if (ctrl.last_reject == domain::Reject::ResetMismatch) {
            ++reset_mismatch_rejections_;
        }
        if (has_bundle &&
            bundle.ref.header.publish_time_us != 0u &&
            bundle.ref.state_reset_epoch != state.state_reset_epoch &&
            ctrl.last_reject == domain::Reject::None &&
            ctrl.armed_output_active != 0u) {
            ++stale_cycles_after_reset_;
        }
        if (bundle.mode == domain::FlightMode::Inspection &&
            ctrl.last_reject != domain::Reject::None) {
            ++inspection_gate_rejections_;
        }

        // 5. Emit compact binary flight record to non-blocking SPSC log ring
        FastLogPayload rec{};
        rec.timestamp_us        = now_us;
        rec.pos_ned_m           = state.pos_ned_m;
        rec.vel_ned_mps         = state.vel_ned_mps;
        rec.motor_cmd[0]        = ctrl.motor_cmd[0];
        rec.motor_cmd[1]        = ctrl.motor_cmd[1];
        rec.motor_cmd[2]        = ctrl.motor_cmd[2];
        rec.motor_cmd[3]        = ctrl.motor_cmd[3];
        rec.state_reset_epoch   = state.state_reset_epoch;
        rec.mode_epoch          = bundle.ref.mode_epoch;
        rec.mode                = static_cast<std::uint8_t>(bundle.mode);
        rec.last_reject         = static_cast<std::uint8_t>(ctrl.last_reject);
        rec.fallback_active     = ctrl.fallback_active;
        rec.armed_output_active = ctrl.armed_output_active;
        (void)fast_log_ring_.try_push_record(
            1u, now_us, &rec, static_cast<std::uint16_t>(sizeof(rec)));
    }

    // -----------------------------------------------------------------------
    // P6: Sensor Task (100 Hz, 10 ms, phase 0.0 ms) — M01 Aiding Conditioning
    // -----------------------------------------------------------------------
    void run_sensor(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;
        domain::AidingSample s{};
        for (std::uint32_t i = 0u; i < kMaxAidingDrainSens; ++i) {
            if (!aiding_rx_fifo_.try_pop(s)) {
                break;
            }
            if (!aiding_cond_.validate_aiding(s, now_us)) {
                continue;
            }
            switch (s.kind) {
                case domain::AidingKind::OpticalFlow:
                    (void)flow_fifo_.try_push(s);
                    break;
                case domain::AidingKind::DownwardToF:
                    (void)down_tof_fifo_.try_push(s);
                    break;
                case domain::AidingKind::Barometer:
                    (void)baro_fifo_.try_push(s);
                    break;
                case domain::AidingKind::Magnetometer:
                    (void)mag_fifo_.try_push(s);
                    break;
            }
        }
    }

    // -----------------------------------------------------------------------
    // P5: Guidance Task (50 Hz, 20 ms, phase +7.5 ms) — M08 -> M06
    // -----------------------------------------------------------------------
    void run_guidance(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;

        domain::VehicleState state{};
        if (!state_snap_.read(state)) {
            return;
        }
        domain::LocalReference local_ref{};
        (void)local_snap_.read(local_ref);
        domain::ControlStatus ctrl_status{};
        (void)control_snap_.read(ctrl_status);

        flight::SupervisorInputs sup_in{};
        sup_in.preflight_ok        = (cfg_err_ == domain::ConfigError::Ok);
        sup_in.route_loaded        = mission_.route_valid();
        sup_in.route_complete      = mission_.completed();
        sup_in.operator_arm_cmd    = op_arm_;
        sup_in.operator_start_cmd  = op_start_;
        sup_in.operator_land_cmd   = op_land_;
        sup_in.abort_latched       = abort_latch_.is_latched();
        sup_in.battery_warning     = battery_warn_;
        sup_in.battery_critical    = battery_crit_;
        sup_in.link_lost           = link_lost_;
        sup_in.airborne            = airborne_;
        sup_in.touchdown_confirmed = touchdown_;
        sup_in.avoidance_status    = local_ref.status;

        const domain::ModeDirective mode = supervisor_.update(state, sup_in, now_us);
        latest_mode_ = mode;
        mode_snap_.publish(mode);
        gate_mode_snap_.publish(mode);

        const domain::GuidanceBundle bundle =
            tracker_.update(local_ref, state, mode, ctrl_status, now_us);
        latest_guidance_ = bundle;
        guidance_snap_.publish(bundle);
    }

    // -----------------------------------------------------------------------
    // P4: Avoidance Task (25 Hz, 40 ms, phase +2.5 ms) — M04 -> M05
    // -----------------------------------------------------------------------
    void run_avoidance(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;

        // 1. Read fresh RangeObservations from all 4 directional/multizone ToF snapshots
        std::array<domain::RangeObservation, kRangeSensorCount> obs_buf{};
        std::size_t obs_count = 0u;
        for (std::size_t i = 0u; i < kRangeSensorCount; ++i) {
            domain::RangeObservation r{};
            if (range_snaps_[i].read(r) &&
                (r.header.validity_flags & domain::kValid) != 0u) {
                obs_buf[obs_count++] = r;
            }
        }

        // 2. Update directional clearance model using race-free AttitudeHistoryRing snapshot
        AttitudeHistoryRing<16u> att_copy{};
        if (!att_history_snap_.read(att_copy)) {
            att_copy = att_history_cache_;
        } else {
            att_history_cache_ = att_copy;
        }
        perception_.update(obs_buf.data(), obs_count, att_copy, now_us);
        const domain::ClearanceModel& raw_clearance = perception_.view();

        // Conservative +/-1-sector occupied-shadow guard across inter-ToF FOV blind spots:
        // NEVER converts Unknown -> ObservedFree; only projects a close Occupied reading
        // into an immediately adjacent Unknown horizontal sector with the same sample
        // timestamp so M05's swept-width check cannot clip an obstacle corner in a gap.
        domain::ClearanceModel clearance = raw_clearance;
        const float shadow_thresh_m = cfg_.avoidance.vehicle_margin_m * 1.4f;
        for (std::size_t i = 0u; i < domain::ClearanceModel::kHorizSectors; ++i) {
            if (raw_clearance.sectors[i].state != domain::SectorState::Unknown) {
                continue;
            }
            const std::size_t left_i =
                (i + domain::ClearanceModel::kHorizSectors - 1u) %
                domain::ClearanceModel::kHorizSectors;
            const std::size_t right_i =
                (i + 1u) % domain::ClearanceModel::kHorizSectors;
            const auto& sl = raw_clearance.sectors[left_i];
            const auto& sr = raw_clearance.sectors[right_i];
            bool inflated = false;
            domain::ClearanceSector shadow{};
            if (sl.state == domain::SectorState::Occupied && sl.distance_m < shadow_thresh_m) {
                shadow   = sl;
                inflated = true;
            }
            if (sr.state == domain::SectorState::Occupied && sr.distance_m < shadow_thresh_m) {
                if (!inflated || sr.distance_m < shadow.distance_m) {
                    shadow   = sr;
                    inflated = true;
                }
            }
            if (inflated) {
                clearance.sectors[i] = shadow;
                clearance.valid_sector_mask |= (static_cast<std::uint32_t>(1u) << i);
            }
        }

        latest_clearance_ = clearance;
        clearance_snap_.publish(clearance);

        // 3. Evaluate M05 bounded reactive candidates against M03 nominal reference
        domain::VehicleState state{};
        domain::NominalReference nominal{};
        domain::ModeDirective mode{};
        (void)state_snap_.read(state);
        (void)nominal_snap_.read(nominal);
        (void)mode_snap_.read(mode);

        const domain::LocalReference local =
            avoidance_.update(state, nominal, clearance, mode, now_us);
        if (local.status == domain::AvoidanceStatus::DetourSelected) {
            ++avoidance_detours_;
        }
        latest_local_ = local;
        local_snap_.publish(local);
    }

    // -----------------------------------------------------------------------
    // P3: Mission Task (10 Hz, 100 ms, phase +10.0 ms) — M03
    // -----------------------------------------------------------------------
    void run_mission(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;

        // 1. Drain completed camera capture results from Storage/Payload task
        domain::CameraCaptureResult cap_res{};
        while (cam_res_fifo_.try_pop(cap_res)) {
            mission_.notify_capture_result(cap_res);
            capture_in_flight_ = false;
        }

        // 2. Generate nominal reference for current inspection segment
        domain::VehicleState state{};
        domain::ModeDirective mode{};
        if (!state_snap_.read(state) || !mode_snap_.read(mode)) {
            return;
        }

        const domain::NominalReference nominal = mission_.update(state, mode, now_us);
        latest_nominal_ = nominal;
        nominal_snap_.publish(nominal);

        // 3. Issue non-blocking inspection capture request when waypoint reached
        if (nominal.capture_requested != 0u && !capture_in_flight_) {
            domain::CameraCaptureRequest req{};
            req.request_time_us = now_us;
            req.capture_id      = ++next_capture_id_;
            req.target_id       = nominal.target_id;
            req.segment_id      = nominal.segment_id;
            req.vehicle_pos_ned = state.pos_ned_m;
            if (cam_req_fifo_.try_push(req)) {
                capture_in_flight_ = true;
            }
        }
    }

    // -----------------------------------------------------------------------
    // P2: Telemetry Task (100 Hz, 10 ms, phase +5.0 ms) — Urgent Abort Path
    // Isolated from P1 Storage/Payload SD stalls (Audit F-03).
    // -----------------------------------------------------------------------
    void run_telemetry(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;

        OperatorAbortCmd cmd{};
        while (abort_cmd_fifo_.try_pop(cmd)) {
            if (!abort_latch_.is_latched()) {
                abort_latch_.latch(cmd.reason, now_us);
                abort_to_latch_latency_us_ =
                    (now_us >= cmd.injected_us) ? (now_us - cmd.injected_us) : 0u;
                (void)diag_fifo_.try_push(domain::DiagnosticEvent{
                    now_us, domain::SourceId::Telemetry, 3u, 100u, cmd.reason, 0.0f
                });
            }
        }
    }

    // -----------------------------------------------------------------------
    // P1: Storage/Payload Task (50 Hz, 20 ms, phase +15.0 ms) — Log & Camera
    // -----------------------------------------------------------------------
    void run_storage(const TaskContext& ctx) noexcept {
        const domain::TimeUs now_us = ctx.start_time_us;

        // During SD stall, storage backend is busy: do not drain ring or persist images.
        // Fast task continues writing into 64 KiB SPSC ring without blocking or dropping.
        if (sd_stalled_) {
            return;
        }

        // 1. Bounded drain of binary log records from Fast task SPSC byte ring
        LogRecordHeader hdr{};
        std::array<std::uint8_t, 128u> scratch{};
        for (std::uint32_t i = 0u; i < kMaxLogDrainPerTick; ++i) {
            if (!fast_log_ring_.try_pop_record(
                    hdr, scratch.data(), static_cast<std::uint16_t>(scratch.size()))) {
                break;
            }
            ++log_records_drained_;
        }

        // 2. Service inspection camera capture ONLY when log ring < 50% watermark
        if (fast_log_ring_.used_bytes() < (kLogRingBytes / 2u)) {
            domain::CameraCaptureRequest req{};
            if (cam_req_fifo_.try_pop(req)) {
                domain::CameraCaptureResult res{};
                if (camera_handler_ != nullptr) {
                    res = camera_handler_(req, now_us, camera_handler_ud_);
                } else {
                    res.completed_time_us = now_us;
                    res.capture_id        = req.capture_id;
                    res.target_id         = req.target_id;
                    res.bytes_written     = 64u * 1024u;
                    res.outcome           = domain::CaptureOutcome::Persisted;
                }

                // Exercise 4 x 16 KiB FixedBufferPool DMA/Storage ownership cycle
                if (res.outcome == domain::CaptureOutcome::Persisted && res.bytes_written > 0u) {
                    std::uint32_t remaining = res.bytes_written;
                    while (remaining > 0u) {
                        const std::size_t chunk = std::min<std::size_t>(
                            remaining, kCameraChunkBytes);
                        std::size_t slot = 0u;
                        if (!camera_pool_.acquire_for_device(slot)) {
                            res.outcome = domain::CaptureOutcome::BusyDeferred;
                            res.bytes_written = 0u;
                            break;
                        }
                        (void)camera_pool_.mark_ready(slot, chunk);
                        if (camera_pool_.claim_for_storage(slot)) {
                            (void)camera_pool_.complete_storage(slot);
                        }
                        remaining -= static_cast<std::uint32_t>(chunk);
                    }
                }
                (void)cam_res_fifo_.try_push(res);
            }
        }
    }

    // Core configuration & virtual-time runtime
    domain::SystemConfig cfg_{};
    domain::ConfigError cfg_err_{domain::ConfigError::Ok};
    platform::VirtualClock clock_{};
    VirtualScheduler<kTraceCapacity> scheduler_;

    // All 8 portable autonomy & flight modules (M01..M08)
    flight::ImuConditioner imu_cond_{};
    flight::AidingConditioner aiding_cond_{};
    autonomy::DelayedHorizonEstimator estimator_{};
    flight::MissionManager mission_{};
    autonomy::ClearancePerception perception_{};
    autonomy::LocalAvoidance avoidance_{};
    autonomy::TrajectoryTracker tracker_{};
    flight::FlightStabilizer stabilizer_{};
    flight::MissionSupervisor supervisor_{};

    // Explicit typed inter-task channels (zero heap)
    StaticFifo<domain::ImuRawSample, 8u> imu_fifo_{};
    StaticFifo<domain::AidingSample, 32u> aiding_rx_fifo_{};
    StaticFifo<domain::AidingSample, 16u> flow_fifo_{};
    StaticFifo<domain::AidingSample, 16u> down_tof_fifo_{};
    StaticFifo<domain::AidingSample, 16u> baro_fifo_{};
    StaticFifo<domain::AidingSample, 16u> mag_fifo_{};
    StaticFifo<OperatorAbortCmd, 8u> abort_cmd_fifo_{};
    StaticFifo<domain::CameraCaptureRequest, 4u> cam_req_fifo_{};
    StaticFifo<domain::CameraCaptureResult, 4u> cam_res_fifo_{};
    StaticFifo<domain::DiagnosticEvent, 32u> diag_fifo_{};

    SeqlockSnapshot<domain::VehicleState> state_snap_{};
    SeqlockSnapshot<domain::ControlStatus> control_snap_{};
    SeqlockSnapshot<domain::ModeDirective> mode_snap_{};
    DoubleBufferSnapshot<domain::ModeDirective> gate_mode_snap_{};
    DoubleBufferSnapshot<domain::NominalReference> nominal_snap_{};
    DoubleBufferSnapshot<domain::LocalReference> local_snap_{};
    SeqlockSnapshot<domain::ClearanceModel> clearance_snap_{};
    DoubleBufferSnapshot<domain::GuidanceBundle> guidance_snap_{};
    std::array<SeqlockSnapshot<domain::RangeObservation>, kRangeSensorCount> range_snaps_{};

    UrgentAbortLatch abort_latch_{};
    FramedSpscByteRing<kLogRingBytes> fast_log_ring_{};
    AttitudeHistoryRing<16u> att_history_{};
    SeqlockSnapshot<AttitudeHistoryRing<16u>> att_history_snap_{};
    AttitudeHistoryRing<16u> att_history_cache_{};
    FixedBufferPool<kCameraChunkBytes, kCameraChunkCount> camera_pool_{};

    // Read-only observability caches
    domain::VehicleState latest_state_{};
    domain::ControlStatus latest_control_{};
    domain::ModeDirective latest_mode_{};
    domain::NominalReference latest_nominal_{};
    domain::LocalReference latest_local_{};
    domain::ClearanceModel latest_clearance_{};
    domain::GuidanceBundle latest_guidance_{};

    // External command / hardware status flags & camera port callback
    CameraHandlerFn camera_handler_{nullptr};
    void* camera_handler_ud_{nullptr};
    bool op_arm_{false};
    bool op_start_{false};
    bool op_land_{false};
    bool airborne_{false};
    bool touchdown_{true};
    bool battery_warn_{false};
    bool battery_crit_{false};
    bool link_lost_{false};
    bool sd_stalled_{false};

    // Telemetry / audit verification counters
    std::uint32_t fast_tick_count_{0u};
    std::uint32_t inspection_gate_rejections_{0u};
    std::uint32_t avoidance_detours_{0u};
    std::uint32_t stale_cycles_after_reset_{0u};
    std::uint32_t reset_mismatch_rejections_{0u};
    domain::TimeUs abort_to_latch_latency_us_{0u};
    std::uint32_t log_records_drained_{0u};
    std::uint32_t next_capture_id_{0u};
    bool capture_in_flight_{false};
};

} // namespace uav::runtime
