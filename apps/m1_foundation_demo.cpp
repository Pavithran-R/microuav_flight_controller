// Milestone 1 Demonstration: Minimal synthetic data-processing pipeline executing
// across the v2.0 7-task phased virtual-time scheduler using strictly bounded
// portable foundation channels (zero heap in runtime loop, zero ROS/DDS).

#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "platform/virtual_clock.hpp"
#include "runtime/channels.hpp"
#include "runtime/virtual_scheduler.hpp"

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>

namespace {

using namespace uav::domain;
using namespace uav::platform;
using namespace uav::runtime;

std::uint64_t host_steady_ns() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

struct PipelineBus {
    VirtualClock* clock{nullptr};
    SystemConfig config{};

    // Bounded channels mirroring ADR-03 & architecture.md §5
    StaticFifo<ImuRawSample, 8> imu_fifo{};
    SeqlockSnapshot<RangeObservation> range_snap{};
    SeqlockSnapshot<VehicleState> state_snap{};
    SeqlockSnapshot<NominalReference> nominal_snap{};
    SeqlockSnapshot<LocalReference> local_snap{};
    SeqlockSnapshot<ModeDirective> mode_snap{};
    SeqlockSnapshot<GuidanceBundle> guidance_snap{};
    SeqlockSnapshot<ControlStatus> ctrl_snap{};
    UrgentAbortLatch abort_latch{};
    FramedSpscByteRing<65536> fast_log_ring{};
    FixedBufferPool<16384, 4> camera_pool{};

    // Synthetic pipeline counters & age trackers
    std::uint32_t imu_seq{0};
    std::uint32_t range_seq{0};
    std::uint32_t state_reset_epoch{1};
    std::uint32_t mode_epoch{1};
    TimeUs max_e2e_clearance_age_us{0};
    TimeUs abort_injected_us{0};
    TimeUs abort_detected_us{0};
    std::uint32_t fast_gate_accepts{0};
    std::uint32_t fast_gate_rejects{0};
    std::uint32_t log_records_drained{0};
    std::uint32_t camera_chunks_persisted{0};
    bool sd_stalled{false};
};

// P7 Fast (400 Hz, +0.0 ms): drains synthetic IMU, updates state, validates GuidanceBundle
void task_fast(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    const TimeUs now = ctx.start_time_us;

    // Synthesize 2 IMU increments (800 Hz) and drain bounded <=4
    for (std::uint32_t i = 0u; i < 2u; ++i) {
        ImuRawSample raw{};
        const TimeUs offset = static_cast<TimeUs>(1250u * (1u - i));
        raw.sample_time_us = (now >= offset) ? (now - offset) : now;
        raw.sequence = ++bus.imu_seq;
        raw.accel_raw[2] = -2048; // -1g hover
        bus.imu_fifo.try_push(raw);
    }
    ImuRawSample item{};
    int drained = 0;
    while (drained < 4 && bus.imu_fifo.try_pop(item)) ++drained;

    VehicleState st{};
    st.header.sample_time_us = now;
    st.header.publish_time_us = now;
    st.header.sequence = ctx.release_gen;
    st.header.validity_flags = kValid;
    st.header.frame_id = FrameId::LocalNed;
    st.header.source_id = SourceId::M02Estimator;
    st.capabilities = cap::kFullMission;
    st.state_reset_epoch = bus.state_reset_epoch;
    bus.state_snap.publish(st);

    GuidanceBundle gb{};
    ControlStatus cs{};
    cs.header.sample_time_us = now;
    cs.header.publish_time_us = now;
    cs.header.validity_flags = kValid;
    cs.header.source_id = SourceId::M07Stabilizer;

    if (bus.guidance_snap.read(gb)) {
        Authority auth{};
        auth.published_us = gb.ref.header.publish_time_us;
        auth.mode_epoch = gb.ref.mode_epoch;
        auth.capabilities = st.capabilities;
        auth.mode = gb.mode;
        auth.permitted = (gb.armed_permitted != 0u);
        auth.initialized = (gb.ref.header.publish_time_us != 0u);

        const Reject rej = validate_reference(
            gb.ref, auth, st.state_reset_epoch, now, cap::kAttitude,
            bus.config.avoidance.clearance_max_age_us, bus.abort_latch.is_latched());
        cs.last_reject = rej;
        if (rej == Reject::None) {
            ++bus.fast_gate_accepts;
            if (now >= gb.ref.header.sample_time_us) {
                const TimeUs age = now - gb.ref.header.sample_time_us;
                if (age > bus.max_e2e_clearance_age_us) bus.max_e2e_clearance_age_us = age;
            }
        } else {
            ++bus.fast_gate_rejects;
        }
    }
    bus.ctrl_snap.publish(cs);

    // Push binary log record (64 B payload + 16 B header = 80 B @ 400 Hz -> 32 kB/s demo)
    bus.fast_log_ring.try_push_record(1u, now, &cs, sizeof(cs));
}

// P6 Sensor (100 Hz, +0.0 ms): publishes 50 Hz ToF range snapshot (10 ms transfer lag)
void task_sensor(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    if ((ctx.release_gen % 2u) != 1u) return; // 50 Hz ToF cadence
    const TimeUs now = ctx.start_time_us;
    RangeObservation ro{};
    ro.header.sample_time_us = (now >= 10'000u) ? (now - 10'000u) : now;
    ro.header.publish_time_us = now;
    ro.header.sequence = ++bus.range_seq;
    ro.header.validity_flags = kValid;
    ro.header.frame_id = FrameId::Sensor;
    ro.header.source_id = SourceId::M01Sensor;
    for (int i = 0; i < 16; ++i) {
        ro.range_mm[i] = 3500u;
        ro.zone_status[i] = 2u; // observed free
    }
    bus.range_snap.publish(ro);
}

// P4 Avoidance (25 Hz, +2.5 ms): consumes range + nominal -> publishes LocalReference with inherited expiry
void task_avoidance(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    const TimeUs now = ctx.start_time_us;
    RangeObservation ro{};
    NominalReference nom{};
    VehicleState st{};
    ModeDirective md{};
    if (!bus.range_snap.read(ro) || !bus.nominal_snap.read(nom) ||
        !bus.state_snap.read(st) || !bus.mode_snap.read(md)) {
        return;
    }

    const TimeUs clear_exp = ro.header.sample_time_us + bus.config.avoidance.clearance_max_age_us;
    LocalReference lr{};
    lr.ref.header.sample_time_us = ro.header.sample_time_us;
    lr.ref.header.publish_time_us = now;
    lr.ref.header.sequence = ctx.release_gen;
    lr.ref.header.validity_flags = kValid;
    lr.ref.header.frame_id = FrameId::LocalNed;
    lr.ref.header.source_id = SourceId::M05Avoidance;
    lr.ref.valid_until_us = downstream_expiry(earlier(nom.ref.valid_until_us, clear_exp), now + 100'000u);
    lr.ref.reference_id = nom.ref.reference_id;
    lr.ref.mode_epoch = md.mode_epoch;
    lr.ref.state_reset_epoch = st.state_reset_epoch;
    lr.status = AvoidanceStatus::NominalAccepted;
    bus.local_snap.publish(lr);
}

// P2 Telemetry (100 Hz, +5.0 ms): isolated from SD stalls, handles Operator ABORT
void task_telemetry(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    const TimeUs now = ctx.start_time_us;
    // Inject Operator ABORT right in the middle of a 500 ms SD stall [500 ms..1000 ms]
    if (bus.abort_injected_us == 0u && now >= 700'000u) {
        bus.abort_injected_us = 697'500u; // Arrived on UART DMA 2.5 ms ago
        bus.abort_latch.latch(0xAB01u, now);
        bus.abort_detected_us = now;
    }
}

// P5 Guidance (50 Hz, +7.5 ms): publishes ModeDirective + coherent GuidanceBundle
void task_guidance(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    const TimeUs now = ctx.start_time_us;
    VehicleState st{};
    if (!bus.state_snap.read(st)) return;

    ModeDirective md{};
    md.header.sample_time_us = now;
    md.header.publish_time_us = now;
    md.header.sequence = ctx.release_gen;
    md.header.validity_flags = kValid;
    md.header.source_id = SourceId::M08Supervisor;
    md.valid_until_us = now + kAuthorityAgeUs;
    md.mode_epoch = bus.mode_epoch;
    md.capabilities = st.capabilities;
    md.mode = bus.abort_latch.is_latched() ? FlightMode::Landing : FlightMode::Inspection;
    md.armed_permitted = 1u;
    md.mission_permitted = bus.abort_latch.is_latched() ? 0u : 1u;
    bus.mode_snap.publish(md);

    LocalReference lr{};
    if (!bus.local_snap.read(lr) || (lr.ref.header.validity_flags & kValid) == 0u) return;

    GuidanceBundle gb{};
    gb.ref.header.sample_time_us = lr.ref.header.sample_time_us;
    gb.ref.header.publish_time_us = now;
    gb.ref.header.sequence = ctx.release_gen;
    gb.ref.header.validity_flags = kValid;
    gb.ref.header.frame_id = FrameId::BodyFrd;
    gb.ref.header.source_id = SourceId::M06Tracking;
    gb.ref.valid_until_us = downstream_expiry(lr.ref.valid_until_us, now + 40'000u);
    gb.ref.reference_id = lr.ref.reference_id;
    gb.ref.mode_epoch = md.mode_epoch;
    gb.ref.state_reset_epoch = st.state_reset_epoch;
    gb.thrust_norm = 0.50f;
    gb.capabilities = st.capabilities;
    gb.mode = md.mode;
    gb.armed_permitted = md.armed_permitted;
    bus.guidance_snap.publish(gb);
}

// P3 Mission (10 Hz, +10.0 ms): publishes bounded NominalReference
void task_mission(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    const TimeUs now = ctx.start_time_us;
    VehicleState st{};
    ModeDirective md{};
    if (!bus.state_snap.read(st) || !bus.mode_snap.read(md)) return;

    NominalReference nom{};
    nom.ref.header.sample_time_us = now;
    nom.ref.header.publish_time_us = now;
    nom.ref.header.sequence = ctx.release_gen;
    nom.ref.header.validity_flags = kValid;
    nom.ref.header.frame_id = FrameId::LocalNed;
    nom.ref.header.source_id = SourceId::M03Mission;
    nom.ref.valid_until_us = now + 250'000u;
    nom.ref.reference_id = 1u;
    nom.ref.mode_epoch = md.mode_epoch;
    nom.ref.state_reset_epoch = st.state_reset_epoch;
    bus.nominal_snap.publish(nom);
}

// P1 Storage/Payload (50 Hz, +15.0 ms): drains binary log ring + manages camera chunk pool
void task_storage(const TaskContext& ctx, void* ud) noexcept {
    auto& bus = *static_cast<PipelineBus*>(ud);
    const TimeUs now = ctx.start_time_us;
    // Inject a 500 ms microSD stall during [500 ms .. 1000 ms]
    bus.sd_stalled = (now >= 500'000u && now < 1'000'000u);
    if (bus.sd_stalled) return;

    LogRecordHeader hdr{};
    std::uint8_t buf[128]{};
    int drained = 0;
    while (drained < 64 && bus.fast_log_ring.try_pop_record(hdr, buf, sizeof(buf))) {
        ++bus.log_records_drained;
        ++drained;
    }

    // Exercise one 16 KiB camera chunk lifecycle every 200 ms when log ring is below 50% watermark
    if ((ctx.release_gen % 10u) == 0u && bus.fast_log_ring.used_bytes() < 32768u) {
        std::size_t slot = 0u;
        if (bus.camera_pool.acquire_for_device(slot)) {
            bus.camera_pool.mark_ready(slot, 16384u);
            if (bus.camera_pool.claim_for_storage(slot)) {
                bus.camera_pool.complete_storage(slot);
                ++bus.camera_chunks_persisted;
            }
        }
    }
}

} // namespace

int main() {
    VirtualClock clock{};
    VirtualScheduler<4096> sched{clock, host_steady_ns};
    PipelineBus bus{};
    bus.clock = &clock;

    if (validate_config(bus.config) != ConfigError::Ok) {
        std::cerr << "Invalid system configuration\n";
        return 1;
    }

    sched.set_callback(TaskId::Fast,           task_fast,      &bus);
    sched.set_callback(TaskId::Sensor,         task_sensor,    &bus);
    sched.set_callback(TaskId::Guidance,       task_guidance,  &bus);
    sched.set_callback(TaskId::Avoidance,      task_avoidance, &bus);
    sched.set_callback(TaskId::Mission,        task_mission,   &bus);
    sched.set_callback(TaskId::Telemetry,      task_telemetry, &bus);
    sched.set_callback(TaskId::StoragePayload, task_storage,   &bus);

    // Run 1.2 seconds of virtual time (includes a 500 ms SD stall + mid-stall Operator ABORT)
    const std::uint32_t total_jobs = sched.run_until(1'200'000u);

    std::cout << "=== Milestone 1: Portable Foundation & v2.0 Phased Virtual Scheduler Demo ===\n"
              << "Simulated horizon       : 1.20 s (" << total_jobs << " deterministic task jobs)\n"
              << "Total deadline misses   : " << sched.total_deadline_misses()
              << " | Missed releases: " << sched.total_missed_releases() << "\n"
              << "Max clearance age @Fast : " << std::fixed << std::setprecision(2)
              << (static_cast<double>(bus.max_e2e_clearance_age_us) / 1000.0)
              << " ms (limit 100.00 ms)\n"
              << "Fast gate accepts/rejs  : " << bus.fast_gate_accepts
              << " / " << bus.fast_gate_rejects << " (rejects start after 700 ms abort latch)\n"
              << "Abort latency in SDstall: "
              << (static_cast<double>(bus.abort_detected_us - bus.abort_injected_us) / 1000.0)
              << " ms (during 500 ms SD stall)\n"
              << "Log records drained/drop: " << bus.log_records_drained
              << " / " << bus.fast_log_ring.dropped_records()
              << " (HWM=" << bus.fast_log_ring.high_watermark() << " / 65536 B)\n"
              << "Camera chunks persisted : " << bus.camera_chunks_persisted << "\n\n";

    std::cout << "Task            Prio  Period  Phase   Execs  Miss  MaxSimResp  MeanHostNs\n";
    for (std::size_t i = 0; i < VirtualScheduler<4096>::kTaskCount; ++i) {
        const auto& d = sched.diagnostics(static_cast<TaskId>(i));
        const double mean_ns = (d.executions > 0u)
            ? static_cast<double>(d.host_exec_ns_sum) / static_cast<double>(d.executions) : 0.0;
        std::cout << std::left << std::setw(16) << d.name
                  << std::right << std::setw(4) << static_cast<int>(d.priority)
                  << std::setw(7) << std::setprecision(1) << (static_cast<double>(d.period_us) / 1000.0) << "ms"
                  << std::setw(6) << std::setprecision(1) << (static_cast<double>(d.phase_us) / 1000.0) << "ms"
                  << std::setw(7) << d.executions
                  << std::setw(6) << d.deadline_misses
                  << std::setw(10) << std::setprecision(2) << (static_cast<double>(d.max_simulated_response_us) / 1000.0) << "ms"
                  << std::setw(10) << std::setprecision(0) << mean_ns << "ns\n";
    }
    return 0;
}
