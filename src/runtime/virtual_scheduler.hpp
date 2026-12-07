#pragma once

#include "domain/types.hpp"
#include "platform/virtual_clock.hpp"
#include "runtime/diagnostics.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace uav::runtime {

// ---------------------------------------------------------------------------
// Phase 3: Deterministic Virtual-Time Scheduler (Host Simulation Runtime)
//
// IMPORTANT DISTINCTION (IMPLEMENTATION_PROMPT.md §11):
// This scheduler models the v2.0 7-task phased release grid deterministically
// in virtual time (absolute periodic releases, priority ordering, configurable
// jitter, modeled execution delay, coalesced missed-release counting, deadline
// monitoring, and trace recording). It does NOT emulate STM32H753 Cortex-M7
// FreeRTOS mid-instruction preemption or establish target WCET.
// ---------------------------------------------------------------------------

enum class TaskId : std::uint8_t {
    Fast           = 0, // P7: 400 Hz, 2.5 ms, phase  0.0 ms, C = 0.65 ms
    Sensor         = 1, // P6: 100 Hz, 10 ms,  phase  0.0 ms, C = 0.35 ms
    Guidance       = 2, // P5:  50 Hz, 20 ms,  phase  7.5 ms, C = 0.45 ms
    Avoidance      = 3, // P4:  25 Hz, 40 ms,  phase  2.5 ms, C = 0.90 ms
    Mission        = 4, // P3:  10 Hz, 100 ms, phase 10.0 ms, C = 0.25 ms
    Telemetry      = 5, // P2: 100 Hz, 10 ms,  phase  5.0 ms, C = 0.30 ms
    StoragePayload = 6, // P1:  50 Hz, 20 ms,  phase 15.0 ms, C = 1.20 ms
    Count          = 7
};

struct TaskContext {
    TaskId id{TaskId::Fast};
    domain::TimeUs release_time_us{0};
    domain::TimeUs start_time_us{0};
    std::uint32_t release_gen{0};
    std::uint32_t missed_since_last{0};
};

// Callback signature without std::function heap overhead (portable & zero-alloc).
using TaskCallback = void (*)(const TaskContext& ctx, void* user_data) noexcept;
using HostClockNsFn = std::uint64_t (*)() noexcept;

struct TaskSpec {
    TaskId id{TaskId::Fast};
    const char* name{"task"};
    std::uint8_t priority{1};           // Higher number = higher priority (1..7)
    domain::TimeUs period_us{2500u};
    domain::TimeUs phase_us{0u};
    domain::TimeUs deadline_us{2500u};
    domain::TimeUs budget_us{650u};     // Modeled target CPU budget C
    domain::TimeUs sim_exec_us{200u};   // Simulated processing time on virtual timeline
    domain::TimeUs sim_jitter_us{0u};   // Simulated release jitter J
    TaskCallback callback{nullptr};
    void* user_data{nullptr};
    bool enabled{true};
};

struct TraceRecord {
    TaskId id{TaskId::Fast};
    std::uint8_t deadline_missed{0};
    std::uint16_t missed_releases{0};
    std::uint32_t release_gen{0};
    domain::TimeUs release_time_us{0};
    domain::TimeUs start_time_us{0};
    domain::TimeUs finish_time_us{0};
    domain::TimeUs sim_exec_us{0};
    std::uint64_t host_exec_ns{0};
};

// Returns the verified v2.0 7-task phased release schedule (Audit F-01, F-03, ADR-02).
inline std::array<TaskSpec, static_cast<std::size_t>(TaskId::Count)>
make_v2_default_schedule() noexcept {
    return {{
        {TaskId::Fast,           "Fast",            7,   2500u,     0u,   2500u,  650u,  260u, 20u, nullptr, nullptr, true},
        {TaskId::Sensor,         "Sensor",          6,  10000u,     0u,  10000u,  350u,  180u, 20u, nullptr, nullptr, true},
        {TaskId::Guidance,       "Guidance",        5,  20000u,  7500u,  20000u,  450u,  220u, 20u, nullptr, nullptr, true},
        {TaskId::Avoidance,      "Avoidance",       4,  40000u,  2500u,  40000u,  900u,  450u, 20u, nullptr, nullptr, true},
        {TaskId::Mission,        "Mission",         3, 100000u, 10000u, 100000u,  250u,  120u, 20u, nullptr, nullptr, true},
        {TaskId::Telemetry,      "Telemetry",       2,  10000u,  5000u,  10000u,  300u,  140u, 20u, nullptr, nullptr, true},
        {TaskId::StoragePayload, "Storage/Payload", 1,  20000u, 15000u,  20000u, 1200u,  600u, 20u, nullptr, nullptr, true}
    }};
}

template <std::size_t TraceCapacity = 2048u>
class VirtualScheduler {
    static_assert(TraceCapacity > 0u && (TraceCapacity & (TraceCapacity - 1u)) == 0u);

public:
    static constexpr std::size_t kTaskCount = static_cast<std::size_t>(TaskId::Count);

    explicit VirtualScheduler(platform::VirtualClock& clock,
                              HostClockNsFn host_clock_ns = nullptr) noexcept
        : clock_(clock), host_clock_ns_(host_clock_ns) {
        load_schedule(make_v2_default_schedule());
    }

    void load_schedule(const std::array<TaskSpec, kTaskCount>& specs) noexcept {
        specs_ = specs;
        reset(0u);
    }

    void set_callback(TaskId id, TaskCallback cb, void* user_data = nullptr) noexcept {
        const auto idx = static_cast<std::size_t>(id);
        specs_[idx].callback = cb;
        specs_[idx].user_data = user_data;
    }

    // Fault-injection hooks for Phase 3 & Phase 11 testing
    void set_simulated_exec_us(TaskId id, domain::TimeUs exec_us) noexcept {
        specs_[static_cast<std::size_t>(id)].sim_exec_us = exec_us;
    }
    void set_simulated_jitter_us(TaskId id, domain::TimeUs jitter_us) noexcept {
        specs_[static_cast<std::size_t>(id)].sim_jitter_us = jitter_us;
    }
    void set_period_and_phase(TaskId id,
                              domain::TimeUs period_us,
                              domain::TimeUs phase_us) noexcept {
        auto& s = specs_[static_cast<std::size_t>(id)];
        s.period_us = period_us;
        s.deadline_us = period_us;
        s.phase_us = phase_us;
        next_release_us_[static_cast<std::size_t>(id)] = start_epoch_us_ + phase_us;
        diag_[static_cast<std::size_t>(id)].period_us = period_us;
        diag_[static_cast<std::size_t>(id)].phase_us = phase_us;
    }

    void reset(domain::TimeUs start_us = 0u) noexcept {
        start_epoch_us_ = start_us;
        cpu_busy_until_us_ = start_us;
        trace_write_ = 0u;
        trace_count_ = 0u;
        clock_.reset(start_us);
        for (std::size_t i = 0; i < kTaskCount; ++i) {
            next_release_us_[i] = start_us + specs_[i].phase_us;
            last_executed_gen_[i] = 0u;
            release_gen_[i] = 0u;
            diag_[i] = TaskDiagnostics{};
            diag_[i].name = specs_[i].name;
            diag_[i].priority = specs_[i].priority;
            diag_[i].period_us = specs_[i].period_us;
            diag_[i].phase_us = specs_[i].phase_us;
            diag_[i].budget_us = specs_[i].budget_us;
        }
    }

    // Advance virtual time and execute all task releases due up to until_us (inclusive)
    // in strict deterministic order: (release_time_us ASC, priority DESC, id ASC).
    std::uint32_t run_until(domain::TimeUs until_us) noexcept {
        std::uint32_t executed = 0u;
        while (true) {
            // Pick earliest due task (<= until_us); break ties by highest priority.
            int best = -1;
            domain::TimeUs best_time = UINT64_MAX;
            std::uint8_t best_prio = 0u;

            for (std::size_t i = 0; i < kTaskCount; ++i) {
                if (!specs_[i].enabled || specs_[i].period_us == 0u) continue;
                const domain::TimeUs rel = next_release_us_[i];
                if (rel > until_us) continue;
                if (rel < best_time ||
                    (rel == best_time && specs_[i].priority > best_prio)) {
                    best_time = rel;
                    best_prio = specs_[i].priority;
                    best = static_cast<int>(i);
                }
            }
            if (best < 0) break;

            execute_single(static_cast<std::size_t>(best), best_time);
            ++executed;
        }
        clock_.advance_to(until_us);
        return executed;
    }

    const TaskDiagnostics& diagnostics(TaskId id) const noexcept {
        return diag_[static_cast<std::size_t>(id)];
    }

    std::size_t trace_count() const noexcept { return trace_count_; }

    const TraceRecord& trace_at(std::size_t logical_idx) const noexcept {
        const std::size_t base = (trace_count_ < TraceCapacity) ? 0u : (trace_write_ & (TraceCapacity - 1u));
        return trace_[(base + logical_idx) & (TraceCapacity - 1u)];
    }

    std::uint32_t total_deadline_misses() const noexcept {
        std::uint32_t total = 0u;
        for (const auto& d : diag_) total += d.deadline_misses;
        return total;
    }

    std::uint32_t total_missed_releases() const noexcept {
        std::uint32_t total = 0u;
        for (const auto& d : diag_) total += d.missed_releases;
        return total;
    }

private:
    void execute_single(std::size_t idx, domain::TimeUs nominal_release_us) noexcept {
        auto& spec = specs_[idx];
        auto& d = diag_[idx];

        // Deterministic bounded jitter pattern (0..sim_jitter_us)
        const domain::TimeUs jitter_us =
            (spec.sim_jitter_us > 0u) ? ((release_gen_[idx] % 3u) * (spec.sim_jitter_us / 2u)) : 0u;
        const domain::TimeUs actual_release_us = nominal_release_us + jitter_us;
        const domain::TimeUs start_us =
            (actual_release_us > cpu_busy_until_us_) ? actual_release_us : cpu_busy_until_us_;

        // Count coalesced missed releases if CPU was busy across one or more absolute periods
        // (mirrors FreeRTOS xTaskNotifyFromISR(..., eSetValueWithOverwrite): never catch-up burst!)
        std::uint32_t gen = release_gen_[idx] + 1u;
        std::uint32_t missed = 0u;
        domain::TimeUs next_rel = nominal_release_us + spec.period_us;
        while (next_rel <= start_us) {
            ++gen;
            ++missed;
            next_rel += spec.period_us;
        }
        release_gen_[idx] = gen;
        next_release_us_[idx] = next_rel;

        d.releases += (1u + missed);
        d.missed_releases += missed;
        if (jitter_us > d.max_release_jitter_us) d.max_release_jitter_us = jitter_us;

        // Advance virtual clock to task start time so module sees exact monotonic timestamp
        clock_.advance_to(start_us);

        TaskContext ctx{};
        ctx.id = spec.id;
        ctx.release_time_us = nominal_release_us;
        ctx.start_time_us = start_us;
        ctx.release_gen = gen;
        ctx.missed_since_last = missed;

        const std::uint64_t h_start = host_clock_ns_ ? host_clock_ns_() : 0u;
        if (spec.callback != nullptr) {
            spec.callback(ctx, spec.user_data);
        }
        const std::uint64_t h_end = host_clock_ns_ ? host_clock_ns_() : 0u;
        const std::uint64_t host_ns = (h_end >= h_start) ? (h_end - h_start) : 0u;

        const domain::TimeUs finish_us = start_us + spec.sim_exec_us;
        cpu_busy_until_us_ = finish_us;

        const domain::TimeUs response_us = finish_us - nominal_release_us;
        const bool deadline_missed = (response_us > spec.deadline_us) || (missed > 0u);

        ++d.executions;
        if (response_us > d.max_simulated_response_us) d.max_simulated_response_us = response_us;
        if (deadline_missed) ++d.deadline_misses;
        if (host_ns < d.host_exec_ns_min) d.host_exec_ns_min = host_ns;
        if (host_ns > d.host_exec_ns_max) d.host_exec_ns_max = host_ns;
        d.host_exec_ns_sum += host_ns;
        last_executed_gen_[idx] = gen;

        trace_[trace_write_ & (TraceCapacity - 1u)] = TraceRecord{
            spec.id,
            static_cast<std::uint8_t>(deadline_missed ? 1u : 0u),
            static_cast<std::uint16_t>(missed > 65535u ? 65535u : missed),
            gen,
            nominal_release_us,
            start_us,
            finish_us,
            spec.sim_exec_us,
            host_ns
        };
        ++trace_write_;
        if (trace_count_ < TraceCapacity) ++trace_count_;
    }

    platform::VirtualClock& clock_;
    HostClockNsFn host_clock_ns_{nullptr};
    std::array<TaskSpec, kTaskCount> specs_{};
    std::array<domain::TimeUs, kTaskCount> next_release_us_{};
    std::array<std::uint32_t, kTaskCount> release_gen_{};
    std::array<std::uint32_t, kTaskCount> last_executed_gen_{};
    std::array<TaskDiagnostics, kTaskCount> diag_{};
    std::array<TraceRecord, TraceCapacity> trace_{};
    domain::TimeUs start_epoch_us_{0};
    domain::TimeUs cpu_busy_until_us_{0};
    std::size_t trace_write_{0};
    std::size_t trace_count_{0};
};

} // namespace uav::runtime
