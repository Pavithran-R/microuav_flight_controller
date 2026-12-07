#include "platform/virtual_clock.hpp"
#include "runtime/virtual_scheduler.hpp"

#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace uav::domain;
using namespace uav::platform;
using namespace uav::runtime;

#define CHECK(x) do { \
    if (!(x)) { \
        std::cerr << "FAIL " << __FILE__ << ":" << __LINE__ << ": " << #x << '\n'; \
        std::exit(1); \
    } \
} while (false)

namespace {

void test_phased_v2_schedule_and_determinism() {
    VirtualClock clk1{}, clk2{};
    VirtualScheduler<1024> s1{clk1}, s2{clk2};

    std::vector<TaskId> order1{}, order2{};
    auto rec_cb = [](const TaskContext& ctx, void* ud) noexcept {
        static_cast<std::vector<TaskId>*>(ud)->push_back(ctx.id);
    };
    for (std::size_t i = 0; i < VirtualScheduler<1024>::kTaskCount; ++i) {
        const auto id = static_cast<TaskId>(i);
        s1.set_callback(id, rec_cb, &order1);
        s2.set_callback(id, rec_cb, &order2);
    }

    // Run 100 ms hyperperiod (inclusive of t=0..99999 us)
    s1.run_until(99'999u);
    s2.run_until(99'999u);

    // 1. Exact repeatability across runs
    CHECK(order1 == order2);
    CHECK(s1.total_deadline_misses() == 0u);
    CHECK(s1.total_missed_releases() == 0u);

    // 2. Exact periodic release counts in 100 ms hyperperiod [0..99.999 ms]
    CHECK(s1.diagnostics(TaskId::Fast).executions == 40u);           // 400 Hz
    CHECK(s1.diagnostics(TaskId::Sensor).executions == 10u);         // 100 Hz
    CHECK(s1.diagnostics(TaskId::Guidance).executions == 5u);        //  50 Hz
    CHECK(s1.diagnostics(TaskId::Avoidance).executions == 3u);       //  25 Hz (2.5, 42.5, 82.5 ms)
    CHECK(s1.diagnostics(TaskId::Mission).executions == 1u);         //  10 Hz (10.0 ms)
    CHECK(s1.diagnostics(TaskId::Telemetry).executions == 10u);      // 100 Hz (5, 15, ..., 95 ms)
    CHECK(s1.diagnostics(TaskId::StoragePayload).executions == 5u);  //  50 Hz (15, 35, 55, 75, 95 ms)

    // 3. Verify priority tie-breaking at t = 0: Fast (P7) runs strictly before Sensor (P6)
    CHECK(s1.trace_count() >= 4u);
    CHECK(s1.trace_at(0).id == TaskId::Fast   && s1.trace_at(0).release_time_us == 0u);
    CHECK(s1.trace_at(1).id == TaskId::Sensor && s1.trace_at(1).release_time_us == 0u);

    // 4. Verify v2.0 phased obstacle chain order in first 10 ms:
    //    Sensor (0.0 ms) -> Avoidance (2.5 ms) -> Guidance (7.5 ms) -> Fast (10.0 ms)
    TimeUs sensor_fin = 0u, avoid_start = 0u, avoid_fin = 0u, guide_start = 0u, guide_fin = 0u;
    for (std::size_t i = 0; i < s1.trace_count(); ++i) {
        const auto& tr = s1.trace_at(i);
        if (tr.id == TaskId::Sensor    && tr.release_time_us == 0u)    sensor_fin = tr.finish_time_us;
        if (tr.id == TaskId::Avoidance && tr.release_time_us == 2500u) { avoid_start = tr.start_time_us; avoid_fin = tr.finish_time_us; }
        if (tr.id == TaskId::Guidance  && tr.release_time_us == 7500u) { guide_start = tr.start_time_us; guide_fin = tr.finish_time_us; }
    }
    CHECK(sensor_fin > 0u && sensor_fin < avoid_start);
    CHECK(avoid_fin  > 0u && avoid_fin  < guide_start);
    CHECK(guide_fin  > 0u && guide_fin  < 10'000u);
}

void test_overrun_jitter_and_coalesced_missed_releases() {
    VirtualClock clk{};
    VirtualScheduler<512> sched{clk};

    // Inject severe overrun on Fast task (4.0 ms execution on a 2.5 ms period!)
    sched.set_simulated_exec_us(TaskId::Fast, 4000u);
    sched.set_simulated_jitter_us(TaskId::Fast, 100u);

    sched.run_until(20'000u);

    const auto& fd = sched.diagnostics(TaskId::Fast);
    CHECK(fd.deadline_misses > 0u);
    CHECK(fd.missed_releases > 0u); // Coalesced missed releases detected without catch-up storm
    CHECK(fd.max_simulated_response_us >= 4000u);
    CHECK(fd.max_release_jitter_us <= 100u);
}

} // namespace

int main() {
    test_phased_v2_schedule_and_determinism();
    test_overrun_jitter_and_coalesced_missed_releases();
    std::cout << "PASS: test_scheduler (v2.0 phased 7-task grid, priority ordering, repeatability, jitter & overrun detection)\n";
    return 0;
}
