#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "platform/virtual_clock.hpp"
#include "runtime/channels.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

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

void test_domain_math_and_config() {
    const Quatf q = euler_to_quat(0.15f, -0.25f, 1.1f);
    float r = 0.0f, p = 0.0f, y = 0.0f;
    quat_to_euler(q, r, p, y);
    CHECK(std::fabs(r - 0.15f) < 1e-4f);
    CHECK(std::fabs(p + 0.25f) < 1e-4f);
    CHECK(std::fabs(y - 1.10f) < 1e-4f);

    SystemConfig cfg{};
    CHECK(validate_config(cfg) == ConfigError::Ok);

    auto bad = cfg; bad.avoidance.max_cruise_speed_mps = 0.0f;
    CHECK(validate_config(bad) == ConfigError::InvalidSpeedBound);

    bad = cfg; bad.avoidance.conservative_decel_mps2 = 0.1f;
    CHECK(validate_config(bad) == ConfigError::InvalidAccelBound);

    bad = cfg; bad.mission.max_corridor_radius_m = 0.4f;
    CHECK(validate_config(bad) == ConfigError::InvalidCorridorBound);

    bad = cfg; bad.estimator.horizon_delay_us = 100'000u;
    CHECK(validate_config(bad) == ConfigError::InvalidEstimatorHorizon);

    bad = cfg; bad.avoidance.clearance_max_age_us = 10'000u;
    CHECK(validate_config(bad) == ConfigError::InvalidFreshnessLimit);

    bad = cfg; bad.supervisor.battery_warning_pct = 10.0f;
    CHECK(validate_config(bad) == ConfigError::InvalidBatteryThresholds);

    bad = cfg; bad.avoidance.vehicle_margin_m = std::numeric_limits<float>::quiet_NaN();
    CHECK(validate_config(bad) == ConfigError::NonFiniteParameter);
}

void test_reference_validation_and_clock() {
    ReferenceHeader ref{};
    ref.header.sample_time_us = 1000u;
    ref.header.publish_time_us = 2000u;
    ref.header.sequence = 7u;
    ref.header.validity_flags = kValid;
    ref.header.frame_id = FrameId::LocalNed;
    ref.header.source_id = SourceId::M05Avoidance;
    ref.valid_until_us = 40'000u;
    ref.reference_id = 1u;
    ref.mode_epoch = 5u;
    ref.state_reset_epoch = 2u;

    Authority auth{};
    auth.published_us = 2000u;
    auth.mode_epoch = 5u;
    auth.capabilities = cap::kAttitude | cap::kHorizVel;
    auth.mode = FlightMode::Inspection;
    auth.permitted = true;
    auth.initialized = true;

    const std::uint32_t req = cap::kAttitude | cap::kHorizVel;
    CHECK(validate_reference(ref, auth, 2u, 3000u, req, 100'000u, false) == Reject::None);
    CHECK(validate_reference(ref, auth, 2u, 40'000u, req, 100'000u, false) == Reject::Expired);
    CHECK(validate_reference(ref, auth, 2u, 1500u, req, 100'000u, false) == Reject::Future);
    CHECK(validate_reference(ref, auth, 2u, 3000u, req, 100'000u, true) == Reject::AbortLatched);

    // Audit F-04: live estimator reset_epoch bump rejects immediately despite unchanged Authority
    CHECK(validate_reference(ref, auth, 3u, 3000u, req, 100'000u, false) == Reject::ResetMismatch);

    auto a = auth; a.initialized = false;
    CHECK(validate_reference(ref, a, 2u, 3000u, req, 100'000u, false) == Reject::AuthorityUninitialized);
    a = auth; a.permitted = false;
    CHECK(validate_reference(ref, a, 2u, 3000u, req, 100'000u, false) == Reject::NotPermitted);
    a = auth; a.mode_epoch++;
    CHECK(validate_reference(ref, a, 2u, 3000u, req, 100'000u, false) == Reject::ModeMismatch);
    a = auth; a.capabilities = cap::kAttitude;
    CHECK(validate_reference(ref, a, 2u, 3000u, req, 100'000u, false) == Reject::CapabilityMissing);

    auto r = ref; r.header.validity_flags = 0u;
    CHECK(validate_reference(r, auth, 2u, 3000u, req, 100'000u, false) == Reject::Invalid);
    r = ref; r.header.sample_time_us = 0u;
    CHECK(validate_reference(r, auth, 2u, 3000u, req, 100'000u, false) == Reject::ZeroTimestamp);
    r = ref; r.valid_until_us = 2'000'000u;
    CHECK(validate_reference(r, auth, 2u, 3000u, req, 100'000u, false) == Reject::LeaseTooLong);
    r = ref; r.valid_until_us = 300'000u;
    CHECK(validate_reference(r, auth, 2u, 102'000u, req, 500'000u, false) == Reject::StaleAuthority);
    r = ref; r.valid_until_us = 300'000u; a = auth; a.published_us = 100'000u;
    CHECK(validate_reference(r, a, 2u, 110'000u, req, 100'000u, false) == Reject::SourceTooOld);

    CHECK(downstream_expiry(35'000u, 50'000u) == 35'000u);
    CHECK(downstream_expiry(50'000u, 35'000u) == 35'000u);

    VirtualClock vc{};
    uav::ports::IClock& clk = vc;
    CHECK(vc.advance_to(2500u));
    CHECK(!vc.advance_to(2499u));
    CHECK(clk.now_us() == 2500u);
    CHECK(!vc.advance_by(UINT64_MAX));
}

void test_fifo_and_buffer_pool_ownership() {
    StaticFifo<std::uint32_t, 4> q{};
    q.reset_for_wrap_test(UINT32_MAX - 1u); // Force wrap across UINT32_MAX
    std::uint32_t v = 0u;
    CHECK(!q.try_pop(v));
    for (std::uint32_t i = 0; i < 4u; ++i) CHECK(q.try_push(i + 10u));
    CHECK(q.full() && q.high_watermark() == 4u);
    CHECK(!q.try_push(99u) && q.dropped() == 1u);
    for (std::uint32_t i = 0; i < 4u; ++i) {
        CHECK(q.try_pop(v) && v == (i + 10u));
    }
    CHECK(q.empty());

    // FixedBufferPool ownership & cancellation contract (4 x 16 KiB camera chunk model)
    FixedBufferPool<256, 2> pool{};
    std::size_t s0 = 99u, s1 = 99u, s2 = 99u;
    CHECK(pool.acquire_for_device(s0) && s0 == 0u);
    CHECK(pool.acquire_for_device(s1) && s1 == 1u);
    CHECK(!pool.acquire_for_device(s2) && pool.acquire_failures() == 1u);

    // Timeout on s0 -> CancelPending -> CANNOT be reacquired until hardware confirms release!
    CHECK(pool.request_cancel(s0) && pool.slot_state(s0) == BufferSlotState::CancelPending);
    CHECK(!pool.acquire_for_device(s2));
    CHECK(!pool.mark_ready(s0, 100u));
    CHECK(pool.confirm_cancel_release(s0) && pool.slot_state(s0) == BufferSlotState::Free);
    CHECK(pool.acquire_for_device(s2) && s2 == 0u);

    // Normal cycle on s1: Filling -> Ready -> Writing -> Free
    CHECK(pool.mark_ready(s1, 128u));
    std::size_t wslot = 99u;
    CHECK(pool.claim_for_storage(wslot) && wslot == 1u && pool.valid_bytes(wslot) == 128u);
    CHECK(pool.complete_storage(wslot) && pool.slot_state(wslot) == BufferSlotState::Free);
}

void test_concurrent_seqlock_and_byte_ring() {
    struct Payload { std::uint64_t a, b, sum; };
    SeqlockSnapshot<Payload> snap{};
    Payload out{};
    CHECK(!snap.read(out));
    snap.publish({1u, 3u, 4u});
    CHECK(snap.read(out) && out.a == 1u && out.b == 3u && out.sum == 4u);

    std::atomic<bool> done{false};
    std::thread writer([&] {
        for (std::uint64_t i = 1u; i <= 50'000u; ++i) {
            snap.publish({i, i * 3u, i * 4u});
        }
        done.store(true, std::memory_order_release);
    });
    std::uint64_t reads = 0u;
    while (!done.load(std::memory_order_acquire) || reads < 100u) {
        if (snap.read(out, 32u)) {
            CHECK(out.b == out.a * 3u && out.sum == out.a + out.b);
            ++reads;
        }
    }
    writer.join();
    CHECK(reads >= 100u);

    // FramedSpscByteRing: wraparound across UINT32_MAX + overflow sequence gap + 100k concurrent stress
    FramedSpscByteRing<256> ring{};
    ring.reset_for_wrap_test(UINT32_MAX - 20u);
    std::uint8_t p1[12]{}, p2[90]{}, rx[128]{};
    p1[0] = 0x5Au; p2[89] = 0xC3u;
    CHECK(ring.try_push_record(1u, 1000u, p1, sizeof(p1))); // 28 B (used 28)
    CHECK(ring.try_push_record(2u, 2000u, p2, sizeof(p2))); // 106 B (used 134)
    CHECK(ring.try_push_record(2u, 3000u, p2, sizeof(p2))); // 106 B (used 240)
    CHECK(!ring.try_push_record(2u, 4000u, p2, sizeof(p2))); // Drop (240+106 > 256) -> seq 3 skipped
    CHECK(ring.dropped_records() == 1u);

    LogRecordHeader h{};
    CHECK(ring.try_pop_record(h, rx, sizeof(rx)) && h.sequence == 0u && rx[0] == 0x5Au);
    CHECK(ring.try_pop_record(h, rx, sizeof(rx)) && h.sequence == 1u && rx[89] == 0xC3u);
    CHECK(ring.try_pop_record(h, rx, sizeof(rx)) && h.sequence == 2u);
    CHECK(ring.try_push_record(1u, 5000u, p1, sizeof(p1)));
    CHECK(ring.try_pop_record(h, rx, sizeof(rx)) && h.sequence == 4u); // Sequence gap visible!

    FramedSpscByteRing<4096> stream{};
    constexpr std::uint32_t kCount = 100'000u;
    std::thread log_prod([&] {
        for (std::uint32_t i = 0; i < kCount; ++i) {
            while (!stream.try_push_record(9u, i * 10u, &i, sizeof(i))) {
                std::this_thread::yield();
            }
        }
    });
    for (std::uint32_t i = 0; i < kCount; ++i) {
        std::uint32_t val = 0u;
        while (!stream.try_pop_record(h, &val, sizeof(val))) {
            std::this_thread::yield();
        }
        CHECK(h.record_type == 9u && val == i && h.timestamp_us == i * 10u);
    }
    log_prod.join();
    CHECK(stream.used_bytes() == 0u);
}

} // namespace

int main() {
    test_domain_math_and_config();
    test_reference_validation_and_clock();
    test_fifo_and_buffer_pool_ownership();
    test_concurrent_seqlock_and_byte_ring();
    std::cout << "PASS: test_foundation (domain, config, live reset_epoch, FIFO rollover, buffer pool, TSan seqlock & framed byte-ring)\n";
    return 0;
}
