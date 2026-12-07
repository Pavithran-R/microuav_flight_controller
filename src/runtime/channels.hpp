#pragma once

#include "domain/messages.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace uav::runtime {

// ---------------------------------------------------------------------------
// Urgent abort latch (lock-free atomic flag, independent of 50 Hz supervisor)
// ---------------------------------------------------------------------------

class UrgentAbortLatch {
    static_assert(std::atomic<bool>::is_always_lock_free);
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free);

public:
    void latch(std::uint32_t reason_code, domain::TimeUs now_us = 0u) noexcept {
        reason_.store(reason_code, std::memory_order_relaxed);
        latched_time_lo_.store(static_cast<std::uint32_t>(now_us & 0xFFFFFFFFu), std::memory_order_relaxed);
        latched_time_hi_.store(static_cast<std::uint32_t>(now_us >> 32u), std::memory_order_relaxed);
        latched_.store(true, std::memory_order_release);
    }

    bool is_latched() const noexcept {
        return latched_.load(std::memory_order_acquire);
    }

    std::uint32_t reason() const noexcept {
        return reason_.load(std::memory_order_relaxed);
    }

    domain::TimeUs latched_time_us() const noexcept {
        const std::uint64_t lo = latched_time_lo_.load(std::memory_order_relaxed);
        const std::uint64_t hi = latched_time_hi_.load(std::memory_order_relaxed);
        return (hi << 32u) | lo;
    }

    // Only permitted while disarmed on ground after explicit operator reset.
    void clear_when_disarmed() noexcept {
        latched_.store(false, std::memory_order_release);
        reason_.store(0u, std::memory_order_relaxed);
        latched_time_lo_.store(0u, std::memory_order_relaxed);
        latched_time_hi_.store(0u, std::memory_order_relaxed);
    }

private:
    std::atomic<bool> latched_{false};
    std::atomic<std::uint32_t> reason_{0};
    std::atomic<std::uint32_t> latched_time_lo_{0};
    std::atomic<std::uint32_t> latched_time_hi_{0};
};

// ---------------------------------------------------------------------------
// Single-writer multi-reader SeqlockSnapshot<T> (Boehm fenced 32-bit words)
// Zero ISR masking: writer marks odd seq -> acq_rel fence -> atomic 32-bit
// payload words -> release fence -> even seq. Bounded reader retries (<= 16).
// ---------------------------------------------------------------------------

template <typename T>
class SeqlockSnapshot {
    static_assert(std::is_trivially_copyable_v<T>, "Snapshot payload must be trivially copyable");
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free);

    static constexpr std::size_t kWords = (sizeof(T) + sizeof(std::uint32_t) - 1u) / sizeof(std::uint32_t);

public:
    SeqlockSnapshot() = default;
    SeqlockSnapshot(const SeqlockSnapshot&) = delete;
    SeqlockSnapshot& operator=(const SeqlockSnapshot&) = delete;

    void publish(const T& value) noexcept {
        std::array<std::uint32_t, kWords> buf{};
        std::memcpy(buf.data(), &value, sizeof(T));

        const std::uint32_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1u, std::memory_order_relaxed);          // odd: write started
        std::atomic_thread_fence(std::memory_order_acq_rel);    // keep payload stores after odd mark
        for (std::size_t i = 0u; i < kWords; ++i) {
            words_[i].store(buf[i], std::memory_order_relaxed);
        }
        std::atomic_thread_fence(std::memory_order_release);    // finish payload stores before even mark
        seq_.store(s + 2u, std::memory_order_relaxed);          // even: coherent snapshot
    }

    bool read(T& out, std::uint32_t max_retries = 16u) const noexcept {
        std::array<std::uint32_t, kWords> buf{};
        for (std::uint32_t attempt = 0u; attempt < max_retries; ++attempt) {
            const std::uint32_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 == 0u || (s1 & 1u) != 0u) {
                continue; // uninitialized or writer active
            }
            for (std::size_t i = 0u; i < kWords; ++i) {
                buf[i] = words_[i].load(std::memory_order_relaxed);
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint32_t s2 = seq_.load(std::memory_order_relaxed);
            if (s1 == s2) {
                std::memcpy(static_cast<void*>(&out), buf.data(), sizeof(T));
                return true;
            }
        }
        exhausted_reads_.fetch_add(1u, std::memory_order_relaxed);
        return false;
    }

    std::uint32_t generation() const noexcept {
        return seq_.load(std::memory_order_acquire) >> 1u;
    }

    bool initialized() const noexcept {
        return seq_.load(std::memory_order_acquire) >= 2u;
    }

    std::uint32_t exhausted_reads() const noexcept {
        return exhausted_reads_.load(std::memory_order_relaxed);
    }

private:
    std::atomic<std::uint32_t> seq_{0};
    std::array<std::atomic<std::uint32_t>, kWords> words_{};
    mutable std::atomic<std::uint32_t> exhausted_reads_{0};
};

// ---------------------------------------------------------------------------
// Single slow-writer -> higher-priority single-core reader DoubleBufferSnapshot<T>
// Avoids seqlock preemption retry exhaustion when a fast reader preempts a
// slower writer mid-publish (e.g., Guidance 50 Hz -> Fast 400 Hz).
// ---------------------------------------------------------------------------

template <typename T>
class DoubleBufferSnapshot {
    static_assert(std::is_trivially_copyable_v<T>, "Snapshot payload must be trivially copyable");

public:
    DoubleBufferSnapshot() = default;
    DoubleBufferSnapshot(const DoubleBufferSnapshot&) = delete;
    DoubleBufferSnapshot& operator=(const DoubleBufferSnapshot&) = delete;

    void publish(const T& value) noexcept {
        const std::uint8_t cur  = active_.load(std::memory_order_relaxed);
        const std::uint8_t next = static_cast<std::uint8_t>(1u - cur);
        slots_[next] = value;                                    // write strictly to inactive slot
        std::atomic_thread_fence(std::memory_order_release);
        active_.store(next, std::memory_order_release);          // atomic index flip
        initialized_.store(true, std::memory_order_release);
    }

    bool read(T& out) const noexcept {
        if (!initialized_.load(std::memory_order_acquire)) {
            return false;
        }
        const std::uint8_t idx = active_.load(std::memory_order_acquire);
        out = slots_[idx];                                       // bounded fixed-size copy before writer wraps
        return true;
    }

    bool initialized() const noexcept {
        return initialized_.load(std::memory_order_acquire);
    }

private:
    std::array<T, 2u> slots_{};
    std::atomic<std::uint8_t> active_{0u};
    std::atomic<bool> initialized_{false};
};

// ---------------------------------------------------------------------------
// Fixed-capacity lock-free SPSC StaticFifo<T, N> with atomic release/acquire
// indices and drop / high-watermark tracking (ISR -> Task safe).
// ---------------------------------------------------------------------------

template <typename T, std::size_t N>
class StaticFifo {
    static_assert(N > 0u && (N & (N - 1u)) == 0u && N < (std::uint64_t{1} << 31));
    static_assert(std::is_trivially_copyable_v<T>);
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free);

public:
    static constexpr std::size_t kCapacity = N;

    void reset_for_wrap_test(std::uint32_t initial_index) noexcept {
        write_.store(initial_index, std::memory_order_relaxed);
        read_.store(initial_index, std::memory_order_relaxed);
        pushed_.store(0u, std::memory_order_relaxed);
        popped_.store(0u, std::memory_order_relaxed);
        dropped_.store(0u, std::memory_order_relaxed);
        high_watermark_.store(0u, std::memory_order_relaxed);
    }

    bool try_push(const T& item) noexcept {
        const std::uint32_t w   = write_.load(std::memory_order_relaxed);
        const std::uint32_t r   = read_.load(std::memory_order_acquire);
        const std::uint32_t occ = static_cast<std::uint32_t>(w - r);
        if (occ >= N) {
            dropped_.fetch_add(1u, std::memory_order_relaxed);
            return false;
        }
        buf_[w & (N - 1u)] = item;
        write_.store(w + 1u, std::memory_order_release);
        pushed_.fetch_add(1u, std::memory_order_relaxed);
        const std::uint32_t new_occ = occ + 1u;
        const std::uint32_t cur_hwm = high_watermark_.load(std::memory_order_relaxed);
        if (new_occ > cur_hwm) {
            high_watermark_.store(new_occ, std::memory_order_relaxed);
        }
        return true;
    }

    bool try_pop(T& out) noexcept {
        const std::uint32_t r = read_.load(std::memory_order_relaxed);
        const std::uint32_t w = write_.load(std::memory_order_acquire);
        if (r == w) return false;
        out = buf_[r & (N - 1u)];
        read_.store(r + 1u, std::memory_order_release);
        popped_.fetch_add(1u, std::memory_order_relaxed);
        return true;
    }

    std::uint32_t size() const noexcept {
        return static_cast<std::uint32_t>(
            write_.load(std::memory_order_acquire) - read_.load(std::memory_order_acquire));
    }
    std::uint32_t pushed() const noexcept { return pushed_.load(std::memory_order_relaxed); }
    std::uint32_t popped() const noexcept { return popped_.load(std::memory_order_relaxed); }
    std::uint32_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }
    std::uint32_t high_watermark() const noexcept { return high_watermark_.load(std::memory_order_relaxed); }
    bool empty() const noexcept { return size() == 0u; }
    bool full() const noexcept { return size() >= N; }
    void clear() noexcept {
        read_.store(write_.load(std::memory_order_acquire), std::memory_order_release);
    }

private:
    std::array<T, N> buf_{};
    std::atomic<std::uint32_t> write_{0};
    std::atomic<std::uint32_t> read_{0};
    std::atomic<std::uint32_t> pushed_{0};
    std::atomic<std::uint32_t> popped_{0};
    std::atomic<std::uint32_t> dropped_{0};
    std::atomic<std::uint32_t> high_watermark_{0};
};

// ---------------------------------------------------------------------------
// Framed SPSC byte ring for variable-length binary log records (Audit F-07)
// Single producer, single consumer; power-of-two capacity; uint32_t wrap-safe.
// ---------------------------------------------------------------------------

struct LogRecordHeader {
    std::uint16_t record_type{0};
    std::uint16_t payload_len{0};
    std::uint32_t sequence{0};
    domain::TimeUs timestamp_us{0};
};
static_assert(std::is_trivially_copyable_v<LogRecordHeader>);
static_assert(sizeof(LogRecordHeader) == 16u);

template <std::size_t Capacity>
class FramedSpscByteRing {
    static_assert(Capacity >= 64u && (Capacity & (Capacity - 1u)) == 0u &&
                  Capacity < (std::uint64_t{1} << 31));
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free);

public:
    static constexpr std::size_t kCapacity = Capacity;

    FramedSpscByteRing() = default;
    FramedSpscByteRing(const FramedSpscByteRing&) = delete;
    FramedSpscByteRing& operator=(const FramedSpscByteRing&) = delete;

    void reset_for_wrap_test(std::uint32_t initial_index) noexcept {
        write_.store(initial_index, std::memory_order_relaxed);
        read_.store(initial_index, std::memory_order_relaxed);
        next_seq_ = 0u;
        pushed_records_.store(0u, std::memory_order_relaxed);
        dropped_records_.store(0u, std::memory_order_relaxed);
        dropped_bytes_.store(0u, std::memory_order_relaxed);
        high_watermark_.store(0u, std::memory_order_relaxed);
    }

    bool try_push_record(std::uint16_t record_type,
                         domain::TimeUs timestamp_us,
                         const void* payload,
                         std::uint16_t payload_len) noexcept {
        const std::uint32_t total =
            static_cast<std::uint32_t>(sizeof(LogRecordHeader)) + payload_len;
        if (total > Capacity) {
            dropped_records_.fetch_add(1u, std::memory_order_relaxed);
            dropped_bytes_.fetch_add(total, std::memory_order_relaxed);
            ++next_seq_;
            return false;
        }
        const std::uint32_t w = write_.load(std::memory_order_relaxed);
        const std::uint32_t r = read_.load(std::memory_order_acquire);
        const std::uint32_t used = static_cast<std::uint32_t>(w - r);
        if ((Capacity - used) < total) {
            dropped_records_.fetch_add(1u, std::memory_order_relaxed);
            dropped_bytes_.fetch_add(total, std::memory_order_relaxed);
            ++next_seq_; // Explicit sequence gap for post-flight replay decoder
            return false;
        }

        const LogRecordHeader hdr{record_type, payload_len, next_seq_++, timestamp_us};
        write_bytes(w, &hdr, sizeof(hdr));
        if (payload_len > 0u && payload != nullptr) {
            write_bytes(w + static_cast<std::uint32_t>(sizeof(hdr)), payload, payload_len);
        }
        const std::uint32_t new_used = used + total;
        const std::uint32_t prev_hwm = high_watermark_.load(std::memory_order_relaxed);
        if (new_used > prev_hwm) {
            high_watermark_.store(new_used, std::memory_order_relaxed);
        }
        pushed_records_.fetch_add(1u, std::memory_order_relaxed);
        write_.store(w + total, std::memory_order_release);
        return true;
    }

    bool try_pop_record(LogRecordHeader& out_hdr,
                        void* payload_buf,
                        std::uint16_t max_payload_len) noexcept {
        const std::uint32_t r = read_.load(std::memory_order_relaxed);
        const std::uint32_t w = write_.load(std::memory_order_acquire);
        const std::uint32_t avail = static_cast<std::uint32_t>(w - r);
        if (avail < sizeof(LogRecordHeader)) return false;

        LogRecordHeader hdr{};
        read_bytes(r, &hdr, sizeof(hdr));
        const std::uint32_t total =
            static_cast<std::uint32_t>(sizeof(LogRecordHeader)) + hdr.payload_len;
        if (avail < total || hdr.payload_len > max_payload_len) return false;

        if (hdr.payload_len > 0u && payload_buf != nullptr) {
            read_bytes(r + static_cast<std::uint32_t>(sizeof(hdr)), payload_buf, hdr.payload_len);
        }
        out_hdr = hdr;
        read_.store(r + total, std::memory_order_release);
        return true;
    }

    std::uint32_t used_bytes() const noexcept {
        return static_cast<std::uint32_t>(
            write_.load(std::memory_order_acquire) - read_.load(std::memory_order_acquire));
    }
    std::uint32_t pushed_records() const noexcept {
        return pushed_records_.load(std::memory_order_relaxed);
    }
    std::uint32_t dropped_records() const noexcept {
        return dropped_records_.load(std::memory_order_relaxed);
    }
    std::uint32_t dropped_bytes() const noexcept {
        return dropped_bytes_.load(std::memory_order_relaxed);
    }
    std::uint32_t high_watermark() const noexcept {
        return high_watermark_.load(std::memory_order_relaxed);
    }

private:
    static constexpr std::uint32_t kMask = static_cast<std::uint32_t>(Capacity - 1u);

    void write_bytes(std::uint32_t pos, const void* src, std::size_t n) noexcept {
        const auto* bytes = static_cast<const std::uint8_t*>(src);
        for (std::size_t i = 0; i < n; ++i) {
            buf_[(pos + static_cast<std::uint32_t>(i)) & kMask] = bytes[i];
        }
    }

    void read_bytes(std::uint32_t pos, void* dst, std::size_t n) const noexcept {
        auto* bytes = static_cast<std::uint8_t*>(dst);
        for (std::size_t i = 0; i < n; ++i) {
            bytes[i] = buf_[(pos + static_cast<std::uint32_t>(i)) & kMask];
        }
    }

    std::array<std::uint8_t, Capacity> buf_{};
    alignas(32) std::atomic<std::uint32_t> write_{0};
    alignas(32) std::atomic<std::uint32_t> read_{0};
    std::uint32_t next_seq_{0};
    std::atomic<std::uint32_t> pushed_records_{0};
    std::atomic<std::uint32_t> dropped_records_{0};
    std::atomic<std::uint32_t> dropped_bytes_{0};
    std::atomic<std::uint32_t> high_watermark_{0};
};

// ---------------------------------------------------------------------------
// Compact Attitude History Ring for M04 tilted-ray projection (Audit F-13)
// ---------------------------------------------------------------------------

struct AttitudeStamp {
    domain::TimeUs sample_time_us{0};
    domain::Quatf att_body_to_ned{};
    float yaw_rad{0.0f};
};

template <std::size_t N = 16u>
class AttitudeHistoryRing {
    static_assert(N > 0u && (N & (N - 1u)) == 0u);
public:
    void push(const AttitudeStamp& s) noexcept {
        entries_[head_ & (N - 1u)] = s;
        ++head_;
        if (count_ < N) ++count_;
    }

    bool lookup_nearest(domain::TimeUs t_us,
                        AttitudeStamp& out,
                        domain::TimeUs max_delta_us = 25'000u) const noexcept {
        if (count_ == 0u) return false;
        domain::TimeUs best_diff = UINT64_MAX;
        std::size_t best_idx = 0u;
        for (std::size_t i = 0; i < count_; ++i) {
            const std::size_t idx = (head_ - 1u - i) & (N - 1u);
            const domain::TimeUs ts = entries_[idx].sample_time_us;
            const domain::TimeUs diff = (ts >= t_us) ? (ts - t_us) : (t_us - ts);
            if (diff < best_diff) {
                best_diff = diff;
                best_idx = idx;
            }
        }
        if (best_diff > max_delta_us) return false;
        out = entries_[best_idx];
        return true;
    }

private:
    std::array<AttitudeStamp, N> entries_{};
    std::size_t head_{0};
    std::size_t count_{0};
};

// ---------------------------------------------------------------------------
// Fixed-size buffer pool with explicit DMA/Storage ownership state machine
// Models the 4 x 16 KiB camera chunk pool (architecture.md §9):
//   Free -> Filling (device owns) -> Ready -> Writing (storage owns) -> Free
//   Filling + timeout -> CancelPending -> Free ONLY after confirmed release!
// ---------------------------------------------------------------------------

enum class BufferSlotState : std::uint8_t {
    Free          = 0,
    Filling       = 1,
    Ready         = 2,
    Writing       = 3,
    CancelPending = 4
};

template <std::size_t BlockSize, std::size_t BlockCount>
class FixedBufferPool {
    static_assert(BlockSize > 0u && BlockCount > 0u);

public:
    static constexpr std::size_t kBlockSize  = BlockSize;
    static constexpr std::size_t kBlockCount = BlockCount;

    bool acquire_for_device(std::size_t& slot_idx) noexcept {
        for (std::size_t i = 0; i < BlockCount; ++i) {
            if (state_[i] == BufferSlotState::Free) {
                state_[i] = BufferSlotState::Filling;
                used_len_[i] = 0u;
                slot_idx = i;
                ++acquires_;
                return true;
            }
        }
        ++acquire_failures_;
        return false;
    }

    bool mark_ready(std::size_t slot_idx, std::size_t valid_bytes) noexcept {
        if (slot_idx >= BlockCount || valid_bytes > BlockSize) return false;
        if (state_[slot_idx] != BufferSlotState::Filling) return false;
        used_len_[slot_idx] = valid_bytes;
        state_[slot_idx] = BufferSlotState::Ready;
        return true;
    }

    bool claim_for_storage(std::size_t& slot_idx) noexcept {
        for (std::size_t i = 0; i < BlockCount; ++i) {
            if (state_[i] == BufferSlotState::Ready) {
                state_[i] = BufferSlotState::Writing;
                slot_idx = i;
                return true;
            }
        }
        return false;
    }

    bool complete_storage(std::size_t slot_idx) noexcept {
        if (slot_idx >= BlockCount || state_[slot_idx] != BufferSlotState::Writing) return false;
        used_len_[slot_idx] = 0u;
        state_[slot_idx] = BufferSlotState::Free;
        return true;
    }

    // Timeout during device fill: CANNOT reuse until hardware confirms cancellation!
    bool request_cancel(std::size_t slot_idx) noexcept {
        if (slot_idx >= BlockCount || state_[slot_idx] != BufferSlotState::Filling) return false;
        state_[slot_idx] = BufferSlotState::CancelPending;
        ++cancellations_;
        return true;
    }

    bool confirm_cancel_release(std::size_t slot_idx) noexcept {
        if (slot_idx >= BlockCount || state_[slot_idx] != BufferSlotState::CancelPending) return false;
        used_len_[slot_idx] = 0u;
        state_[slot_idx] = BufferSlotState::Free;
        return true;
    }

    std::uint8_t* data(std::size_t slot_idx) noexcept {
        return (slot_idx < BlockCount) ? blocks_[slot_idx].data() : nullptr;
    }
    const std::uint8_t* data(std::size_t slot_idx) const noexcept {
        return (slot_idx < BlockCount) ? blocks_[slot_idx].data() : nullptr;
    }
    std::size_t valid_bytes(std::size_t slot_idx) const noexcept {
        return (slot_idx < BlockCount) ? used_len_[slot_idx] : 0u;
    }
    BufferSlotState slot_state(std::size_t slot_idx) const noexcept {
        return (slot_idx < BlockCount) ? state_[slot_idx] : BufferSlotState::CancelPending;
    }
    std::uint32_t acquire_failures() const noexcept { return acquire_failures_; }
    std::uint32_t cancellations() const noexcept { return cancellations_; }

private:
    alignas(32) std::array<std::array<std::uint8_t, BlockSize>, BlockCount> blocks_{};
    std::array<BufferSlotState, BlockCount> state_{};
    std::array<std::size_t, BlockCount> used_len_{};
    std::uint32_t acquires_{0};
    std::uint32_t acquire_failures_{0};
    std::uint32_t cancellations_{0};
};

} // namespace uav::runtime
