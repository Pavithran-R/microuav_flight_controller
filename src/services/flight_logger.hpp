#pragma once

#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"
#include "runtime/virtual_scheduler.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#if !defined(UAV_NO_HOST_IO) && !defined(__arm__) && !defined(__thumb__)
#include <cstdio>
#endif

namespace uav::services {

// ---------------------------------------------------------------------------
// Phase 12: Portable Structured Binary Flight Logger & Replay Wire Format
//
// Design invariants:
//  - Zero simulation includes, zero heap allocation in core encoder/decoder,
//    -fno-exceptions -fno-rtti clean for both host x86_64 and ARM Cortex-M7.
//  - Explicit little-endian byte packing/unpacking for every field — NEVER
//    raw compiler-padded struct dumps (ABI & endianness independent).
//  - Standard IEEE 802.3 CRC-32 (polynomial 0xEDB88320, matching Python
//    zlib.crc32) covering both the file header and every record frame
//    (16-byte record header + variable payload).
//  - Ground truth (LogRecordType::GroundTruth) is written ONLY to a separate
//    simulation-truth file, never mixed into the onboard flight log.
// ---------------------------------------------------------------------------

inline constexpr std::array<char, 8u> kLogMagic{{
    'U', 'A', 'V', 'L', 'O', 'G', '0', '2'
}};
inline constexpr std::uint16_t kSchemaVersion    = 2u;
inline constexpr std::uint16_t kFlagFlightLog    = 0x0001u;
inline constexpr std::uint16_t kFlagGroundTruth  = 0x0002u;

// Wire-format byte sizes (explicit little-endian packing, zero struct padding).
// File header: 32-byte fixed metadata body + 4-byte trailing IEEE CRC-32 = 36 B.
inline constexpr std::size_t kFileHeaderBodyBytes        = 32u;
inline constexpr std::size_t kFileHeaderBytes            = 36u;
inline constexpr std::size_t kRecordHeaderBytes          = 16u;
inline constexpr std::size_t kRecordTrailerBytes         = 4u;
inline constexpr std::size_t kRecordOverheadBytes        = kRecordHeaderBytes + kRecordTrailerBytes;
inline constexpr std::size_t kMaxPayloadBytes            = 128u;
inline constexpr std::size_t kMaxFrameBytes              = kRecordOverheadBytes + kMaxPayloadBytes;

inline constexpr std::size_t kImuInputPayloadBytes       = 32u;
inline constexpr std::size_t kAidingInputPayloadBytes    = 36u;
inline constexpr std::size_t kRangeInputPayloadBytes     = 80u;
inline constexpr std::size_t kStateEstimatePayloadBytes  = 64u;
inline constexpr std::size_t kModeTransitionPayloadBytes = 16u;
inline constexpr std::size_t kControlOutputPayloadBytes  = 28u;
inline constexpr std::size_t kTaskExecPayloadBytes       = 32u;
inline constexpr std::size_t kFaultEventPayloadBytes     = 16u;
inline constexpr std::size_t kCommDiagPayloadBytes       = 28u;
inline constexpr std::size_t kGroundTruthPayloadBytes    = 49u;

enum class LogRecordType : std::uint16_t {
    ImuInput       = 1u,
    AidingInput    = 2u,
    RangeInput     = 3u,
    StateEstimate  = 4u,
    ModeTransition = 5u,
    ControlOutput  = 6u,
    TaskExecRecord = 7u,
    FaultEvent     = 8u,
    CommDiag       = 9u,
    GroundTruth    = 10u
};

inline const char* record_type_name(LogRecordType type) noexcept {
    switch (type) {
        case LogRecordType::ImuInput:       return "ImuInput";
        case LogRecordType::AidingInput:    return "AidingInput";
        case LogRecordType::RangeInput:     return "RangeInput";
        case LogRecordType::StateEstimate:  return "StateEstimate";
        case LogRecordType::ModeTransition: return "ModeTransition";
        case LogRecordType::ControlOutput:  return "ControlOutput";
        case LogRecordType::TaskExecRecord: return "TaskExecRecord";
        case LogRecordType::FaultEvent:     return "FaultEvent";
        case LogRecordType::CommDiag:       return "CommDiag";
        case LogRecordType::GroundTruth:    return "GroundTruth";
    }
    return "Unknown";
}

enum class DecodeStatus : std::uint8_t {
    Ok = 0u,
    EndOfFile,
    BufferTooSmall,
    BadMagic,
    UnsupportedSchema,
    CrcMismatch,
    InvalidLength,
    InvalidType,
    IoError
};

inline const char* decode_status_name(DecodeStatus st) noexcept {
    switch (st) {
        case DecodeStatus::Ok:                return "OK";
        case DecodeStatus::EndOfFile:         return "END_OF_FILE";
        case DecodeStatus::BufferTooSmall:    return "BUFFER_TOO_SMALL";
        case DecodeStatus::BadMagic:          return "BAD_MAGIC";
        case DecodeStatus::UnsupportedSchema: return "UNSUPPORTED_SCHEMA";
        case DecodeStatus::CrcMismatch:       return "CRC_MISMATCH";
        case DecodeStatus::InvalidLength:     return "INVALID_LENGTH";
        case DecodeStatus::InvalidType:       return "INVALID_TYPE";
        case DecodeStatus::IoError:           return "IO_ERROR";
    }
    return "UNKNOWN";
}

// ---------------------------------------------------------------------------
// Portable Explicit Little-Endian Byte Packing / Unpacking
// ---------------------------------------------------------------------------

namespace le {

inline void put_u8(std::uint8_t* dst, std::size_t& off, std::uint8_t v) noexcept {
    dst[off++] = v;
}

inline void put_u16(std::uint8_t* dst, std::size_t& off, std::uint16_t v) noexcept {
    dst[off++] = static_cast<std::uint8_t>(v & 0xFFu);
    dst[off++] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
}

inline void put_i16(std::uint8_t* dst, std::size_t& off, std::int16_t v) noexcept {
    put_u16(dst, off, static_cast<std::uint16_t>(v));
}

inline void put_u32(std::uint8_t* dst, std::size_t& off, std::uint32_t v) noexcept {
    dst[off++] = static_cast<std::uint8_t>(v & 0xFFu);
    dst[off++] = static_cast<std::uint8_t>((v >> 8u) & 0xFFu);
    dst[off++] = static_cast<std::uint8_t>((v >> 16u) & 0xFFu);
    dst[off++] = static_cast<std::uint8_t>((v >> 24u) & 0xFFu);
}

inline void put_u64(std::uint8_t* dst, std::size_t& off, std::uint64_t v) noexcept {
    for (unsigned shift = 0u; shift < 64u; shift += 8u) {
        dst[off++] = static_cast<std::uint8_t>((v >> shift) & 0xFFu);
    }
}

inline void put_f32(std::uint8_t* dst, std::size_t& off, float v) noexcept {
    static_assert(sizeof(float) == sizeof(std::uint32_t));
    std::uint32_t bits = 0u;
    std::memcpy(&bits, &v, sizeof(bits));
    put_u32(dst, off, bits);
}

inline std::uint8_t get_u8(const std::uint8_t* src, std::size_t& off) noexcept {
    return src[off++];
}

inline std::uint16_t get_u16(const std::uint8_t* src, std::size_t& off) noexcept {
    const std::uint16_t b0 = static_cast<std::uint16_t>(src[off]);
    const std::uint16_t b1 = static_cast<std::uint16_t>(src[off + 1u]);
    off += 2u;
    return static_cast<std::uint16_t>(b0 | static_cast<std::uint16_t>(b1 << 8u));
}

inline std::int16_t get_i16(const std::uint8_t* src, std::size_t& off) noexcept {
    return static_cast<std::int16_t>(get_u16(src, off));
}

inline std::uint32_t get_u32(const std::uint8_t* src, std::size_t& off) noexcept {
    const std::uint32_t b0 = static_cast<std::uint32_t>(src[off]);
    const std::uint32_t b1 = static_cast<std::uint32_t>(src[off + 1u]);
    const std::uint32_t b2 = static_cast<std::uint32_t>(src[off + 2u]);
    const std::uint32_t b3 = static_cast<std::uint32_t>(src[off + 3u]);
    off += 4u;
    return b0 | (b1 << 8u) | (b2 << 16u) | (b3 << 24u);
}

inline std::uint64_t get_u64(const std::uint8_t* src, std::size_t& off) noexcept {
    std::uint64_t v = 0u;
    for (unsigned i = 0u; i < 8u; ++i) {
        v |= (static_cast<std::uint64_t>(src[off + i]) << (i * 8u));
    }
    off += 8u;
    return v;
}

inline float get_f32(const std::uint8_t* src, std::size_t& off) noexcept {
    static_assert(sizeof(float) == sizeof(std::uint32_t));
    const std::uint32_t bits = get_u32(src, off);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

} // namespace le

// ---------------------------------------------------------------------------
// IEEE 802.3 CRC-32 (Bitwise, Zero Table RAM, Matches Python zlib.crc32)
// ---------------------------------------------------------------------------

inline std::uint32_t crc32_update(std::uint32_t crc_state,
                                  const std::uint8_t* data,
                                  std::size_t len) noexcept {
    if (data == nullptr || len == 0u) {
        return crc_state;
    }
    std::uint32_t c = crc_state ^ 0xFFFFFFFFu;
    for (std::size_t i = 0u; i < len; ++i) {
        c ^= static_cast<std::uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const std::uint32_t mask = static_cast<std::uint32_t>(-(static_cast<std::int32_t>(c & 1u)));
            c = (c >> 1u) ^ (0xEDB88320u & mask);
        }
    }
    return c ^ 0xFFFFFFFFu;
}

inline std::uint32_t crc32(const std::uint8_t* data, std::size_t len) noexcept {
    return crc32_update(0u, data, len);
}

// Deterministic hash of SystemConfig over explicit little-endian field bytes
// (never hashes raw compiler padding bytes).
inline std::uint32_t hash_config(const domain::SystemConfig& cfg) noexcept {
    std::array<std::uint8_t, 128u> buf{};
    std::size_t off = 0u;
    le::put_u32(buf.data(), off, cfg.schema_version);
    le::put_u64(buf.data(), off, cfg.release_grid_us);
    le::put_u64(buf.data(), off, cfg.estimator.horizon_delay_us);
    le::put_u64(buf.data(), off, cfg.estimator.max_aiding_lag_us);
    le::put_u32(buf.data(), off, cfg.estimator.max_mag_unaided_ms);
    le::put_f32(buf.data(), off, cfg.estimator.terrain_step_threshold_m);
    le::put_f32(buf.data(), off, cfg.estimator.mag_field_norm_tol);
    le::put_f32(buf.data(), off, cfg.avoidance.vehicle_margin_m);
    le::put_f32(buf.data(), off, cfg.avoidance.reaction_delay_s);
    le::put_f32(buf.data(), off, cfg.avoidance.conservative_decel_mps2);
    le::put_u64(buf.data(), off, cfg.avoidance.clearance_max_age_us);
    le::put_f32(buf.data(), off, cfg.avoidance.max_cruise_speed_mps);
    le::put_f32(buf.data(), off, cfg.mission.max_corridor_radius_m);
    le::put_f32(buf.data(), off, cfg.mission.min_altitude_agl_m);
    le::put_f32(buf.data(), off, cfg.mission.max_altitude_agl_m);
    le::put_f32(buf.data(), off, cfg.mission.max_route_extent_m);
    le::put_u64(buf.data(), off, cfg.supervisor.link_loss_timeout_us);
    le::put_u64(buf.data(), off, cfg.supervisor.max_hold_duration_us);
    le::put_f32(buf.data(), off, cfg.supervisor.battery_warning_pct);
    le::put_f32(buf.data(), off, cfg.supervisor.battery_critical_pct);
    return crc32(buf.data(), off);
}

// ---------------------------------------------------------------------------
// Structured Record Definitions (Host & Embedded Portable Plain Data)
// ---------------------------------------------------------------------------

struct LogFileHeader {
    std::array<char, 8u> magic{kLogMagic};
    std::uint16_t schema_version{kSchemaVersion};
    std::uint16_t flags{kFlagFlightLog};
    std::uint32_t config_hash{0u};
    std::uint32_t prng_seed{0u};
    std::uint32_t build_id{0u};
    domain::TimeUs start_time_us{0u};
    std::uint32_t header_crc32{0u};
};

struct FrameHeader {
    LogRecordType record_type{LogRecordType::ImuInput};
    std::uint16_t payload_len{0u};
    std::uint32_t sequence{0u};
    domain::TimeUs timestamp_us{0u};
};

struct StateEstimateRecord {
    domain::TimeUs timestamp_us{0u};
    float pos_ned_m[3]{0.0f, 0.0f, 0.0f};
    float vel_ned_mps[3]{0.0f, 0.0f, 0.0f};
    float quat[4]{1.0f, 0.0f, 0.0f, 0.0f}; // Hamilton (w, x, y, z)
    float h_agl_m{0.0f};
    float h_terrain_m{0.0f};
    std::uint32_t capabilities{0u};
    std::uint32_t state_reset_epoch{0u};

    static StateEstimateRecord from_vehicle_state(const domain::VehicleState& s) noexcept {
        StateEstimateRecord r{};
        r.timestamp_us      = s.header.publish_time_us;
        r.pos_ned_m[0]      = s.pos_ned_m.x;
        r.pos_ned_m[1]      = s.pos_ned_m.y;
        r.pos_ned_m[2]      = s.pos_ned_m.z;
        r.vel_ned_mps[0]    = s.vel_ned_mps.x;
        r.vel_ned_mps[1]    = s.vel_ned_mps.y;
        r.vel_ned_mps[2]    = s.vel_ned_mps.z;
        r.quat[0]           = s.att_body_to_ned.w;
        r.quat[1]           = s.att_body_to_ned.x;
        r.quat[2]           = s.att_body_to_ned.y;
        r.quat[3]           = s.att_body_to_ned.z;
        r.h_agl_m           = s.h_agl_m;
        r.h_terrain_m       = s.h_terrain_m;
        r.capabilities      = s.capabilities;
        r.state_reset_epoch = s.state_reset_epoch;
        return r;
    }
};

struct ModeTransitionRecord {
    domain::TimeUs timestamp_us{0u};
    std::uint32_t mode_epoch{0u};
    domain::FlightMode mode{domain::FlightMode::Initializing};
    std::uint8_t armed_permitted{0u};
    std::uint8_t mission_permitted{0u};
    std::uint8_t fault_code{0u};

    static ModeTransitionRecord from_mode_directive(const domain::ModeDirective& m) noexcept {
        ModeTransitionRecord r{};
        r.timestamp_us      = m.header.publish_time_us;
        r.mode_epoch        = m.mode_epoch;
        r.mode              = m.mode;
        r.armed_permitted   = m.armed_permitted;
        r.mission_permitted = m.mission_permitted;
        r.fault_code        = m.fault_code;
        return r;
    }
};

struct ControlOutputRecord {
    domain::TimeUs timestamp_us{0u};
    float motor_cmd[4]{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t saturated_axes{0u};
    domain::Reject last_reject{domain::Reject::None};
    std::uint8_t fallback_active{0u};
    std::uint8_t armed_output_active{0u};

    static ControlOutputRecord from_control_status(const domain::ControlStatus& c) noexcept {
        ControlOutputRecord r{};
        r.timestamp_us        = c.header.publish_time_us;
        r.motor_cmd[0]        = c.motor_cmd[0];
        r.motor_cmd[1]        = c.motor_cmd[1];
        r.motor_cmd[2]        = c.motor_cmd[2];
        r.motor_cmd[3]        = c.motor_cmd[3];
        r.saturated_axes      = c.saturated_axes;
        r.last_reject         = c.last_reject;
        r.fallback_active     = c.fallback_active;
        r.armed_output_active = c.armed_output_active;
        return r;
    }
};

struct TaskExecLogRecord {
    std::uint8_t task_id{0u};
    std::uint8_t deadline_missed{0u};
    std::uint32_t release_gen{0u};
    domain::TimeUs release_us{0u};
    domain::TimeUs start_us{0u};
    domain::TimeUs finish_us{0u};

    static TaskExecLogRecord from_trace(const runtime::TraceRecord& tr) noexcept {
        TaskExecLogRecord r{};
        r.task_id         = static_cast<std::uint8_t>(tr.id);
        r.deadline_missed = tr.deadline_missed;
        r.release_gen     = tr.release_gen;
        r.release_us      = tr.release_time_us;
        r.start_us        = tr.start_time_us;
        r.finish_us       = tr.finish_time_us;
        return r;
    }
};

struct FaultEventRecord {
    domain::TimeUs timestamp_us{0u};
    domain::SourceId source{domain::SourceId::Unknown};
    std::uint8_t severity{0u};
    std::uint16_t event_code{0u};
    std::uint32_t detail_u32{0u};
};

struct CommDiagRecord {
    domain::TimeUs timestamp_us{0u};
    std::uint32_t imu_drops{0u};
    std::uint32_t log_drops{0u};
    std::uint32_t log_hwm{0u};
    domain::TimeUs max_clr_age_us{0u};
};

// Written ONLY to the separate simulation ground-truth binary file.
struct GroundTruthRecord {
    domain::TimeUs timestamp_us{0u};
    float pos_ned_m[3]{0.0f, 0.0f, 0.0f};
    float vel_ned_mps[3]{0.0f, 0.0f, 0.0f};
    float roll_rad{0.0f};
    float pitch_rad{0.0f};
    float yaw_rad{0.0f};
    float agl_m{0.0f};
    std::uint8_t collided{0u};
};

// ---------------------------------------------------------------------------
// File Header & Record Frame Encoders / Decoders (Zero Heap)
// ---------------------------------------------------------------------------

inline std::size_t encode_file_header(const LogFileHeader& hdr,
                                      std::uint8_t* out,
                                      std::size_t cap) noexcept {
    if (out == nullptr || cap < kFileHeaderBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    for (std::size_t i = 0u; i < 8u; ++i) {
        le::put_u8(out, off, static_cast<std::uint8_t>(hdr.magic[i]));
    }
    le::put_u16(out, off, hdr.schema_version);
    le::put_u16(out, off, hdr.flags);
    le::put_u32(out, off, hdr.config_hash);
    le::put_u32(out, off, hdr.prng_seed);
    le::put_u32(out, off, hdr.build_id);
    le::put_u64(out, off, hdr.start_time_us);
    // off == kFileHeaderBodyBytes (32)
    const std::uint32_t hcrc = crc32(out, kFileHeaderBodyBytes);
    le::put_u32(out, off, hcrc);
    return off;
}

inline DecodeStatus decode_file_header(const std::uint8_t* in,
                                       std::size_t len,
                                       LogFileHeader& out) noexcept {
    if (in == nullptr || len < kFileHeaderBytes) {
        return DecodeStatus::BufferTooSmall;
    }
    std::size_t off = 0u;
    LogFileHeader h{};
    for (std::size_t i = 0u; i < 8u; ++i) {
        h.magic[i] = static_cast<char>(le::get_u8(in, off));
    }
    if (h.magic != kLogMagic) {
        return DecodeStatus::BadMagic;
    }
    h.schema_version = le::get_u16(in, off);
    h.flags          = le::get_u16(in, off);
    h.config_hash    = le::get_u32(in, off);
    h.prng_seed      = le::get_u32(in, off);
    h.build_id       = le::get_u32(in, off);
    h.start_time_us  = le::get_u64(in, off);
    h.header_crc32   = le::get_u32(in, off);

    if (h.schema_version != kSchemaVersion) {
        return DecodeStatus::UnsupportedSchema;
    }
    const std::uint32_t expected_crc = crc32(in, kFileHeaderBodyBytes);
    if (h.header_crc32 != expected_crc) {
        return DecodeStatus::CrcMismatch;
    }
    out = h;
    return DecodeStatus::Ok;
}

inline std::size_t encode_frame(LogRecordType type,
                                std::uint32_t sequence,
                                domain::TimeUs timestamp_us,
                                const std::uint8_t* payload,
                                std::uint16_t payload_len,
                                std::uint8_t* out,
                                std::size_t cap) noexcept {
    const std::size_t total = kRecordOverheadBytes + static_cast<std::size_t>(payload_len);
    if (out == nullptr || cap < total || payload_len > kMaxPayloadBytes) {
        return 0u;
    }
    if (payload_len > 0u && payload == nullptr) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u16(out, off, static_cast<std::uint16_t>(type));
    le::put_u16(out, off, payload_len);
    le::put_u32(out, off, sequence);
    le::put_u64(out, off, timestamp_us);
    if (payload_len > 0u) {
        std::memcpy(out + off, payload, payload_len);
        off += payload_len;
    }
    const std::uint32_t frame_crc = crc32(out, off);
    le::put_u32(out, off, frame_crc);
    return off;
}

inline DecodeStatus decode_frame(const std::uint8_t* in,
                                 std::size_t len,
                                 FrameHeader& out_hdr,
                                 std::uint8_t* out_payload,
                                 std::size_t out_payload_cap,
                                 std::size_t& bytes_consumed) noexcept {
    bytes_consumed = 0u;
    if (in == nullptr || len < kRecordOverheadBytes) {
        return DecodeStatus::BufferTooSmall;
    }
    std::size_t off = 0u;
    const std::uint16_t raw_type = le::get_u16(in, off);
    const std::uint16_t plen     = le::get_u16(in, off);
    const std::uint32_t seq      = le::get_u32(in, off);
    const domain::TimeUs ts_us   = le::get_u64(in, off);

    if (plen > kMaxPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    const std::size_t total = kRecordOverheadBytes + static_cast<std::size_t>(plen);
    if (len < total) {
        return DecodeStatus::BufferTooSmall;
    }
    if (plen > out_payload_cap || (plen > 0u && out_payload == nullptr)) {
        return DecodeStatus::BufferTooSmall;
    }

    const std::size_t crc_input_len = kRecordHeaderBytes + static_cast<std::size_t>(plen);
    std::size_t crc_off = crc_input_len;
    const std::uint32_t stored_crc   = le::get_u32(in, crc_off);
    const std::uint32_t computed_crc = crc32(in, crc_input_len);
    if (stored_crc != computed_crc) {
        return DecodeStatus::CrcMismatch;
    }

    if (raw_type < static_cast<std::uint16_t>(LogRecordType::ImuInput) ||
        raw_type > static_cast<std::uint16_t>(LogRecordType::GroundTruth)) {
        return DecodeStatus::InvalidType;
    }

    if (plen > 0u) {
        std::memcpy(out_payload, in + kRecordHeaderBytes, plen);
    }
    out_hdr.record_type  = static_cast<LogRecordType>(raw_type);
    out_hdr.payload_len  = plen;
    out_hdr.sequence     = seq;
    out_hdr.timestamp_us = ts_us;
    bytes_consumed       = total;
    return DecodeStatus::Ok;
}

// ---------------------------------------------------------------------------
// Per-Record-Type Portable Little-Endian Payload Encoders / Decoders
// ---------------------------------------------------------------------------

// 1. ImuInput (32 B): <Q3h3hhHII
inline std::size_t encode_imu_input(const domain::ImuRawSample& s,
                                    std::uint8_t* out,
                                    std::size_t cap) noexcept {
    if (out == nullptr || cap < kImuInputPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, s.sample_time_us);
    for (int i = 0; i < 3; ++i) le::put_i16(out, off, s.accel_raw[i]);
    for (int i = 0; i < 3; ++i) le::put_i16(out, off, s.gyro_raw[i]);
    le::put_i16(out, off, s.temp_raw);
    le::put_u16(out, off, s.status_flags);
    le::put_u32(out, off, s.sequence);
    le::put_u32(out, off, s.dt_us);
    return off;
}

inline DecodeStatus decode_imu_input(const std::uint8_t* in,
                                     std::size_t len,
                                     domain::ImuRawSample& out) noexcept {
    if (in == nullptr || len != kImuInputPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    domain::ImuRawSample s{};
    s.sample_time_us = le::get_u64(in, off);
    for (int i = 0; i < 3; ++i) s.accel_raw[i] = le::get_i16(in, off);
    for (int i = 0; i < 3; ++i) s.gyro_raw[i]  = le::get_i16(in, off);
    s.temp_raw       = le::get_i16(in, off);
    s.status_flags   = le::get_u16(in, off);
    s.sequence       = le::get_u32(in, off);
    s.dt_us          = le::get_u32(in, off);
    out = s;
    return DecodeStatus::Ok;
}

// 2. AidingInput (36 B): <QQBBHI3f
inline std::size_t encode_aiding_input(const domain::AidingSample& s,
                                       std::uint8_t* out,
                                       std::size_t cap) noexcept {
    if (out == nullptr || cap < kAidingInputPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, s.sample_time_us);
    le::put_u64(out, off, s.publish_time_us);
    le::put_u8(out, off, static_cast<std::uint8_t>(s.kind));
    le::put_u8(out, off, s.valid);
    le::put_u16(out, off, s.quality);
    le::put_u32(out, off, s.dt_us);
    for (int i = 0; i < 3; ++i) le::put_f32(out, off, s.v[i]);
    return off;
}

inline DecodeStatus decode_aiding_input(const std::uint8_t* in,
                                        std::size_t len,
                                        domain::AidingSample& out) noexcept {
    if (in == nullptr || len != kAidingInputPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    domain::AidingSample s{};
    s.sample_time_us  = le::get_u64(in, off);
    s.publish_time_us = le::get_u64(in, off);
    s.kind            = static_cast<domain::AidingKind>(le::get_u8(in, off));
    s.valid           = le::get_u8(in, off);
    s.quality         = le::get_u16(in, off);
    s.dt_us           = le::get_u32(in, off);
    for (int i = 0; i < 3; ++i) s.v[i] = le::get_f32(in, off);
    out = s;
    return DecodeStatus::Ok;
}

// 3. RangeInput (80 B): <QQBBHfff16H16B
inline std::size_t encode_range_input(const domain::RangeObservation& r,
                                      std::uint8_t* out,
                                      std::size_t cap) noexcept {
    if (out == nullptr || cap < kRangeInputPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, r.header.sample_time_us);
    le::put_u64(out, off, r.header.publish_time_us);
    le::put_u8(out, off, r.sensor_index);
    le::put_u8(out, off, r.zone_count);
    le::put_u16(out, off, static_cast<std::uint16_t>(r.header.validity_flags & 0xFFFFu));
    le::put_f32(out, off, r.mount_yaw_rad);
    le::put_f32(out, off, r.mount_pitch_rad);
    le::put_f32(out, off, r.max_range_m);
    for (int i = 0; i < 16; ++i) le::put_u16(out, off, r.range_mm[i]);
    for (int i = 0; i < 16; ++i) le::put_u8(out, off, r.zone_status[i]);
    return off;
}

inline DecodeStatus decode_range_input(const std::uint8_t* in,
                                       std::size_t len,
                                       domain::RangeObservation& out) noexcept {
    if (in == nullptr || len != kRangeInputPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    domain::RangeObservation r{};
    r.header.sample_time_us  = le::get_u64(in, off);
    r.header.publish_time_us = le::get_u64(in, off);
    r.header.frame_id        = domain::FrameId::Sensor;
    r.header.source_id       = domain::SourceId::M01Sensor;
    r.sensor_index           = le::get_u8(in, off);
    r.zone_count             = le::get_u8(in, off);
    r.header.validity_flags  = static_cast<std::uint32_t>(le::get_u16(in, off));
    r.mount_yaw_rad          = le::get_f32(in, off);
    r.mount_pitch_rad        = le::get_f32(in, off);
    r.max_range_m            = le::get_f32(in, off);
    for (int i = 0; i < 16; ++i) r.range_mm[i]    = le::get_u16(in, off);
    for (int i = 0; i < 16; ++i) r.zone_status[i] = le::get_u8(in, off);
    out = r;
    return DecodeStatus::Ok;
}

// 4. StateEstimate (64 B): <Q3f3f4fffII
inline std::size_t encode_state_estimate(const StateEstimateRecord& s,
                                         std::uint8_t* out,
                                         std::size_t cap) noexcept {
    if (out == nullptr || cap < kStateEstimatePayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, s.timestamp_us);
    for (int i = 0; i < 3; ++i) le::put_f32(out, off, s.pos_ned_m[i]);
    for (int i = 0; i < 3; ++i) le::put_f32(out, off, s.vel_ned_mps[i]);
    for (int i = 0; i < 4; ++i) le::put_f32(out, off, s.quat[i]);
    le::put_f32(out, off, s.h_agl_m);
    le::put_f32(out, off, s.h_terrain_m);
    le::put_u32(out, off, s.capabilities);
    le::put_u32(out, off, s.state_reset_epoch);
    return off;
}

inline DecodeStatus decode_state_estimate(const std::uint8_t* in,
                                          std::size_t len,
                                          StateEstimateRecord& out) noexcept {
    if (in == nullptr || len != kStateEstimatePayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    StateEstimateRecord s{};
    s.timestamp_us      = le::get_u64(in, off);
    for (int i = 0; i < 3; ++i) s.pos_ned_m[i]   = le::get_f32(in, off);
    for (int i = 0; i < 3; ++i) s.vel_ned_mps[i] = le::get_f32(in, off);
    for (int i = 0; i < 4; ++i) s.quat[i]        = le::get_f32(in, off);
    s.h_agl_m           = le::get_f32(in, off);
    s.h_terrain_m       = le::get_f32(in, off);
    s.capabilities      = le::get_u32(in, off);
    s.state_reset_epoch = le::get_u32(in, off);
    out = s;
    return DecodeStatus::Ok;
}

// 5. ModeTransition (16 B): <QIBBBB
inline std::size_t encode_mode_transition(const ModeTransitionRecord& m,
                                          std::uint8_t* out,
                                          std::size_t cap) noexcept {
    if (out == nullptr || cap < kModeTransitionPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, m.timestamp_us);
    le::put_u32(out, off, m.mode_epoch);
    le::put_u8(out, off, static_cast<std::uint8_t>(m.mode));
    le::put_u8(out, off, m.armed_permitted);
    le::put_u8(out, off, m.mission_permitted);
    le::put_u8(out, off, m.fault_code);
    return off;
}

inline DecodeStatus decode_mode_transition(const std::uint8_t* in,
                                           std::size_t len,
                                           ModeTransitionRecord& out) noexcept {
    if (in == nullptr || len != kModeTransitionPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    ModeTransitionRecord m{};
    m.timestamp_us      = le::get_u64(in, off);
    m.mode_epoch        = le::get_u32(in, off);
    m.mode              = static_cast<domain::FlightMode>(le::get_u8(in, off));
    m.armed_permitted   = le::get_u8(in, off);
    m.mission_permitted = le::get_u8(in, off);
    m.fault_code        = le::get_u8(in, off);
    out = m;
    return DecodeStatus::Ok;
}

// 6. ControlOutput (28 B): <Q4fBBBB
inline std::size_t encode_control_output(const ControlOutputRecord& c,
                                         std::uint8_t* out,
                                         std::size_t cap) noexcept {
    if (out == nullptr || cap < kControlOutputPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, c.timestamp_us);
    for (int i = 0; i < 4; ++i) le::put_f32(out, off, c.motor_cmd[i]);
    le::put_u8(out, off, c.saturated_axes);
    le::put_u8(out, off, static_cast<std::uint8_t>(c.last_reject));
    le::put_u8(out, off, c.fallback_active);
    le::put_u8(out, off, c.armed_output_active);
    return off;
}

inline DecodeStatus decode_control_output(const std::uint8_t* in,
                                          std::size_t len,
                                          ControlOutputRecord& out) noexcept {
    if (in == nullptr || len != kControlOutputPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    ControlOutputRecord c{};
    c.timestamp_us        = le::get_u64(in, off);
    for (int i = 0; i < 4; ++i) c.motor_cmd[i] = le::get_f32(in, off);
    c.saturated_axes      = le::get_u8(in, off);
    c.last_reject         = static_cast<domain::Reject>(le::get_u8(in, off));
    c.fallback_active     = le::get_u8(in, off);
    c.armed_output_active = le::get_u8(in, off);
    out = c;
    return DecodeStatus::Ok;
}

// 7. TaskExecRecord (32 B): <BBHIQQQ
inline std::size_t encode_task_exec(const TaskExecLogRecord& t,
                                    std::uint8_t* out,
                                    std::size_t cap) noexcept {
    if (out == nullptr || cap < kTaskExecPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u8(out, off, t.task_id);
    le::put_u8(out, off, t.deadline_missed);
    le::put_u16(out, off, 0u);
    le::put_u32(out, off, t.release_gen);
    le::put_u64(out, off, t.release_us);
    le::put_u64(out, off, t.start_us);
    le::put_u64(out, off, t.finish_us);
    return off;
}

inline DecodeStatus decode_task_exec(const std::uint8_t* in,
                                     std::size_t len,
                                     TaskExecLogRecord& out) noexcept {
    if (in == nullptr || len != kTaskExecPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    TaskExecLogRecord t{};
    t.task_id         = le::get_u8(in, off);
    t.deadline_missed = le::get_u8(in, off);
    (void)le::get_u16(in, off); // reserved
    t.release_gen     = le::get_u32(in, off);
    t.release_us      = le::get_u64(in, off);
    t.start_us        = le::get_u64(in, off);
    t.finish_us       = le::get_u64(in, off);
    out = t;
    return DecodeStatus::Ok;
}

// 8. FaultEvent (16 B): <QBBHI
inline std::size_t encode_fault_event(const FaultEventRecord& f,
                                      std::uint8_t* out,
                                      std::size_t cap) noexcept {
    if (out == nullptr || cap < kFaultEventPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, f.timestamp_us);
    le::put_u8(out, off, static_cast<std::uint8_t>(f.source));
    le::put_u8(out, off, f.severity);
    le::put_u16(out, off, f.event_code);
    le::put_u32(out, off, f.detail_u32);
    return off;
}

inline DecodeStatus decode_fault_event(const std::uint8_t* in,
                                       std::size_t len,
                                       FaultEventRecord& out) noexcept {
    if (in == nullptr || len != kFaultEventPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    FaultEventRecord f{};
    f.timestamp_us = le::get_u64(in, off);
    f.source       = static_cast<domain::SourceId>(le::get_u8(in, off));
    f.severity     = le::get_u8(in, off);
    f.event_code   = le::get_u16(in, off);
    f.detail_u32   = le::get_u32(in, off);
    out = f;
    return DecodeStatus::Ok;
}

// 9. CommDiag (28 B): <QIIIQ
inline std::size_t encode_comm_diag(const CommDiagRecord& d,
                                    std::uint8_t* out,
                                    std::size_t cap) noexcept {
    if (out == nullptr || cap < kCommDiagPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, d.timestamp_us);
    le::put_u32(out, off, d.imu_drops);
    le::put_u32(out, off, d.log_drops);
    le::put_u32(out, off, d.log_hwm);
    le::put_u64(out, off, d.max_clr_age_us);
    return off;
}

inline DecodeStatus decode_comm_diag(const std::uint8_t* in,
                                     std::size_t len,
                                     CommDiagRecord& out) noexcept {
    if (in == nullptr || len != kCommDiagPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    CommDiagRecord d{};
    d.timestamp_us   = le::get_u64(in, off);
    d.imu_drops      = le::get_u32(in, off);
    d.log_drops      = le::get_u32(in, off);
    d.log_hwm        = le::get_u32(in, off);
    d.max_clr_age_us = le::get_u64(in, off);
    out = d;
    return DecodeStatus::Ok;
}

// 10. GroundTruth (49 B): <Q3f3fffffB
inline std::size_t encode_ground_truth(const GroundTruthRecord& g,
                                       std::uint8_t* out,
                                       std::size_t cap) noexcept {
    if (out == nullptr || cap < kGroundTruthPayloadBytes) {
        return 0u;
    }
    std::size_t off = 0u;
    le::put_u64(out, off, g.timestamp_us);
    for (int i = 0; i < 3; ++i) le::put_f32(out, off, g.pos_ned_m[i]);
    for (int i = 0; i < 3; ++i) le::put_f32(out, off, g.vel_ned_mps[i]);
    le::put_f32(out, off, g.roll_rad);
    le::put_f32(out, off, g.pitch_rad);
    le::put_f32(out, off, g.yaw_rad);
    le::put_f32(out, off, g.agl_m);
    le::put_u8(out, off, g.collided);
    return off;
}

inline DecodeStatus decode_ground_truth(const std::uint8_t* in,
                                        std::size_t len,
                                        GroundTruthRecord& out) noexcept {
    if (in == nullptr || len != kGroundTruthPayloadBytes) {
        return DecodeStatus::InvalidLength;
    }
    std::size_t off = 0u;
    GroundTruthRecord g{};
    g.timestamp_us = le::get_u64(in, off);
    for (int i = 0; i < 3; ++i) g.pos_ned_m[i]   = le::get_f32(in, off);
    for (int i = 0; i < 3; ++i) g.vel_ned_mps[i] = le::get_f32(in, off);
    g.roll_rad     = le::get_f32(in, off);
    g.pitch_rad    = le::get_f32(in, off);
    g.yaw_rad      = le::get_f32(in, off);
    g.agl_m        = le::get_f32(in, off);
    g.collided     = le::get_u8(in, off);
    out = g;
    return DecodeStatus::Ok;
}

// ---------------------------------------------------------------------------
// Lightweight Host BinaryLogWriter / BinaryLogReader (Zero-Heap Fixed Buffers)
// Guarded so freestanding Cortex-M7 builds exclude stdio cleanly.
// ---------------------------------------------------------------------------

#if !defined(UAV_NO_HOST_IO) && !defined(__arm__) && !defined(__thumb__)

class BinaryLogWriter {
public:
    BinaryLogWriter() noexcept = default;
    ~BinaryLogWriter() noexcept { close(); }

    BinaryLogWriter(const BinaryLogWriter&) = delete;
    BinaryLogWriter& operator=(const BinaryLogWriter&) = delete;

    bool open(const char* path, const LogFileHeader& hdr) noexcept {
        close();
        if (path == nullptr) {
            return false;
        }
        std::array<std::uint8_t, kFileHeaderBytes> hbuf{};
        if (encode_file_header(hdr, hbuf.data(), hbuf.size()) != kFileHeaderBytes) {
            return false;
        }
        fp_ = std::fopen(path, "wb");
        if (fp_ == nullptr) {
            return false;
        }
        if (std::fwrite(hbuf.data(), 1u, kFileHeaderBytes, fp_) != kFileHeaderBytes) {
            close();
            return false;
        }
        next_seq_        = 0u;
        records_written_ = 0u;
        bytes_written_   = kFileHeaderBytes;
        return true;
    }

    void close() noexcept {
        if (fp_ != nullptr) {
            (void)std::fflush(fp_);
            (void)std::fclose(fp_);
            fp_ = nullptr;
        }
    }

    bool is_open() const noexcept { return fp_ != nullptr; }

    bool write_record(LogRecordType type,
                      domain::TimeUs timestamp_us,
                      const std::uint8_t* payload,
                      std::uint16_t payload_len) noexcept {
        if (fp_ == nullptr) {
            return false;
        }
        const std::size_t n = encode_frame(
            type, next_seq_, timestamp_us, payload, payload_len, frame_buf_.data(), frame_buf_.size());
        if (n == 0u) {
            return false;
        }
        if (std::fwrite(frame_buf_.data(), 1u, n, fp_) != n) {
            return false;
        }
        ++next_seq_;
        ++records_written_;
        bytes_written_ += n;
        return true;
    }

    bool write_imu_input(const domain::ImuRawSample& s, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_imu_input(s, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::ImuInput, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_aiding_input(const domain::AidingSample& s, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_aiding_input(s, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::AidingInput, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_range_input(const domain::RangeObservation& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_range_input(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::RangeInput, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_state_estimate(const StateEstimateRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_state_estimate(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::StateEstimate, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_mode_transition(const ModeTransitionRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_mode_transition(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::ModeTransition, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_control_output(const ControlOutputRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_control_output(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::ControlOutput, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_task_exec(const TaskExecLogRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_task_exec(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::TaskExecRecord, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_fault_event(const FaultEventRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_fault_event(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::FaultEvent, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_comm_diag(const CommDiagRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_comm_diag(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::CommDiag, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    bool write_ground_truth(const GroundTruthRecord& r, domain::TimeUs ts_us) noexcept {
        const std::size_t n = encode_ground_truth(r, payload_buf_.data(), payload_buf_.size());
        return (n > 0u) && write_record(LogRecordType::GroundTruth, ts_us,
                                        payload_buf_.data(), static_cast<std::uint16_t>(n));
    }

    std::uint32_t next_sequence() const noexcept { return next_seq_; }
    std::uint64_t records_written() const noexcept { return records_written_; }
    std::uint64_t bytes_written() const noexcept { return bytes_written_; }

private:
    std::FILE* fp_{nullptr};
    std::uint32_t next_seq_{0u};
    std::uint64_t records_written_{0u};
    std::uint64_t bytes_written_{0u};
    std::array<std::uint8_t, kMaxPayloadBytes> payload_buf_{};
    std::array<std::uint8_t, kMaxFrameBytes> frame_buf_{};
};

class BinaryLogReader {
public:
    BinaryLogReader() noexcept = default;
    ~BinaryLogReader() noexcept { close(); }

    BinaryLogReader(const BinaryLogReader&) = delete;
    BinaryLogReader& operator=(const BinaryLogReader&) = delete;

    bool open(const char* path,
              LogFileHeader& out_hdr,
              DecodeStatus* status_out = nullptr) noexcept {
        close();
        if (path == nullptr) {
            if (status_out != nullptr) *status_out = DecodeStatus::IoError;
            return false;
        }
        fp_ = std::fopen(path, "rb");
        if (fp_ == nullptr) {
            if (status_out != nullptr) *status_out = DecodeStatus::IoError;
            return false;
        }
        std::array<std::uint8_t, kFileHeaderBytes> hbuf{};
        if (std::fread(hbuf.data(), 1u, kFileHeaderBytes, fp_) != kFileHeaderBytes) {
            close();
            if (status_out != nullptr) *status_out = DecodeStatus::IoError;
            return false;
        }
        const DecodeStatus st = decode_file_header(hbuf.data(), hbuf.size(), hdr_);
        if (status_out != nullptr) *status_out = st;
        if (st != DecodeStatus::Ok) {
            if (st == DecodeStatus::CrcMismatch) {
                ++crc_errors_;
            }
            close();
            return false;
        }
        out_hdr        = hdr_;
        records_read_  = 0u;
        bytes_read_    = kFileHeaderBytes;
        crc_errors_    = 0u;
        sequence_gaps_ = 0u;
        has_prev_seq_  = false;
        prev_seq_      = 0u;
        return true;
    }

    void close() noexcept {
        if (fp_ != nullptr) {
            (void)std::fclose(fp_);
            fp_ = nullptr;
        }
    }

    bool is_open() const noexcept { return fp_ != nullptr; }

    DecodeStatus read_next(FrameHeader& out_hdr,
                           std::uint8_t* payload_buf,
                           std::size_t payload_cap) noexcept {
        if (fp_ == nullptr) {
            return DecodeStatus::IoError;
        }
        const std::size_t hdr_read = std::fread(frame_buf_.data(), 1u, kRecordHeaderBytes, fp_);
        if (hdr_read == 0u) {
            return DecodeStatus::EndOfFile;
        }
        if (hdr_read != kRecordHeaderBytes) {
            return DecodeStatus::IoError;
        }

        std::size_t off = 2u;
        const std::uint16_t plen = le::get_u16(frame_buf_.data(), off);
        if (plen > kMaxPayloadBytes) {
            return DecodeStatus::InvalidLength;
        }
        const std::size_t rem = static_cast<std::size_t>(plen) + kRecordTrailerBytes;
        if (std::fread(frame_buf_.data() + kRecordHeaderBytes, 1u, rem, fp_) != rem) {
            return DecodeStatus::IoError;
        }

        const std::size_t total = kRecordHeaderBytes + rem;
        bytes_read_ += total;

        std::size_t consumed = 0u;
        const DecodeStatus st = decode_frame(
            frame_buf_.data(), total, out_hdr, payload_buf, payload_cap, consumed);
        if (st == DecodeStatus::CrcMismatch) {
            ++crc_errors_;
            return st;
        }
        if (st != DecodeStatus::Ok) {
            return st;
        }

        if (has_prev_seq_) {
            if (out_hdr.sequence != (prev_seq_ + 1u)) {
                if (out_hdr.sequence > prev_seq_) {
                    sequence_gaps_ += (out_hdr.sequence - prev_seq_ - 1u);
                } else {
                    ++sequence_gaps_;
                }
            }
        }
        prev_seq_     = out_hdr.sequence;
        has_prev_seq_ = true;
        ++records_read_;
        return DecodeStatus::Ok;
    }

    const LogFileHeader& header() const noexcept { return hdr_; }
    std::uint64_t records_read() const noexcept { return records_read_; }
    std::uint64_t bytes_read() const noexcept { return bytes_read_; }
    std::uint64_t crc_errors() const noexcept { return crc_errors_; }
    std::uint64_t sequence_gaps() const noexcept { return sequence_gaps_; }

private:
    std::FILE* fp_{nullptr};
    LogFileHeader hdr_{};
    std::uint64_t records_read_{0u};
    std::uint64_t bytes_read_{0u};
    std::uint64_t crc_errors_{0u};
    std::uint64_t sequence_gaps_{0u};
    std::uint32_t prev_seq_{0u};
    bool has_prev_seq_{false};
    std::array<std::uint8_t, kMaxFrameBytes> frame_buf_{};
};

#endif // !UAV_NO_HOST_IO && !__arm__ && !__thumb__

} // namespace uav::services
