#pragma once

#include "domain/types.hpp"

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace uav::domain {

constexpr TimeUs kAuthorityAgeUs = 100'000u;   // 100 ms supervisor heartbeat limit
constexpr TimeUs kMaxLeaseUs     = 1'000'000u; // 1 s maximum reference lease sanity cap

// ---------------------------------------------------------------------------
// Unified Message & Reference Headers (Audit F-11)
// ---------------------------------------------------------------------------

struct MessageHeader {
    TimeUs sample_time_us{0};
    TimeUs publish_time_us{0};
    std::uint32_t sequence{0};
    std::uint32_t validity_flags{0};
    FrameId frame_id{FrameId::Unknown};
    SourceId source_id{SourceId::Unknown};
    std::uint16_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<MessageHeader>);
static_assert(sizeof(MessageHeader) == 32u);

struct ReferenceHeader {
    MessageHeader header{};
    TimeUs valid_until_us{0};
    std::uint32_t reference_id{0};
    std::uint32_t mode_epoch{0};
    std::uint32_t state_reset_epoch{0};
    std::uint32_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<ReferenceHeader>);
static_assert(sizeof(ReferenceHeader) == 56u);

struct Authority {
    TimeUs published_us{0};
    std::uint32_t mode_epoch{0};
    std::uint32_t capabilities{0};
    FlightMode mode{FlightMode::Initializing};
    bool permitted{false};
    bool initialized{false};
    std::uint8_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<Authority>);

enum class Reject : std::uint8_t {
    None = 0,
    AbortLatched,
    AuthorityUninitialized,
    NotPermitted,
    Invalid,
    ZeroTimestamp,
    Future,
    Expired,
    SourceTooOld,
    LeaseTooLong,
    StaleAuthority,
    ModeMismatch,
    ResetMismatch,
    CapabilityMissing
};

inline const char* reject_name(Reject r) noexcept {
    switch (r) {
        case Reject::None:                   return "NONE";
        case Reject::AbortLatched:           return "ABORT_LATCHED";
        case Reject::AuthorityUninitialized: return "AUTHORITY_UNINITIALIZED";
        case Reject::NotPermitted:           return "NOT_PERMITTED";
        case Reject::Invalid:                return "INVALID";
        case Reject::ZeroTimestamp:          return "ZERO_TIMESTAMP";
        case Reject::Future:                 return "FUTURE_TIMESTAMP";
        case Reject::Expired:                return "EXPIRED";
        case Reject::SourceTooOld:           return "SOURCE_TOO_OLD";
        case Reject::LeaseTooLong:           return "LEASE_TOO_LONG";
        case Reject::StaleAuthority:         return "STALE_AUTHORITY";
        case Reject::ModeMismatch:           return "MODE_MISMATCH";
        case Reject::ResetMismatch:          return "RESET_MISMATCH";
        case Reject::CapabilityMissing:      return "CAPABILITY_MISSING";
    }
    return "UNKNOWN";
}

constexpr TimeUs earlier(TimeUs a, TimeUs b) noexcept { return a < b ? a : b; }

// Downstream publication NEVER extends an upstream clearance or reference expiry.
constexpr TimeUs downstream_expiry(TimeUs upstream, TimeUs local_deadline) noexcept {
    return earlier(upstream, local_deadline);
}

// Reference validator enforcing BOTH 50 Hz supervisor Authority AND the live
// 400 Hz estimator state_reset_epoch (eliminating Audit F-04's 20 ms race).
constexpr Reject validate_reference(const ReferenceHeader& ref,
                                    const Authority& auth,
                                    std::uint32_t current_state_reset_epoch,
                                    TimeUs now_us,
                                    std::uint32_t required_caps,
                                    TimeUs max_source_age_us,
                                    bool abort_latched) noexcept {
    if (abort_latched) return Reject::AbortLatched;
    if (!auth.initialized) return Reject::AuthorityUninitialized;
    if (!auth.permitted) return Reject::NotPermitted;
    if ((ref.header.validity_flags & kValid) == 0u) return Reject::Invalid;
    if (ref.header.sample_time_us == 0u || ref.header.publish_time_us == 0u ||
        auth.published_us == 0u) {
        return Reject::ZeroTimestamp;
    }
    if (ref.header.sample_time_us > ref.header.publish_time_us ||
        ref.header.publish_time_us > now_us ||
        auth.published_us > now_us) {
        return Reject::Future;
    }
    if (ref.valid_until_us <= now_us || ref.valid_until_us <= ref.header.publish_time_us) {
        return Reject::Expired;
    }
    if ((ref.valid_until_us - ref.header.publish_time_us) > kMaxLeaseUs) {
        return Reject::LeaseTooLong;
    }
    if (max_source_age_us > 0u &&
        (now_us - ref.header.sample_time_us) > max_source_age_us) {
        return Reject::SourceTooOld;
    }
    if ((now_us - auth.published_us) >= kAuthorityAgeUs) {
        return Reject::StaleAuthority;
    }
    if (ref.mode_epoch != auth.mode_epoch) return Reject::ModeMismatch;
    if (ref.state_reset_epoch != current_state_reset_epoch) return Reject::ResetMismatch;
    if ((auth.capabilities & required_caps) != required_caps) {
        return Reject::CapabilityMissing;
    }
    return Reject::None;
}

// ---------------------------------------------------------------------------
// Typed Channel Payloads with Compile-Time Ceiling Checks (ADR-03, Audit F-12)
// ---------------------------------------------------------------------------

// By-value 32 B IMU sample descriptor (DMA completion ISR -> Fast static FIFO, Audit F-06)
struct ImuRawSample {
    TimeUs sample_time_us{0};
    std::int16_t accel_raw[3]{0, 0, 0};
    std::int16_t gyro_raw[3]{0, 0, 0};
    std::int16_t temp_raw{0};
    std::uint16_t status_flags{0};
    std::uint32_t sequence{0};
    std::uint32_t dt_us{1250};
};
static_assert(std::is_trivially_copyable_v<ImuRawSample>);
static_assert(sizeof(ImuRawSample) <= 32u, "ImuRawSample exceeds 32 B ceiling");

// Calibrated IMU increment passed directly from M01 -> M02 inside Fast task
struct ImuIncrement {
    TimeUs sample_time_us{0};
    Vec3f accel_mps2{};
    Vec3f gyro_rps{};
    float dt_s{0.00125f};
    bool valid{false};
};
static_assert(std::is_trivially_copyable_v<ImuIncrement>);

enum class AidingKind : std::uint8_t {
    OpticalFlow  = 1,
    DownwardToF  = 2,
    Barometer    = 3,
    Magnetometer = 4
};

struct AidingSample {
    TimeUs sample_time_us{0};
    TimeUs publish_time_us{0};
    float v[3]{0.0f, 0.0f, 0.0f};
    std::uint32_t dt_us{0};
    std::uint16_t quality{0}; // 0..255
    AidingKind kind{AidingKind::OpticalFlow};
    std::uint8_t valid{0};
};
static_assert(std::is_trivially_copyable_v<AidingSample>);
static_assert(sizeof(AidingSample) <= 48u, "AidingSample exceeds 48 B ceiling");

// Compact 4x4 multizone or directional ToF observation
struct RangeObservation {
    MessageHeader header{};
    std::uint16_t range_mm[16]{};
    std::uint8_t zone_status[16]{}; // 0=invalid/unknown, 1=occupied, 2=observed_free
    float mount_yaw_rad{0.0f};
    float mount_pitch_rad{0.0f};
    float max_range_m{4.0f};
    std::uint8_t sensor_index{0};
    std::uint8_t zone_count{16};
    std::uint16_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<RangeObservation>);
static_assert(sizeof(RangeObservation) <= 128u, "RangeObservation exceeds 128 B ceiling");

struct VehicleState {
    MessageHeader header{};
    Vec3f pos_ned_m{};
    Vec3f vel_ned_mps{};
    Quatf att_body_to_ned{};
    Vec3f body_rate_rps{};
    Vec3f pos_std_m{};
    float yaw_std_rad{0.0f};
    float h_agl_m{0.0f};     // Distance to surface directly below (for optical flow scaling)
    float h_terrain_m{0.0f}; // Estimated floor/pallet elevation offset (Audit F-08)
    std::uint32_t capabilities{0};
    std::uint32_t state_reset_epoch{1};
    std::uint32_t mag_unaided_ms{0};
    std::uint32_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<VehicleState>);
static_assert(sizeof(VehicleState) <= 192u, "VehicleState exceeds 192 B ceiling");

struct NominalReference {
    ReferenceHeader ref{};
    Vec3f pos_ned_m{};
    Vec3f vel_ned_mps{};
    float yaw_rad{0.0f};
    float max_speed_mps{1.5f};
    float corridor_radius_m{1.5f};
    std::uint16_t segment_id{0};
    std::uint16_t target_id{0};
    std::uint8_t capture_requested{0};
    std::uint8_t reserved[3]{};
};
static_assert(std::is_trivially_copyable_v<NominalReference>);
static_assert(sizeof(NominalReference) <= 128u, "NominalReference exceeds 128 B ceiling");

enum class SectorState : std::uint8_t {
    Unknown      = 0,
    ObservedFree = 1,
    Occupied     = 2
};

struct ClearanceSector {
    TimeUs sample_time_us{0};
    float distance_m{0.0f};
    SectorState state{SectorState::Unknown};
    std::uint8_t quality{0};
    std::uint16_t reserved{0};
};
static_assert(sizeof(ClearanceSector) == 16u);

struct ClearanceModel {
    static constexpr std::size_t kHorizSectors = 16u;
    static constexpr std::size_t kTotalSectors = 18u; // 0..15 azimuth, 16=up, 17=down
    MessageHeader header{};
    ClearanceSector sectors[kTotalSectors]{};
    TimeUs oldest_valid_sample_us{0};
    std::uint32_t valid_sector_mask{0};
    std::uint32_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<ClearanceModel>);
static_assert(sizeof(ClearanceModel) <= 512u, "ClearanceModel exceeds 512 B ceiling");

enum class AvoidanceStatus : std::uint8_t {
    NominalAccepted = 0,
    DetourSelected  = 1,
    BrakingHold     = 2,
    Infeasible      = 3,
    InvalidInputs   = 4
};

struct LocalReference {
    ReferenceHeader ref{};
    Vec3f pos_ned_m{};
    Vec3f vel_ned_mps{};
    Vec3f acc_ff_mps2{};
    float yaw_rad{0.0f};
    float yaw_rate_ff_rps{0.0f};
    AvoidanceStatus status{AvoidanceStatus::InvalidInputs};
    std::uint8_t selected_candidate{0};
    std::uint16_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<LocalReference>);
static_assert(sizeof(LocalReference) <= 128u, "LocalReference exceeds 128 B ceiling");

struct ModeDirective {
    MessageHeader header{};
    TimeUs valid_until_us{0};
    std::uint32_t mode_epoch{0};
    std::uint32_t capabilities{0};
    FlightMode mode{FlightMode::Initializing};
    std::uint8_t armed_permitted{0};
    std::uint8_t mission_permitted{0};
    std::uint8_t fault_code{0};
};
static_assert(std::is_trivially_copyable_v<ModeDirective>);
static_assert(sizeof(ModeDirective) <= 96u, "ModeDirective exceeds 96 B ceiling");

// Coherent Guidance -> Fast bundle: embeds authority and attitude/thrust atomically
struct GuidanceBundle {
    ReferenceHeader ref{};
    Quatf att_sp{};
    float thrust_norm{0.0f};
    float yaw_rate_ff_rps{0.0f};
    std::uint32_t capabilities{0};
    FlightMode mode{FlightMode::Disarmed};
    std::uint8_t armed_permitted{0};
    std::uint16_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<GuidanceBundle>);
static_assert(sizeof(GuidanceBundle) <= 128u, "GuidanceBundle exceeds 128 B ceiling");

// Explicit M07 -> M06/M08 saturation & final-gate status feedback (Audit F-12)
struct ControlStatus {
    MessageHeader header{};
    float motor_cmd[4]{0.0f, 0.0f, 0.0f, 0.0f};
    std::uint8_t saturated_axes{0};
    Reject last_reject{Reject::None};
    std::uint8_t fallback_active{0};
    std::uint8_t armed_output_active{0};
};
static_assert(std::is_trivially_copyable_v<ControlStatus>);
static_assert(sizeof(ControlStatus) <= 64u, "ControlStatus exceeds 64 B ceiling");

struct DiagnosticEvent {
    TimeUs timestamp_us{0};
    SourceId source{SourceId::Unknown};
    std::uint8_t severity{0}; // 0=info, 1=warn, 2=fault, 3=critical
    std::uint16_t event_code{0};
    std::uint32_t detail_u32{0};
    float detail_f32{0.0f};
};
static_assert(std::is_trivially_copyable_v<DiagnosticEvent>);
static_assert(sizeof(DiagnosticEvent) <= 32u, "DiagnosticEvent exceeds 32 B ceiling");

struct CameraCaptureRequest {
    TimeUs request_time_us{0};
    std::uint32_t capture_id{0};
    std::uint16_t target_id{0};
    std::uint16_t segment_id{0};
    Vec3f vehicle_pos_ned{};
};
static_assert(std::is_trivially_copyable_v<CameraCaptureRequest>);
static_assert(sizeof(CameraCaptureRequest) <= 64u, "CameraCaptureRequest exceeds 64 B ceiling");

enum class CaptureOutcome : std::uint8_t {
    Persisted = 0,
    BusyDeferred,
    StorageThrottled,
    CameraTimeout,
    StorageError
};

struct CameraCaptureResult {
    TimeUs completed_time_us{0};
    std::uint32_t capture_id{0};
    std::uint32_t bytes_written{0};
    std::uint16_t target_id{0};
    CaptureOutcome outcome{CaptureOutcome::StorageError};
    std::uint8_t reserved{0};
};
static_assert(std::is_trivially_copyable_v<CameraCaptureResult>);
static_assert(sizeof(CameraCaptureResult) <= 64u, "CameraCaptureResult exceeds 64 B ceiling");

} // namespace uav::domain
