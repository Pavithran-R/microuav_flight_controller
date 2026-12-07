#pragma once

#include <cmath>
#include <cstdint>

namespace uav::domain {

// Monotonic 64-bit microseconds since system boot (or simulation epoch).
using TimeUs = std::uint64_t;

// SI unit aliases for self-documenting interfaces (zero runtime cost).
using Meters       = float;
using MetersPerSec = float;
using MetersPerSec2 = float;
using Radians      = float;
using RadPerSec    = float;

constexpr float kPi      = 3.14159265358979323846f;
constexpr float kGravity = 9.80665f; // m/s^2 (NED +Z down)

// Coordinate frame identities (architecture.md §5):
// - LocalNed: world axes anchored to known launch origin & heading (X/Y horizontal, Z down).
// - BodyFrd : vehicle body axes (Forward, Right, Down).
enum class FrameId : std::uint8_t {
    Unknown  = 0,
    LocalNed = 1,
    BodyFrd  = 2,
    Sensor   = 3
};

enum class SourceId : std::uint8_t {
    Unknown        = 0,
    M01Sensor      = 1,
    M02Estimator   = 2,
    M03Mission     = 3,
    M04Perception  = 4,
    M05Avoidance   = 5,
    M06Tracking    = 6,
    M07Stabilizer  = 7,
    M08Supervisor  = 8,
    Telemetry      = 9,
    StoragePayload = 10
};

// Complete 9-state operational FSM (Audit F-10, ADR-06).
enum class FlightMode : std::uint8_t {
    Initializing = 0,
    Disarmed     = 1,
    Armed        = 2,
    Takeoff      = 3,
    Inspection   = 4,
    Hold         = 5,
    Degraded     = 6,
    Landing      = 7,
    FaultLatched = 8
};

namespace cap {
constexpr std::uint32_t kAttitude    = 1u << 0;
constexpr std::uint32_t kHorizVel    = 1u << 1;
constexpr std::uint32_t kHorizPos    = 1u << 2;
constexpr std::uint32_t kHeading     = 1u << 3;
constexpr std::uint32_t kHeight      = 1u << 4;
constexpr std::uint32_t kClearance   = 1u << 5;
constexpr std::uint32_t kFullMission =
    kAttitude | kHorizVel | kHorizPos | kHeading | kHeight | kClearance;
} // namespace cap

constexpr std::uint32_t kValid = 1u << 0;

struct Vec3f {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

// Hamilton unit quaternion (w, x, y, z) rotating body FRD vectors into Local NED.
struct Quatf {
    float w{1.0f};
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

inline float clampf(float v, float lo, float hi) noexcept {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float wrap_pi(float a) noexcept {
    while (a > kPi) a -= 2.0f * kPi;
    while (a < -kPi) a += 2.0f * kPi;
    return a;
}

inline bool is_finite_vec3(const Vec3f& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool is_finite_quat(const Quatf& q) noexcept {
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

inline Quatf euler_to_quat(float roll, float pitch, float yaw) noexcept {
    const float cr = std::cos(roll * 0.5f);
    const float sr = std::sin(roll * 0.5f);
    const float cp = std::cos(pitch * 0.5f);
    const float sp = std::sin(pitch * 0.5f);
    const float cy = std::cos(yaw * 0.5f);
    const float sy = std::sin(yaw * 0.5f);
    return Quatf{
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    };
}

inline void quat_to_euler(const Quatf& q, float& roll, float& pitch, float& yaw) noexcept {
    const float sinr_cosp = 2.0f * (q.w * q.x + q.y * q.z);
    const float cosr_cosp = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);
    roll = std::atan2(sinr_cosp, cosr_cosp);

    const float sinp = clampf(2.0f * (q.w * q.y - q.z * q.x), -1.0f, 1.0f);
    pitch = std::asin(sinp);

    const float siny_cosp = 2.0f * (q.w * q.z + q.x * q.y);
    const float cosy_cosp = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    yaw = std::atan2(siny_cosp, cosy_cosp);
}

inline const char* flight_mode_name(FlightMode m) noexcept {
    switch (m) {
        case FlightMode::Initializing: return "INITIALIZING";
        case FlightMode::Disarmed:     return "DISARMED";
        case FlightMode::Armed:        return "ARMED";
        case FlightMode::Takeoff:      return "TAKEOFF";
        case FlightMode::Inspection:   return "INSPECTION";
        case FlightMode::Hold:         return "HOLD";
        case FlightMode::Degraded:     return "DEGRADED";
        case FlightMode::Landing:      return "LANDING";
        case FlightMode::FaultLatched: return "FAULT_LATCHED";
    }
    return "UNKNOWN";
}

} // namespace uav::domain
