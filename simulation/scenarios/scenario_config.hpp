#pragma once

#include "domain/types.hpp"
#include "simulation/sensors/synthetic_sensors.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace uav::sim {

// Single predefined inspection waypoint in Local NED coordinates.
struct ScenarioWaypoint {
    domain::Vec3f pos_ned{};
    float yaw_rad{0.0f};
    float max_speed_mps{1.2f};
    std::uint16_t target_id{0u};
    bool capture{false};
};

// Complete repeatable host-SIL scenario specification: geometry toggle, PRNG
// seed, duration, sensor fault profile, and inspection route waypoints.
struct ScenarioSpec {
    const char* name{"nominal_warehouse"};
    std::uint32_t seed{42u};
    domain::TimeUs duration_us{20'000'000u};
    bool include_unexpected_pillar{false};
    SensorFaultConfig sensor_cfg{};
    std::array<ScenarioWaypoint, 8> waypoints{};
    std::size_t waypoint_count{0u};
};

// Deterministic scenario factory for nominal, obstacle, and fault-injection runs.
// Supported names:
//   - "nominal_warehouse"
//   - "unexpected_pillar"
//   - "flow_dropout"
//   - "magnetic_and_pallet"
//   - "sensor_fault_burst"
// Unknown or null names fall back safely to "nominal_warehouse".
inline ScenarioSpec make_scenario(const char* name) noexcept {
    ScenarioSpec spec{};

    if (name != nullptr && std::strcmp(name, "unexpected_pillar") == 0) {
        spec.name                      = "unexpected_pillar";
        spec.seed                      = 202u;
        spec.duration_us               = 22'000'000u;
        spec.include_unexpected_pillar = true;
        spec.sensor_cfg                = SensorFaultConfig{};
        spec.sensor_cfg.seed           = spec.seed;
        spec.waypoints[0]              = ScenarioWaypoint{{2.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 201u, false};
        spec.waypoints[1]              = ScenarioWaypoint{{6.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 202u, true};
        spec.waypoints[2]              = ScenarioWaypoint{{8.5f, 1.2f, -1.6f}, 0.0f, 1.0f, 203u, true};
        spec.waypoint_count            = 3u;
        return spec;
    }

    if (name != nullptr && std::strcmp(name, "flow_dropout") == 0) {
        spec.name                               = "flow_dropout";
        spec.seed                               = 303u;
        spec.duration_us                        = 18'000'000u;
        spec.include_unexpected_pillar          = false;
        spec.sensor_cfg                         = SensorFaultConfig{};
        spec.sensor_cfg.seed                    = spec.seed;
        spec.sensor_cfg.flow_dropout_start_us   = 6'000'000u;
        spec.sensor_cfg.flow_dropout_end_us     = 11'000'000u;
        spec.waypoints[0]                       = ScenarioWaypoint{{3.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 301u, true};
        spec.waypoints[1]                       = ScenarioWaypoint{{6.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 302u, false};
        spec.waypoints[2]                       = ScenarioWaypoint{{8.0f, 1.0f, -1.6f}, 0.0f, 1.0f, 303u, true};
        spec.waypoint_count                     = 3u;
        return spec;
    }

    if (name != nullptr && std::strcmp(name, "magnetic_and_pallet") == 0) {
        spec.name                      = "magnetic_and_pallet";
        spec.seed                      = 404u;
        spec.duration_us               = 20'000'000u;
        spec.include_unexpected_pillar = false;
        spec.sensor_cfg                = SensorFaultConfig{};
        spec.sensor_cfg.seed           = spec.seed;
        spec.sensor_cfg.baro_bias_m    = 0.40f;
        // Route passes directly over the 1.0 m pallet stack (x in [2, 4]) and through
        // the electrical switchgear magnetic anomaly centered at (5.0, 0.0, -1.5).
        spec.waypoints[0]              = ScenarioWaypoint{{3.0f, 0.0f, -1.6f}, 0.0f, 1.0f, 401u, true};
        spec.waypoints[1]              = ScenarioWaypoint{{5.0f, 0.0f, -1.5f}, 0.0f, 1.0f, 402u, true};
        spec.waypoints[2]              = ScenarioWaypoint{{8.0f, 0.0f, -1.6f}, 0.0f, 1.2f, 403u, true};
        spec.waypoint_count            = 3u;
        return spec;
    }

    if (name != nullptr && std::strcmp(name, "sensor_fault_burst") == 0) {
        spec.name                                  = "sensor_fault_burst";
        spec.seed                                  = 505u;
        spec.duration_us                           = 20'000'000u;
        spec.include_unexpected_pillar             = true;
        spec.sensor_cfg                            = SensorFaultConfig{};
        spec.sensor_cfg.seed                       = spec.seed;
        spec.sensor_cfg.baro_spike_start_us        = 4'000'000u;
        spec.sensor_cfg.baro_spike_end_us          = 5'500'000u;
        spec.sensor_cfg.baro_spike_m               = 12.0f;
        spec.sensor_cfg.down_tof_dropout_start_us  = 7'000'000u;
        spec.sensor_cfg.down_tof_dropout_end_us    = 8'500'000u;
        spec.sensor_cfg.range_dropout_start_us     = 9'500'000u;
        spec.sensor_cfg.range_dropout_end_us       = 10'500'000u;
        spec.sensor_cfg.imu_drop_every_n           = 25u;
        spec.sensor_cfg.inject_invalid_range_zone  = true;
        spec.sensor_cfg.camera_fail                = true;
        spec.waypoints[0]                          = ScenarioWaypoint{{2.5f, 0.0f, -1.6f}, 0.0f, 1.0f, 501u, true};
        spec.waypoints[1]                          = ScenarioWaypoint{{6.0f, 0.0f, -1.6f}, 0.0f, 1.0f, 502u, true};
        spec.waypoints[2]                          = ScenarioWaypoint{{8.0f, -1.2f, -1.6f}, 0.0f, 1.0f, 503u, false};
        spec.waypoint_count                        = 3u;
        return spec;
    }

    // Default: "nominal_warehouse"
    spec.name                      = "nominal_warehouse";
    spec.seed                      = 101u;
    spec.duration_us               = 20'000'000u;
    spec.include_unexpected_pillar = false;
    spec.sensor_cfg                = SensorFaultConfig{};
    spec.sensor_cfg.seed           = spec.seed;
    spec.waypoints[0]              = ScenarioWaypoint{{2.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 101u, true};
    spec.waypoints[1]              = ScenarioWaypoint{{5.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 102u, false};
    spec.waypoints[2]              = ScenarioWaypoint{{8.5f, 0.0f, -1.6f}, 0.0f, 1.2f, 103u, true};
    spec.waypoints[3]              = ScenarioWaypoint{{8.5f, 1.5f, -1.6f}, 0.0f, 1.0f, 104u, true};
    spec.waypoint_count            = 4u;
    return spec;
}

} // namespace uav::sim
