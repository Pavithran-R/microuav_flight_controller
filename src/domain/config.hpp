#pragma once

#include "domain/types.hpp"

#include <cmath>
#include <cstdint>

namespace uav::domain {

enum class ConfigError : std::uint8_t {
    Ok = 0,
    InvalidSpeedBound,
    InvalidAccelBound,
    InvalidCorridorBound,
    InvalidClearanceMargin,
    InvalidEstimatorHorizon,
    InvalidFreshnessLimit,
    InvalidGridPeriod,
    InvalidBatteryThresholds,
    NonFiniteParameter
};

struct EstimatorConfig {
    TimeUs horizon_delay_us{40'000u};      // 40 ms delayed fusion horizon
    TimeUs max_aiding_lag_us{65'000u};     // Rejection boundary for late aiding
    std::uint32_t max_mag_unaided_ms{120'000u};
    float terrain_step_threshold_m{0.35f}; // Warehouse pallet step threshold
    float mag_field_norm_tol{0.15f};
};

struct AvoidanceConfig {
    Meters vehicle_margin_m{0.60f};
    float reaction_delay_s{0.085f};        // Verified v2.0 phased latency bound (82.85 ms)
    MetersPerSec2 conservative_decel_mps2{2.0f};
    TimeUs clearance_max_age_us{100'000u}; // 100 ms freshness limit
    MetersPerSec max_cruise_speed_mps{1.5f};
};

struct MissionBoundsConfig {
    Meters max_corridor_radius_m{2.5f};
    Meters min_altitude_agl_m{0.5f};
    Meters max_altitude_agl_m{6.0f};
    Meters max_route_extent_m{120.0f};     // Bounded by unaided-heading drift envelope
};

struct SupervisorConfig {
    TimeUs link_loss_timeout_us{3'000'000u};
    TimeUs max_hold_duration_us{10'000'000u};
    float battery_warning_pct{25.0f};
    float battery_critical_pct{15.0f};
};

struct SystemConfig {
    std::uint32_t schema_version{2u};
    TimeUs release_grid_us{2500u}; // 400 Hz hardware release grid
    EstimatorConfig estimator{};
    AvoidanceConfig avoidance{};
    MissionBoundsConfig mission{};
    SupervisorConfig supervisor{};
};

inline ConfigError validate_config(const SystemConfig& cfg) noexcept {
    if (!std::isfinite(cfg.avoidance.vehicle_margin_m) ||
        !std::isfinite(cfg.avoidance.reaction_delay_s) ||
        !std::isfinite(cfg.avoidance.conservative_decel_mps2) ||
        !std::isfinite(cfg.avoidance.max_cruise_speed_mps) ||
        !std::isfinite(cfg.mission.max_corridor_radius_m) ||
        !std::isfinite(cfg.mission.min_altitude_agl_m) ||
        !std::isfinite(cfg.mission.max_altitude_agl_m) ||
        !std::isfinite(cfg.supervisor.battery_warning_pct) ||
        !std::isfinite(cfg.supervisor.battery_critical_pct)) {
        return ConfigError::NonFiniteParameter;
    }
    if (cfg.release_grid_us == 0u || cfg.release_grid_us > 10'000u) {
        return ConfigError::InvalidGridPeriod;
    }
    if (cfg.avoidance.max_cruise_speed_mps <= 0.0f || cfg.avoidance.max_cruise_speed_mps > 3.0f) {
        return ConfigError::InvalidSpeedBound;
    }
    if (cfg.avoidance.conservative_decel_mps2 <= 0.5f || cfg.avoidance.conservative_decel_mps2 > 10.0f) {
        return ConfigError::InvalidAccelBound;
    }
    if (cfg.avoidance.vehicle_margin_m < 0.25f || cfg.avoidance.reaction_delay_s <= 0.0f) {
        return ConfigError::InvalidClearanceMargin;
    }
    if (cfg.mission.max_corridor_radius_m <= cfg.avoidance.vehicle_margin_m ||
        cfg.mission.min_altitude_agl_m <= 0.1f ||
        cfg.mission.max_altitude_agl_m <= cfg.mission.min_altitude_agl_m) {
        return ConfigError::InvalidCorridorBound;
    }
    if (cfg.estimator.horizon_delay_us == 0u ||
        cfg.estimator.horizon_delay_us > 80'000u ||
        cfg.estimator.max_aiding_lag_us < cfg.estimator.horizon_delay_us) {
        return ConfigError::InvalidEstimatorHorizon;
    }
    if (cfg.avoidance.clearance_max_age_us < 40'000u ||
        cfg.avoidance.clearance_max_age_us > 250'000u) {
        return ConfigError::InvalidFreshnessLimit;
    }
    if (cfg.supervisor.battery_critical_pct <= 5.0f ||
        cfg.supervisor.battery_warning_pct <= cfg.supervisor.battery_critical_pct ||
        cfg.supervisor.battery_warning_pct >= 90.0f) {
        return ConfigError::InvalidBatteryThresholds;
    }
    return ConfigError::Ok;
}

} // namespace uav::domain
