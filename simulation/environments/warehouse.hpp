#pragma once

#include "domain/types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace uav::sim {

// Axis-aligned solid obstacle in Local NED coordinates (z = 0 floor, z < 0 up).
struct BoxObstacle {
    domain::Vec3f min_ned{};
    domain::Vec3f max_ned{};
    const char* name{""};
    bool is_pallet{false};
};

// Spherical magnetic disturbance region (e.g., industrial switchgear or steel columns).
struct MagneticZone {
    domain::Vec3f center_ned{};
    float radius_m{0.0f};
    float yaw_bias_rad{0.0f};
    float field_norm_err{0.0f};
    const char* name{""};
};

// Fixed-capacity 3D indoor warehouse environment for host SIL simulation.
// Coordinate convention: Local NED (+X north/aisle, +Y east/cross-aisle, +Z down).
class WarehouseEnvironment {
public:
    static constexpr std::size_t kMaxObstacles = 16u;
    static constexpr std::size_t kMaxMagZones  = 4u;

    WarehouseEnvironment() noexcept = default;

    // Builds the standard warehouse inspection corridor:
    // - Room bounds: x in [-1.0, 12.0], y in [-4.0, 4.0], z in [-5.0, 0.0] NED
    // - North/South storage racks along y=[-4.0,-3.2] and y=[3.2,4.0]
    // - 1.0 m tall warehouse pallet stack in the aisle (tests terrain-step handling)
    // - Overhead ventilation duct at z in [-3.2, -2.5]
    // - Electrical switchgear magnetic anomaly centered at (5.0, 0.0, -1.5)
    // - Optional unexpected pillar blocking the centerline at x in [3.7, 4.3]
    static WarehouseEnvironment make_default_warehouse(
        bool include_unexpected_pillar = false) noexcept {
        WarehouseEnvironment env{};
        env.set_room_bounds({-1.0f, -4.0f, -5.0f}, {12.0f, 4.0f, 0.0f});

        // Storage racks flanking the main inspection aisle
        (void)env.add_obstacle(BoxObstacle{
            {1.0f, -4.0f, -4.0f}, {10.0f, -3.2f, 0.0f}, "north_rack", false});
        (void)env.add_obstacle(BoxObstacle{
            {1.0f, 3.2f, -4.0f}, {10.0f, 4.0f, 0.0f}, "south_rack", false});

        // 1.0 m tall pallet stack resting on the floor (z = -1.0 is top surface)
        (void)env.add_obstacle(BoxObstacle{
            {2.0f, -1.2f, -1.0f}, {4.0f, 1.2f, 0.0f}, "pallet_stack", true});

        // Overhead ventilation duct spanning the aisle
        (void)env.add_obstacle(BoxObstacle{
            {5.2f, -2.5f, -3.2f}, {6.0f, 2.5f, -2.5f}, "overhead_duct", false});

        if (include_unexpected_pillar) {
            (void)env.add_obstacle(BoxObstacle{
                {3.7f, -0.3f, -5.0f}, {4.3f, 0.3f, 0.0f}, "unexpected_pillar", false});
        }

        // Local magnetic anomaly near electrical switchgear
        (void)env.add_magnetic_zone(MagneticZone{
            {5.0f, 0.0f, -1.5f}, 1.8f, 0.85f, 0.42f, "electrical_switchgear"});

        return env;
    }

    void set_room_bounds(const domain::Vec3f& min_ned,
                         const domain::Vec3f& max_ned) noexcept {
        room_min_ned_ = min_ned;
        room_max_ned_ = max_ned;
    }

    bool add_obstacle(const BoxObstacle& obs) noexcept {
        if (obstacle_count_ >= kMaxObstacles) {
            return false;
        }
        obstacles_[obstacle_count_++] = obs;
        return true;
    }

    bool add_magnetic_zone(const MagneticZone& zone) noexcept {
        if (mag_zone_count_ >= kMaxMagZones) {
            return false;
        }
        mag_zones_[mag_zone_count_++] = zone;
        return true;
    }

    // Exact AABB slab raycast against room walls/floor/ceiling and all active
    // BoxObstacles. Returns the nearest non-negative hit distance <= max_range_m
    // (sets hit_out = true), or returns max_range_m with hit_out = false if clear.
    float raycast(const domain::Vec3f& origin_ned,
                  const domain::Vec3f& dir_unit_ned,
                  float max_range_m,
                  bool& hit_out) const noexcept {
        hit_out = false;
        if (max_range_m <= 0.0f || !std::isfinite(max_range_m) ||
            !domain::is_finite_vec3(origin_ned) || !domain::is_finite_vec3(dir_unit_ned)) {
            return (std::isfinite(max_range_m) && max_range_m > 0.0f) ? max_range_m : 0.0f;
        }

        const float dlen = std::sqrt(dir_unit_ned.x * dir_unit_ned.x +
                                     dir_unit_ned.y * dir_unit_ned.y +
                                     dir_unit_ned.z * dir_unit_ned.z);
        if (dlen < 1e-6f) {
            return max_range_m;
        }
        const domain::Vec3f dir{
            dir_unit_ned.x / dlen,
            dir_unit_ned.y / dlen,
            dir_unit_ned.z / dlen
        };

        float best_t = max_range_m;

        // 1. Intersect against room boundary (walls, floor, ceiling).
        {
            float t_enter = 0.0f;
            float t_exit = 0.0f;
            if (intersect_aabb_slab(origin_ned, dir, room_min_ned_, room_max_ned_,
                                    t_enter, t_exit)) {
                float room_hit = -1.0f;
                if (t_enter > 0.0f) {
                    // Origin outside room: first hit is entry into room boundary.
                    room_hit = t_enter;
                } else if (t_exit > 0.0f) {
                    // Origin inside room (or on face pointing inward): hit is exit face.
                    room_hit = t_exit;
                } else if (t_exit == 0.0f && t_enter < 0.0f) {
                    // Origin on room boundary pointing outward into the wall/floor/ceiling.
                    room_hit = 0.0f;
                }

                if (room_hit >= 0.0f && room_hit <= max_range_m &&
                    (!hit_out || room_hit < best_t)) {
                    best_t = room_hit;
                    hit_out = true;
                }
            }
        }

        // 2. Intersect against every active solid BoxObstacle.
        for (std::size_t i = 0u; i < obstacle_count_; ++i) {
            const BoxObstacle& obs = obstacles_[i];
            float t_enter = 0.0f;
            float t_exit = 0.0f;
            if (!intersect_aabb_slab(origin_ned, dir, obs.min_ned, obs.max_ned,
                                     t_enter, t_exit)) {
                continue;
            }
            if (t_exit <= 0.0f) {
                continue;
            }

            float obs_hit = -1.0f;
            if (t_enter > 0.0f) {
                obs_hit = t_enter;
            } else {
                // Origin is inside or on a face of the box. Confirm the ray actually
                // enters the strict interior so rays merely grazing a surface do not
                // falsely self-intersect.
                const float probe_t = 0.5f * std::min(t_exit, 1e-3f);
                const domain::Vec3f probe{
                    origin_ned.x + dir.x * probe_t,
                    origin_ned.y + dir.y * probe_t,
                    origin_ned.z + dir.z * probe_t
                };
                if (probe.x > obs.min_ned.x && probe.x < obs.max_ned.x &&
                    probe.y > obs.min_ned.y && probe.y < obs.max_ned.y &&
                    probe.z > obs.min_ned.z && probe.z < obs.max_ned.z) {
                    obs_hit = 0.0f;
                }
            }

            if (obs_hit >= 0.0f && obs_hit <= max_range_m &&
                (!hit_out || obs_hit < best_t)) {
                best_t = obs_hit;
                hit_out = true;
            }
        }

        return best_t;
    }

    // Returns the NED z coordinate of the highest supporting floor/pallet surface
    // directly beneath (x, y). Bare floor is room_max_ned_.z (0.0 m); a 1.0 m pallet
    // top surface returns -1.0 m.
    float floor_elevation_ned(float x, float y) const noexcept {
        float surface_z = room_max_ned_.z;
        for (std::size_t i = 0u; i < obstacle_count_; ++i) {
            const BoxObstacle& obs = obstacles_[i];
            if (!obs.is_pallet) {
                continue;
            }
            if (x >= obs.min_ned.x && x <= obs.max_ned.x &&
                y >= obs.min_ned.y && y <= obs.max_ned.y) {
                surface_z = std::min(surface_z, obs.min_ned.z);
            }
        }
        return surface_z;
    }

    // Evaluates local magnetic yaw bias (rad) and normalized field-magnitude error
    // at pos_ned using smooth parabolic radial falloff inside each MagneticZone.
    void magnetic_disturbance(const domain::Vec3f& pos_ned,
                              float& yaw_bias_rad,
                              float& field_norm_err) const noexcept {
        yaw_bias_rad = 0.0f;
        field_norm_err = 0.0f;
        for (std::size_t i = 0u; i < mag_zone_count_; ++i) {
            const MagneticZone& z = mag_zones_[i];
            if (z.radius_m <= 0.0f) {
                continue;
            }
            const float dx = pos_ned.x - z.center_ned.x;
            const float dy = pos_ned.y - z.center_ned.y;
            const float dz = pos_ned.z - z.center_ned.z;
            const float d2 = dx * dx + dy * dy + dz * dz;
            const float r2 = z.radius_m * z.radius_m;
            if (d2 < r2) {
                const float weight = 1.0f - (d2 / r2);
                yaw_bias_rad += weight * z.yaw_bias_rad;
                field_norm_err += weight * z.field_norm_err;
            }
        }
    }

    // Minimum Euclidean distance from pos_ned to any non-pallet obstacle or any
    // room boundary (walls, ceiling, or floor).
    float min_obstacle_clearance(const domain::Vec3f& pos_ned) const noexcept {
        float min_dist = min_hazard_clearance(pos_ned);
        const float dist_floor = std::max(0.0f, room_max_ned_.z - pos_ned.z);
        min_dist = std::min(min_dist, dist_floor);
        return min_dist;
    }

    // Minimum Euclidean distance from pos_ned to any non-pallet obstacle, room
    // wall, or ceiling (excludes the floor landing surface so normal takeoff and
    // landing contact does not falsely trigger an obstacle collision).
    float min_hazard_clearance(const domain::Vec3f& pos_ned) const noexcept {
        const float dx_min = std::max(0.0f, pos_ned.x - room_min_ned_.x);
        const float dx_max = std::max(0.0f, room_max_ned_.x - pos_ned.x);
        const float dy_min = std::max(0.0f, pos_ned.y - room_min_ned_.y);
        const float dy_max = std::max(0.0f, room_max_ned_.y - pos_ned.y);
        const float dz_ceil = std::max(0.0f, pos_ned.z - room_min_ned_.z);

        float min_dist = std::min({dx_min, dx_max, dy_min, dy_max, dz_ceil});

        for (std::size_t i = 0u; i < obstacle_count_; ++i) {
            const BoxObstacle& obs = obstacles_[i];
            if (obs.is_pallet) {
                continue;
            }
            const float d = point_to_aabb_distance(pos_ned, obs.min_ned, obs.max_ned);
            min_dist = std::min(min_dist, d);
        }
        return min_dist;
    }

    std::size_t obstacle_count() const noexcept { return obstacle_count_; }

    const BoxObstacle& obstacle(std::size_t i) const noexcept {
        static constexpr BoxObstacle kEmpty{};
        return (i < obstacle_count_) ? obstacles_[i] : kEmpty;
    }

    std::size_t mag_zone_count() const noexcept { return mag_zone_count_; }

    const MagneticZone& mag_zone(std::size_t i) const noexcept {
        static constexpr MagneticZone kEmpty{};
        return (i < mag_zone_count_) ? mag_zones_[i] : kEmpty;
    }

    const domain::Vec3f& room_min_ned() const noexcept { return room_min_ned_; }
    const domain::Vec3f& room_max_ned() const noexcept { return room_max_ned_; }

private:
    static bool intersect_aabb_slab(const domain::Vec3f& orig,
                                    const domain::Vec3f& dir,
                                    const domain::Vec3f& bmin,
                                    const domain::Vec3f& bmax,
                                    float& t_enter_out,
                                    float& t_exit_out) noexcept {
        constexpr float kEps = 1e-7f;
        float t_min = -1e30f;
        float t_max = 1e30f;

        const float o[3] = {orig.x, orig.y, orig.z};
        const float d[3] = {dir.x, dir.y, dir.z};
        const float lo[3] = {bmin.x, bmin.y, bmin.z};
        const float hi[3] = {bmax.x, bmax.y, bmax.z};

        for (int axis = 0; axis < 3; ++axis) {
            if (std::fabs(d[axis]) <= kEps) {
                if (o[axis] < lo[axis] || o[axis] > hi[axis]) {
                    return false;
                }
            } else {
                const float inv_d = 1.0f / d[axis];
                float t1 = (lo[axis] - o[axis]) * inv_d;
                float t2 = (hi[axis] - o[axis]) * inv_d;
                if (t1 > t2) {
                    std::swap(t1, t2);
                }
                t_min = std::max(t_min, t1);
                t_max = std::min(t_max, t2);
                if (t_min > t_max) {
                    return false;
                }
            }
        }

        t_enter_out = t_min;
        t_exit_out = t_max;
        return true;
    }

    static float point_to_aabb_distance(const domain::Vec3f& p,
                                        const domain::Vec3f& bmin,
                                        const domain::Vec3f& bmax) noexcept {
        const float dx = std::max({bmin.x - p.x, 0.0f, p.x - bmax.x});
        const float dy = std::max({bmin.y - p.y, 0.0f, p.y - bmax.y});
        const float dz = std::max({bmin.z - p.z, 0.0f, p.z - bmax.z});
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    domain::Vec3f room_min_ned_{-1.0f, -4.0f, -5.0f};
    domain::Vec3f room_max_ned_{12.0f, 4.0f, 0.0f};
    std::array<BoxObstacle, kMaxObstacles> obstacles_{};
    std::size_t obstacle_count_{0u};
    std::array<MagneticZone, kMaxMagZones> mag_zones_{};
    std::size_t mag_zone_count_{0u};
};

} // namespace uav::sim
