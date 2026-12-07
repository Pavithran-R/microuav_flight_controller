#pragma once

#include "domain/config.hpp"
#include "domain/messages.hpp"
#include "domain/types.hpp"

#include <cstdint>

namespace uav::flight {

// ---------------------------------------------------------------------------
// M08: Capability-Based Mission Supervisor (50 Hz, Guidance task before M06)
// Complete 9-state operational FSM with low-battery, link-loss, hold-timeout,
// optical-flow loss -> Degraded, and non-rearmable FaultLatched (Audit F-10).
// ---------------------------------------------------------------------------

struct SupervisorInputs {
    bool preflight_ok{true};
    bool route_loaded{false};
    bool route_complete{false};
    bool operator_arm_cmd{false};
    bool operator_start_cmd{false};
    bool operator_land_cmd{false};
    bool abort_latched{false};
    bool battery_warning{false};
    bool battery_critical{false};
    bool link_lost{false};
    bool airborne{false};
    bool touchdown_confirmed{false};
    domain::AvoidanceStatus avoidance_status{domain::AvoidanceStatus::NominalAccepted};
};

class MissionSupervisor {
public:
    explicit MissionSupervisor(const domain::SupervisorConfig& cfg = {}) noexcept
        : cfg_(cfg) {}

    void reset() noexcept {
        mode_ = domain::FlightMode::Initializing;
        hold_enter_us_ = 0u;
        link_lost_enter_us_ = 0u;
        mode_epoch_ = 1u;
        transitions_ = 0u;
        seq_ = 0u;
        fault_code_ = 0u;
    }

    domain::ModeDirective update(const domain::VehicleState& state,
                                 const SupervisorInputs& in,
                                 domain::TimeUs now_us) noexcept {
        const domain::FlightMode prev = mode_;

        switch (mode_) {
            case domain::FlightMode::Initializing:
                if (in.abort_latched) {
                    transition(domain::FlightMode::FaultLatched, 1u);
                } else if (in.preflight_ok &&
                           (state.header.validity_flags & domain::kValid) != 0u) {
                    transition(domain::FlightMode::Disarmed, 0u);
                }
                break;

            case domain::FlightMode::Disarmed:
                if (in.abort_latched) {
                    transition(domain::FlightMode::FaultLatched, 1u);
                } else if (in.operator_arm_cmd &&
                           in.preflight_ok &&
                           in.route_loaded &&
                           !in.battery_critical &&
                           (state.capabilities & domain::cap::kAttitude) != 0u) {
                    transition(domain::FlightMode::Armed, 0u);
                }
                break;

            case domain::FlightMode::Armed:
                if (in.abort_latched) {
                    transition(domain::FlightMode::FaultLatched, 1u);
                } else if (in.battery_critical || in.operator_land_cmd) {
                    transition(domain::FlightMode::Disarmed, in.battery_critical ? 3u : 0u);
                } else if (in.operator_start_cmd &&
                           (state.capabilities & (domain::cap::kAttitude | domain::cap::kHeight)) ==
                               (domain::cap::kAttitude | domain::cap::kHeight)) {
                    transition(domain::FlightMode::Takeoff, 0u);
                }
                break;

            case domain::FlightMode::Takeoff:
                if (in.abort_latched || in.battery_critical || in.operator_land_cmd) {
                    const std::uint8_t code = in.abort_latched ? 2u : (in.battery_critical ? 3u : 0u);
                    transition(domain::FlightMode::Landing, code);
                } else if ((state.capabilities & domain::cap::kAttitude) == 0u) {
                    transition(domain::FlightMode::FaultLatched, 7u);
                } else if (-state.pos_ned_m.z >= 1.2f &&
                           (state.capabilities &
                            (domain::cap::kAttitude | domain::cap::kHorizVel |
                             domain::cap::kHorizPos | domain::cap::kHeight)) ==
                               (domain::cap::kAttitude | domain::cap::kHorizVel |
                                domain::cap::kHorizPos | domain::cap::kHeight)) {
                    transition(domain::FlightMode::Inspection, 0u);
                }
                break;

            case domain::FlightMode::Inspection: {
                if (in.avoidance_status == domain::AvoidanceStatus::BrakingHold) {
                    if (braking_enter_us_ == 0u) braking_enter_us_ = now_us;
                } else {
                    braking_enter_us_ = 0u;
                }
                const bool sustained_braking =
                    (braking_enter_us_ != 0u) && (now_us >= braking_enter_us_) &&
                    ((now_us - braking_enter_us_) > 8'000'000u);

                if (in.abort_latched || in.battery_critical ||
                    in.operator_land_cmd || in.route_complete) {
                    const std::uint8_t code = in.abort_latched ? 2u : (in.battery_critical ? 3u : 0u);
                    transition(domain::FlightMode::Landing, code);
                } else if ((state.capabilities & domain::cap::kAttitude) == 0u) {
                    transition(domain::FlightMode::FaultLatched, 7u);
                } else if ((state.capabilities & domain::cap::kHorizVel) == 0u) {
                    // Lost optical flow while airborne -> cannot safely hold horizontal velocity.
                    transition(domain::FlightMode::Degraded, 4u);
                } else if (in.battery_warning ||
                           in.link_lost ||
                           in.avoidance_status == domain::AvoidanceStatus::Infeasible ||
                           sustained_braking ||
                           (state.capabilities & domain::cap::kHeading) == 0u) {
                    hold_enter_us_ = now_us;
                    link_lost_enter_us_ = in.link_lost ? now_us : 0u;
                    braking_enter_us_ = 0u;
                    transition(domain::FlightMode::Hold, 5u);
                }
                break;
            }

            case domain::FlightMode::Hold: {
                if (in.link_lost) {
                    if (link_lost_enter_us_ == 0u) {
                        link_lost_enter_us_ = now_us;
                    }
                } else {
                    link_lost_enter_us_ = 0u;
                }

                const bool hold_timeout =
                    (now_us >= hold_enter_us_) &&
                    ((now_us - hold_enter_us_) > cfg_.max_hold_duration_us);
                const bool link_timeout =
                    in.link_lost &&
                    (link_lost_enter_us_ != 0u) &&
                    (now_us >= link_lost_enter_us_) &&
                    ((now_us - link_lost_enter_us_) > cfg_.link_loss_timeout_us);

                if (in.abort_latched || in.battery_critical || in.operator_land_cmd ||
                    hold_timeout || link_timeout) {
                    const std::uint8_t code =
                        in.abort_latched ? 2u : (in.battery_critical ? 3u : 6u);
                    transition(domain::FlightMode::Landing, code);
                } else if ((state.capabilities & domain::cap::kAttitude) == 0u) {
                    transition(domain::FlightMode::FaultLatched, 7u);
                } else if ((state.capabilities & domain::cap::kHorizVel) == 0u) {
                    transition(domain::FlightMode::Degraded, 4u);
                } else if (!in.link_lost &&
                           !in.battery_warning &&
                           in.avoidance_status != domain::AvoidanceStatus::Infeasible &&
                           (state.capabilities & domain::cap::kHeading) != 0u) {
                    link_lost_enter_us_ = 0u;
                    transition(domain::FlightMode::Inspection, 0u);
                }
                break;
            }

            case domain::FlightMode::Degraded:
                if (in.abort_latched || (state.capabilities & domain::cap::kAttitude) == 0u) {
                    transition(domain::FlightMode::FaultLatched, in.abort_latched ? 2u : 7u);
                } else if (in.touchdown_confirmed || !in.airborne) {
                    transition(domain::FlightMode::FaultLatched, 4u);
                }
                break;

            case domain::FlightMode::Landing:
                if ((state.capabilities & domain::cap::kAttitude) == 0u) {
                    transition(domain::FlightMode::FaultLatched, 7u);
                } else if (in.touchdown_confirmed || !in.airborne) {
                    transition(in.abort_latched ? domain::FlightMode::FaultLatched
                                                : domain::FlightMode::Disarmed,
                               in.abort_latched ? 2u : 0u);
                }
                break;

            case domain::FlightMode::FaultLatched:
                // Non-rearmable fault latch: no automatic exit.
                break;
        }

        if (mode_ != prev) {
            ++transitions_;
        }

        domain::ModeDirective d{};
        d.header.sample_time_us = now_us;
        d.header.publish_time_us = now_us;
        d.header.sequence = ++seq_;
        d.header.validity_flags = domain::kValid;
        d.header.frame_id = domain::FrameId::Unknown;
        d.header.source_id = domain::SourceId::M08Supervisor;
        d.valid_until_us = now_us + domain::kAuthorityAgeUs;
        d.mode_epoch = mode_epoch_;
        d.capabilities = state.capabilities;
        d.mode = mode_;
        d.armed_permitted = (mode_ == domain::FlightMode::Armed ||
                             mode_ == domain::FlightMode::Takeoff ||
                             mode_ == domain::FlightMode::Inspection ||
                             mode_ == domain::FlightMode::Hold ||
                             mode_ == domain::FlightMode::Degraded ||
                             mode_ == domain::FlightMode::Landing) ? 1u : 0u;
        d.mission_permitted = (mode_ == domain::FlightMode::Inspection) ? 1u : 0u;
        d.fault_code = fault_code_;
        return d;
    }

    domain::FlightMode mode() const noexcept { return mode_; }
    std::uint32_t mode_epoch() const noexcept { return mode_epoch_; }
    std::uint32_t transitions() const noexcept { return transitions_; }

private:
    void transition(domain::FlightMode next, std::uint8_t fault_code) noexcept {
        mode_ = next;
        fault_code_ = fault_code;
        ++mode_epoch_;
    }

    domain::SupervisorConfig cfg_{};
    domain::FlightMode mode_{domain::FlightMode::Initializing};
    domain::TimeUs hold_enter_us_{0};
    domain::TimeUs link_lost_enter_us_{0};
    domain::TimeUs braking_enter_us_{0};
    std::uint32_t mode_epoch_{1};
    std::uint32_t transitions_{0};
    std::uint32_t seq_{0};
    std::uint8_t fault_code_{0};
};

} // namespace uav::flight
