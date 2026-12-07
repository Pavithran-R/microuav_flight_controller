#pragma once

#include "domain/messages.hpp"

#include <cstddef>
#include <cstdint>

namespace uav::ports {

// Portable monotonic clock port (HW timer on STM32H753, VirtualClock on host).
class IClock {
public:
    virtual ~IClock() = default;
    virtual domain::TimeUs now_us() const noexcept = 0;
};

// Portable actuator sink port (only Fast task / M07 may write).
class IActuatorSink {
public:
    virtual ~IActuatorSink() = default;
    virtual void write_commands(const domain::ControlStatus& status) noexcept = 0;
};

// Portable non-blocking storage port (owned solely by Storage/Payload task).
class IStoragePort {
public:
    virtual ~IStoragePort() = default;
    virtual bool is_busy() const noexcept = 0;
    virtual std::size_t write_log_chunk(const std::uint8_t* data, std::size_t len) noexcept = 0;
    virtual bool persist_image_chunk(std::uint32_t capture_id,
                                     const std::uint8_t* data,
                                     std::size_t len,
                                     bool final_chunk) noexcept = 0;
};

// Portable external telemetry/command port (owned by Telemetry task, isolated from SD).
struct ExternalCommand {
    domain::TimeUs received_us{0};
    std::uint16_t command_id{0}; // Restricted MAV_CMD allowlist
    std::uint32_t sequence{0};
    bool authenticated{false};
};

class ITelemetryLink {
public:
    virtual ~ITelemetryLink() = default;
    virtual bool poll_command(ExternalCommand& out) noexcept = 0;
    virtual bool send_status(const domain::ModeDirective& mode,
                             const domain::VehicleState& state) noexcept = 0;
};

} // namespace uav::ports
