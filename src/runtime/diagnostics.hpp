#pragma once

#include "domain/types.hpp"

#include <cstdint>

namespace uav::runtime {

struct ChannelDiagnostics {
    const char* name{"unnamed"};
    std::uint32_t published{0};
    std::uint32_t consumed{0};
    std::uint32_t dropped{0};
    std::uint32_t high_watermark{0};
    std::uint32_t capacity{0};
    domain::TimeUs last_publish_us{0};
    domain::TimeUs max_observed_age_us{0};
};

struct TaskDiagnostics {
    const char* name{"unnamed"};
    std::uint8_t priority{0};
    domain::TimeUs period_us{0};
    domain::TimeUs phase_us{0};
    domain::TimeUs budget_us{0};
    std::uint32_t releases{0};
    std::uint32_t executions{0};
    std::uint32_t missed_releases{0};
    std::uint32_t deadline_misses{0};
    domain::TimeUs max_simulated_response_us{0};
    domain::TimeUs max_release_jitter_us{0};
    std::uint64_t host_exec_ns_min{UINT64_MAX};
    std::uint64_t host_exec_ns_max{0};
    std::uint64_t host_exec_ns_sum{0};
};

} // namespace uav::runtime
