#pragma once

#include "ports/platform_ports.hpp"

namespace uav::platform {

class VirtualClock final : public ports::IClock {
public:
    bool advance_to(domain::TimeUs t_us) noexcept {
        if (t_us < now_us_) return false;
        now_us_ = t_us;
        return true;
    }

    bool advance_by(domain::TimeUs dt_us) noexcept {
        if (dt_us > (UINT64_MAX - now_us_)) return false;
        now_us_ += dt_us;
        return true;
    }

    void reset(domain::TimeUs t_us = 0u) noexcept { now_us_ = t_us; }

    domain::TimeUs now_us() const noexcept override { return now_us_; }

private:
    domain::TimeUs now_us_{0};
};

} // namespace uav::platform
