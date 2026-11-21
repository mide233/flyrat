// SPDX-License-Identifier: MIT
//
// Maps CLOCK_MONOTONIC timestamps (MSP and V4L2) to Unix-epoch seconds. The
// offset is sampled once: both clocks come from the same kernel oscillator, so
// drift over a flight is far below the camera/IMU tolerances.
#pragma once

#include <chrono>

namespace flyrat::pilot {

class ClockMapper {
public:
    ClockMapper()
    {
        const auto now = std::chrono::steady_clock::now().time_since_epoch();
        const auto wall = std::chrono::system_clock::now().time_since_epoch();
        offset_s_ = std::chrono::duration<double>(wall - now).count();
    }

    double toEpoch(std::chrono::steady_clock::time_point stamp) const
    {
        return std::chrono::duration<double>(stamp.time_since_epoch()).count()
            + offset_s_;
    }

private:
    double offset_s_ = 0.0;
};

} // namespace flyrat::pilot
