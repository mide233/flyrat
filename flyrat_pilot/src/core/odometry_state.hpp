// SPDX-License-Identifier: MIT
//
// Odometry state helpers shared by the pipeline and its diagnostics.
#pragma once

#include <cstdint>

#include "flyrat/odometry/odometry.hpp"

namespace flyrat::pilot {

inline const char* stateName(flyrat::odometry::State state)
{
    switch (state) {
    case flyrat::odometry::State::kNotInitialized:
        return "not_initialized";
    case flyrat::odometry::State::kTracking:
        return "tracking";
    case flyrat::odometry::State::kRecentlyLost:
        return "recently_lost";
    case flyrat::odometry::State::kLost:
        return "lost";
    }
    return "unknown";
}

inline std::uint8_t stateCode(flyrat::odometry::State state)
{
    return static_cast<std::uint8_t>(state);
}

} // namespace flyrat::pilot
