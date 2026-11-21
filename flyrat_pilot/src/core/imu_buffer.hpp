// SPDX-License-Identifier: MIT
//
// IMU sample queue shared between the MSP reader thread and the SLAM loop.
// Samples older than five seconds are dropped so a stalled SLAM loop cannot
// grow the queue without bound.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <vector>

#include "flyrat/odometry/odometry.hpp"

namespace flyrat::pilot {

class ImuBuffer {
public:
    void push(const flyrat::odometry::ImuSample& sample);
    bool waitFor(double timestamp, std::chrono::milliseconds timeout);
    std::vector<flyrat::odometry::ImuSample> collect(double begin, double end) const;
    std::size_t size() const;
    double latest() const;

private:
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<flyrat::odometry::ImuSample> samples_;
};

} // namespace flyrat::pilot
