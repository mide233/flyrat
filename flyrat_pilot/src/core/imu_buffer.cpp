// SPDX-License-Identifier: MIT
//
// IMU sample queue. See imu_buffer.hpp.
#include "core/imu_buffer.hpp"

namespace flyrat::pilot {

void ImuBuffer::push(const flyrat::odometry::ImuSample& sample)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        samples_.push_back(sample);
        while (!samples_.empty()
            && samples_.front().timestamp < sample.timestamp - 5.0) {
            samples_.pop_front();
        }
    }
    cv_.notify_all();
}

bool ImuBuffer::waitFor(double timestamp, std::chrono::milliseconds timeout)
{
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [&] {
        return !samples_.empty() && samples_.back().timestamp > timestamp;
    });
}

std::vector<flyrat::odometry::ImuSample> ImuBuffer::collect(
    double begin, double end) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<flyrat::odometry::ImuSample> result;
    for (const auto& sample : samples_) {
        if (sample.timestamp > begin && sample.timestamp <= end) {
            result.push_back(sample);
        }
    }
    return result;
}

std::size_t ImuBuffer::size() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return samples_.size();
}

double ImuBuffer::latest() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return samples_.empty() ? -1.0 : samples_.back().timestamp;
}

} // namespace flyrat::pilot
