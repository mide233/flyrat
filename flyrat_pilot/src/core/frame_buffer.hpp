// SPDX-License-Identifier: MIT
//
// Latest-frame handoff from the capture/replay thread to the SLAM loop. Only
// the newest frame is kept: the SLAM loop always wants the freshest image and a
// slow frame must not queue up behind it.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <opencv2/core.hpp>

namespace flyrat::pilot {

struct FramePacket {
    // The MPP decoder owns the NV12/NV16 luma plane, the CPU fallback owns a
    // cv::Mat. `image` is a strided grayscale view into one of them; keeping
    // the owner alive keeps that view valid in the queue.
    std::shared_ptr<std::vector<std::uint8_t>> storage;
    cv::Mat owner;
    cv::Mat image;
    double stamp_s = 0.0;
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point decoded_at {};
    double decode_ms = 0.0;
};

class FrameBuffer {
public:
    void push(FramePacket packet);
    std::optional<FramePacket> takeLatest();
    std::optional<FramePacket> waitTakeLatest(std::chrono::milliseconds timeout);
    std::uint64_t received() const;

private:
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::optional<FramePacket> latest_;
    std::uint64_t received_ = 0;
};

} // namespace flyrat::pilot
