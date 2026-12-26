// SPDX-License-Identifier: MIT
//
// Bag replay loop: read a recorded sensor bag and feed it to the SLAM pipeline
// on the wall clock, as if the camera and IMU were live.
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "capture/frame_decoder.hpp"
#include "core/clock_mapper.hpp"
#include "core/frame_buffer.hpp"
#include "core/imu_buffer.hpp"
#include "flyrat/hardware/tof.hpp"

namespace flyrat::pilot {

struct ReplayLoopContext {
    std::string directory;
    const ClockMapper* clock = nullptr;
    int width = 0;
    int height = 0;
    FrameDecoder* decoder = nullptr;
    FrameBuffer* frame_buffer = nullptr;
    ImuBuffer* imu_buffer = nullptr;
    std::atomic<std::uint64_t>* replay_frames = nullptr;
    std::atomic<std::uint64_t>* consumed_frames = nullptr;
    std::atomic<bool>* replay_finished = nullptr;
    std::atomic<std::uint64_t>* tof_frames = nullptr;
    std::mutex* tof_mutex = nullptr;
    std::optional<flyrat::hardware::TofFrame>* latest_down_tof = nullptr;
    double* latest_down_tof_stamp_s = nullptr;
    std::optional<flyrat::hardware::TofFrame>* latest_front_tof = nullptr;
    double* latest_front_tof_stamp_s = nullptr;
    std::atomic<bool>* stop = nullptr;
    bool fast = false;
    double imu_lookahead_s = 0.010;
};

// Runs until the bag ends or *stop is set. Intended to be the body of the
// replay thread.
void run_replay_loop(const ReplayLoopContext& ctx);

} // namespace flyrat::pilot
