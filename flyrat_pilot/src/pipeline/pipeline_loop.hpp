// SPDX-License-Identifier: MIT
//
// The per-frame processing loop: waits for a decoded frame, feeds IMU and
// images to the estimator, corrects the vertical state with the ToF, publishes
// the pose and records the per-frame timings.
#pragma once

#include <atomic>
#include <cstdint>
#include <iosfwd>
#include <mutex>
#include <optional>

#include <Eigen/Core>

#include "flyrat/hardware/tof.hpp"

namespace flyrat::hardware {
class StereoJpegSource;
}

namespace flyrat::odometry {
class Odometry;
}

namespace flyrat::pilot {

class BagWriter;
class ControlSnapshot;
class FrameBuffer;
class FrameDecoder;
class ImuBuffer;
class PoseStream;
class TraceWriter;
class VerticalPipeline;
struct Options;

struct PipelineContext {
    const Options* options = nullptr;
    flyrat::odometry::Odometry* odometry = nullptr;
    VerticalPipeline* vertical = nullptr;
    FrameBuffer* frame_buffer = nullptr;
    ImuBuffer* imu_buffer = nullptr;
    FrameDecoder* decoder = nullptr;
    flyrat::hardware::StereoJpegSource* camera = nullptr;
    PoseStream* pose_stream = nullptr;
    TraceWriter* trace = nullptr;
    BagWriter* bag = nullptr;
    // Null when --velocity-log was not given.
    std::ostream* velocity_log = nullptr;
    ControlSnapshot* control = nullptr;

    std::mutex* tof_mutex = nullptr;
    std::optional<flyrat::hardware::TofFrame>* latest_down_tof = nullptr;
    double* latest_down_tof_stamp_s = nullptr;
    const std::atomic<std::uint64_t>* tof_frames = nullptr;
    const std::atomic<std::uint64_t>* replay_frames = nullptr;
    const std::atomic<bool>* replay_finished = nullptr;

    std::atomic<bool>* stop = nullptr;
    std::atomic<bool>* reset = nullptr;
    Eigen::Matrix4d T_body_camera = Eigen::Matrix4d::Identity();
    bool replaying = false;
};

struct PipelineResult {
    std::uint64_t processed = 0;
    double duration_s = 0.0;
};

// Runs until `stop` is raised, the replay finishes or --max-frames is reached.
// On return `stop` is left as the loop set it.
PipelineResult run_pipeline(PipelineContext& context);

} // namespace flyrat::pilot
