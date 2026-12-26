// SPDX-License-Identifier: MIT
//
// The per-frame processing loop: waits for a decoded mono frame, feeds IMU +
// downward ToF depth hint into OpenVINS, fuses the 1-D vertical filter, hands
// keyframes to the asynchronous LoopMapper, and publishes odometry + map
// telemetry to the host bridge.
#pragma once

#include <atomic>
#include <cstdint>
#include <iosfwd>
#include <mutex>
#include <optional>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "flyrat/hardware/tof.hpp"

namespace flyrat::hardware {
class MonoJpegSource;
}

namespace flyrat::odometry {
class Odometry;
}

namespace flyrat::mapping {
class LocalOccupancyGrid;
class LoopMapper;
}

namespace flyrat::pilot {

class BagWriter;
class ClockMapper;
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
    const ClockMapper* clock = nullptr;
    flyrat::odometry::Odometry* odometry = nullptr;
    flyrat::mapping::LoopMapper* mapper = nullptr;
    VerticalPipeline* vertical = nullptr;
    FrameBuffer* frame_buffer = nullptr;
    ImuBuffer* imu_buffer = nullptr;
    FrameDecoder* decoder = nullptr;
    flyrat::hardware::MonoJpegSource* camera = nullptr;
    PoseStream* pose_stream = nullptr;
    TraceWriter* trace = nullptr;
    BagWriter* bag = nullptr;
    // Null when --velocity-log was not given.
    std::ostream* velocity_log = nullptr;
    ControlSnapshot* control = nullptr;

    std::mutex* tof_mutex = nullptr;
    std::optional<flyrat::hardware::TofFrame>* latest_down_tof = nullptr;
    double* latest_down_tof_stamp_s = nullptr;
    std::optional<flyrat::hardware::TofFrame>* latest_front_tof = nullptr;
    double* latest_front_tof_stamp_s = nullptr;
    std::mutex* occ_mutex = nullptr;
    flyrat::mapping::LocalOccupancyGrid* occ_grid = nullptr;
    const std::atomic<std::uint64_t>* tof_frames = nullptr;
    const std::atomic<std::uint64_t>* replay_frames = nullptr;
    std::atomic<std::uint64_t>* consumed_frames = nullptr;
    const std::atomic<bool>* replay_finished = nullptr;

    std::atomic<bool>* stop = nullptr;
    std::atomic<bool>* reset = nullptr;
    Eigen::Isometry3d T_body_tof = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_body_tof_front = Eigen::Isometry3d::Identity();
    bool has_tof_front = false;
    float tof_fov_deg = 45.0f;
    float tof_min_range_m = 0.06f;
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
