// SPDX-License-Identifier: MIT
//
// Live monocular camera capture loop: pull the newest MJPEG frame from the
// V4L2 source, record it when --record is active and hand it to the decoder.
#pragma once

#include <atomic>

#include "capture/frame_decoder.hpp"
#include "core/clock_mapper.hpp"
#include "core/frame_buffer.hpp"
#include "flyrat/hardware/mono_jpeg_source.hpp"

namespace flyrat::pilot {

class BagWriter;

struct CameraLoopContext {
    flyrat::hardware::MonoJpegSource* camera = nullptr;
    const ClockMapper* clock = nullptr;
    FrameDecoder* decoder = nullptr;
    FrameBuffer* frame_buffer = nullptr;
    BagWriter* bag = nullptr;
    double warmup_s = 1.0;
    std::atomic<bool>* stop = nullptr;
};

// Runs until *stop is set. Intended to be the body of the camera thread.
void run_camera_loop(const CameraLoopContext& ctx);

} // namespace flyrat::pilot
