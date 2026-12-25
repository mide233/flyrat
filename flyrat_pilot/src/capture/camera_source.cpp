// SPDX-License-Identifier: MIT
//
// Live camera capture loop. See camera_source.hpp.
#include "capture/camera_source.hpp"

#include <chrono>
#include <thread>

#include "flyrat/thread_name.hpp"
#include "sensor_bag.hpp"

namespace flyrat::pilot {

namespace {
using Clock = std::chrono::steady_clock;
}

void run_camera_loop(const CameraLoopContext& ctx)
{
    flyrat::setThreadName("pilot-decode");
    flyrat::pinThreadForRole(flyrat::ThreadRole::kSensorIo);
    const auto warmup_end = Clock::now()
        + std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(ctx.warmup_s));
    double last_stamp = -1.0;
    while (!*ctx.stop) {
        auto frame = ctx.camera->takeLatest();
        if (!frame) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        if (Clock::now() < warmup_end) {
            continue;
        }
        const double stamp_s = ctx.clock->toEpoch(frame->stamp);
        if (stamp_s <= last_stamp + 1e-6) {
            continue;
        }
        last_stamp = stamp_s;
        if (ctx.bag) {
            ctx.bag->writeFrame(frame->sequence, stamp_s,
                frame->jpeg.data(), frame->jpeg.size());
        }
        ctx.decoder->decode_and_push(
            frame->jpeg, frame->sequence, stamp_s, *ctx.frame_buffer);
    }
}

} // namespace flyrat::pilot
