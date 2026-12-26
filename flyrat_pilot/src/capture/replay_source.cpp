// SPDX-License-Identifier: MIT
//
// Bag replay loop. See replay_source.hpp.
#include "capture/replay_source.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

#include <Eigen/Core>

#include "flyrat/thread_name.hpp"
#include "sensor_bag.hpp"

namespace flyrat::pilot {

namespace {

using Clock = std::chrono::steady_clock;

bool decode_tof_record(const std::vector<std::uint8_t>& payload,
    flyrat::hardware::TofFrame& frame)
{
    if (payload.size() < 8) {
        return false;
    }
    const int zone_count = payload[3];
    if (zone_count < 0 || zone_count > flyrat::hardware::kTofMaxZones
        || payload.size() != 8U + 4U * static_cast<std::size_t>(zone_count)) {
        return false;
    }
    frame.sensor = payload[0];
    frame.resolution = payload[1];
    frame.silicon_temp_degc = static_cast<std::int8_t>(payload[2]);
    std::uint32_t sequence = 0;
    std::memcpy(&sequence, payload.data() + 4, sizeof(sequence));
    frame.sequence = sequence;
    for (int i = 0; i < zone_count; ++i) {
        const std::size_t offset = 8U + 4U * static_cast<std::size_t>(i);
        std::int16_t distance = 0;
        std::memcpy(&distance, payload.data() + offset, sizeof(distance));
        frame.zones[static_cast<std::size_t>(i)].distance_mm = distance;
        frame.zones[static_cast<std::size_t>(i)].target_status
            = payload[offset + 2];
        frame.zones[static_cast<std::size_t>(i)].nb_target = payload[offset + 3];
    }
    return true;
}

} // namespace

void run_replay_loop(const ReplayLoopContext& ctx)
{
    flyrat::setThreadName("pilot-replay");
    BagReader reader;
    if (!reader.open(ctx.directory)) {
        std::cerr << "flyrat_pilot: " << reader.lastError() << "\n";
        *ctx.stop = true;
        return;
    }
    const auto& info = reader.info();
    std::cerr << "flyrat_pilot: replaying " << reader.path() << ": "
              << info.frames << " frames, " << info.imu_samples
              << " IMU samples, " << info.duration_s << " s, " << info.width
              << "x" << info.height << "@" << info.fps << " fps\n";
    if (info.width != static_cast<std::uint32_t>(ctx.width)
        || info.height != static_cast<std::uint32_t>(ctx.height)) {
        std::cerr << "flyrat_pilot: warning: bag is " << info.width << "x"
                  << info.height << ", expected " << ctx.width << "x"
                  << ctx.height << "\n";
    }

    // Replay sensor time on the wall clock so the SLAM stale-frame check, IMU
    // lookahead and age metrics keep their usual meaning.
    const auto wall_start = Clock::now() + std::chrono::seconds(1);
    const double base_stamp = info.first_stamp_s;
    const double base_epoch = ctx.fast
        ? info.first_stamp_s
        : (ctx.clock
                  ? ctx.clock->toEpoch(wall_start)
                  : std::chrono::duration<double>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count()
                      + 1.0);

    std::uint64_t pushed_frames = 0;
    double sync_after_s = -1.0;

    auto wait_consumed = [&](std::chrono::milliseconds max_wait) {
        if (!ctx.consumed_frames) {
            return;
        }
        const auto deadline = Clock::now() + max_wait;
        while (!*ctx.stop && ctx.consumed_frames->load() < pushed_frames
            && Clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
    };

    BagRecord record;
    while (!*ctx.stop && reader.next(record)) {
        const double stamp_s = base_epoch + (record.stamp_s - base_stamp);
        if (!ctx.fast) {
            const auto target = wall_start
                + std::chrono::duration_cast<Clock::duration>(
                    std::chrono::duration<double>(record.stamp_s - base_stamp));
            while (!*ctx.stop && Clock::now() < target) {
                const auto left = target - Clock::now();
                std::this_thread::sleep_for(std::min<Clock::duration>(
                    left, std::chrono::milliseconds(20)));
            }
        }
        if (*ctx.stop) {
            break;
        }
        // Stop after the last image frame (plus a small margin): the tail of a
        // live bag may contain IMU-only records written while the process was
        // shutting down.
        if (reader.info().last_frame_stamp_s > 0.0
            && record.stamp_s > reader.info().last_frame_stamp_s + 0.5) {
            break;
        }
        if (record.type
            == static_cast<std::uint32_t>(BagReader::Type::kFrame)) {
            if (ctx.fast && pushed_frames > 0) {
                // Ensure the previous frame finished before pushing the next
                // frame into the latest-only FrameBuffer.
                wait_consumed(std::chrono::seconds(5));
                sync_after_s = -1.0;
            }
            ++*ctx.replay_frames;
            if (ctx.fast) {
                ++pushed_frames;
                sync_after_s = stamp_s + ctx.imu_lookahead_s;
            }
            ctx.decoder->decode_and_push(
                record.payload, record.sequence, stamp_s, *ctx.frame_buffer);
        } else if (record.type
            == static_cast<std::uint32_t>(BagReader::Type::kImu)) {
            if (record.payload.size() != 6 * sizeof(double)) {
                continue;
            }
            double values[6];
            std::memcpy(values, record.payload.data(), sizeof(values));
            flyrat::odometry::ImuSample sample;
            sample.timestamp = stamp_s;
            sample.accel = Eigen::Vector3d(values[0], values[1], values[2]);
            sample.gyro = Eigen::Vector3d(values[3], values[4], values[5]);
            ctx.imu_buffer->push(sample);
            if (ctx.fast && sync_after_s > 0.0 && stamp_s > sync_after_s) {
                // Push this sample FIRST so imu_buffer.waitFor(end_s) wakes
                // immediately, then wait for SLAM to finish before advancing
                // ToF or subsequent frames.
                wait_consumed(std::chrono::seconds(5));
                sync_after_s = -1.0;
            }
        } else if (record.type
            == static_cast<std::uint32_t>(BagReader::Type::kTof)) {
            flyrat::hardware::TofFrame tof_frame;
            if (!decode_tof_record(record.payload, tof_frame)) {
                continue;
            }
            ++*ctx.tof_frames;
            if (tof_frame.sensor == 0) {
                std::lock_guard<std::mutex> lock(*ctx.tof_mutex);
                *ctx.latest_down_tof = tof_frame;
                *ctx.latest_down_tof_stamp_s = stamp_s;
            } else if (tof_frame.sensor == 1 && ctx.latest_front_tof
                && ctx.latest_front_tof_stamp_s) {
                std::lock_guard<std::mutex> lock(*ctx.tof_mutex);
                *ctx.latest_front_tof = tof_frame;
                *ctx.latest_front_tof_stamp_s = stamp_s;
            }
        }
    }
    // Let the SLAM loop consume the last decoded frame.
    if (ctx.fast) {
        wait_consumed(std::chrono::seconds(5));
    } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    *ctx.replay_finished = true;
}

} // namespace flyrat::pilot
