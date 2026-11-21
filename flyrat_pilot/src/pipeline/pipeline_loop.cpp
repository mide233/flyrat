// SPDX-License-Identifier: MIT
#include "pipeline/pipeline_loop.hpp"

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>

#include "app_options.hpp"
#include "capture/frame_decoder.hpp"
#include "control/control_thread.hpp"
#include "core/frame_buffer.hpp"
#include "core/imu_buffer.hpp"
#include "core/odometry_state.hpp"
#include "diagnostics/trace_writer.hpp"
#include "flyrat/hardware/stereo_jpeg_source.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "pipeline/vertical_pipeline.hpp"
#include "sensor_bag.hpp"
#include "slam/pose_stream.hpp"

namespace flyrat::pilot {

namespace {

using Clock = std::chrono::steady_clock;

double processCpuTimeSeconds()
{
    timespec value {};
    if (::clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &value) != 0) {
        return 0.0;
    }
    return static_cast<double>(value.tv_sec)
        + static_cast<double>(value.tv_nsec) * 1e-9;
}

} // namespace

PipelineResult run_pipeline(PipelineContext& context)
{
    const Clock::time_point run_start = Clock::now();

    const Options& options = *context.options;
    flyrat::odometry::Odometry& odometry = *context.odometry;
    VerticalPipeline& vertical_pipeline = *context.vertical;
    FrameBuffer& frame_buffer = *context.frame_buffer;
    ImuBuffer& imu_buffer = *context.imu_buffer;
    FrameDecoder& decoder = *context.decoder;
    flyrat::hardware::StereoJpegSource& camera = *context.camera;
    PoseStream& pose_stream = *context.pose_stream;
    TraceWriter& trace = *context.trace;
    BagWriter* bag = context.bag;
    std::ostream* velocity_log = context.velocity_log;
    ControlSnapshot& control_snapshot = *context.control;
    std::mutex& tof_state_mutex = *context.tof_mutex;
    std::optional<flyrat::hardware::TofFrame>& latest_down_tof
        = *context.latest_down_tof;
    double& latest_down_tof_stamp_s = *context.latest_down_tof_stamp_s;
    const std::atomic<std::uint64_t>& tof_frames = *context.tof_frames;
    const std::atomic<std::uint64_t>& replay_frames
        = *context.replay_frames;
    const std::atomic<bool>& replay_finished = *context.replay_finished;
    std::atomic<bool>& stop = *context.stop;
    std::atomic<bool>& reset = *context.reset;
    const Eigen::Matrix4d& T_body_camera = context.T_body_camera;
    const bool replaying = context.replaying;

    double last_frame_s = -1.0;
    double last_pose_s = -1.0;
    std::uint64_t processed = 0;
    std::uint64_t published = 0;
    std::uint64_t invalid = 0;
    std::uint64_t skipped = 0;
    auto last_report = Clock::now();
    std::uint64_t last_report_processed = 0;
    std::uint64_t last_report_received = frame_buffer.received();
    double track_ms_sum = 0.0;
    double track_ms_max = 0.0;
    double age_ms_sum = 0.0;
    double age_ms_max = 0.0;
    std::uint64_t report_frames = 0;
    double last_cpu_s = processCpuTimeSeconds();

    double last_processed_wall_s = -1.0;

    while (!stop) {
        if (reset.exchange(false)) {
            odometry.reset();
            vertical_pipeline.reset();
            last_frame_s = -1.0;
            last_pose_s = -1.0;
            std::cerr << "flyrat_pilot: odometry reset\n";
        }

        auto frame = frame_buffer.takeLatest();
        if (!frame) {
            if (replaying && replay_finished) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        const auto dequeued_at = Clock::now();
        const double queue_ms
            = std::chrono::duration<double, std::milli>(
                  dequeued_at - frame->decoded_at)
                  .count();
        if (frame->stamp_s <= last_frame_s + 1e-6) {
            continue;
        }
        const double now_s = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch())
                                 .count();
        if (now_s - frame->stamp_s > 0.5) {
            ++skipped;
            continue;
        }

        const double end_s = frame->stamp_s + options.imu_lookahead;
        const auto wait_start = Clock::now();
        if (!imu_buffer.waitFor(end_s, std::chrono::milliseconds(100))) {
            ++skipped;
            last_frame_s = frame->stamp_s;
            continue;
        }
        const double imu_wait_ms = std::chrono::duration<double, std::milli>(
            Clock::now() - wait_start)
                                       .count();
        const double begin_s = last_frame_s >= 0.0
            ? last_frame_s
            : frame->stamp_s - options.imu_history;
        const auto collect_start = Clock::now();
        auto imu = imu_buffer.collect(begin_s, end_s);
        const double collect_ms = std::chrono::duration<double, std::milli>(
            Clock::now() - collect_start)
                                      .count();
        if (imu.empty()) {
            ++skipped;
            last_frame_s = frame->stamp_s;
            continue;
        }
        const auto track_start = Clock::now();
        const double track_age_ms
            = (std::chrono::duration<double>(
                   std::chrono::system_clock::now().time_since_epoch())
                      .count()
                  - frame->stamp_s)
            * 1000.0;
        const auto result = odometry.track(
            flyrat::odometry::ImageView { frame->left.cols, frame->left.rows,
                static_cast<int>(frame->left.step),
                frame->left.ptr<std::uint8_t>() },
            flyrat::odometry::ImageView { frame->right.cols, frame->right.rows,
                static_cast<int>(frame->right.step),
                frame->right.ptr<std::uint8_t>() },
            frame->stamp_s, imu);
        const double track_ms
            = std::chrono::duration<double, std::milli>(
                  Clock::now() - track_start)
                  .count();
        track_ms_sum += track_ms;
        track_ms_max = std::max(track_ms_max, track_ms);
        age_ms_sum += track_age_ms;
        age_ms_max = std::max(age_ms_max, track_age_ms);
        ++report_frames;
        last_frame_s = frame->stamp_s;
        ++processed;

        flyrat::sensors::PosePayload payload;
        const auto publish_start = Clock::now();
        payload.state = stateCode(result.state);
        double report_vz = 0.0;
        double report_tof_h = 0.0;
        double report_tof_age = 0.0;
        bool report_tof_valid = false;
        bool report_vertical_valid = false;
        double tof_ms = 0.0;
        double vertical_ms = 0.0;
        double bag_ms = 0.0;
        double csv_ms = 0.0;
        if (result.pose.valid) {
            Eigen::Matrix4d T_world_camera = Eigen::Matrix4d::Identity();
            T_world_camera.block<3, 3>(0, 0)
                = result.pose.orientation.toRotationMatrix();
            T_world_camera.block<3, 1>(0, 3) = result.pose.position;
            const Eigen::Matrix4d T_world_body
                = T_world_camera * T_body_camera.inverse();
            Eigen::Quaterniond orientation(T_world_body.block<3, 3>(0, 0));
            orientation.normalize();

            const double raw_z = T_world_body(2, 3);
            Eigen::Vector3d world_velocity = result.velocity.world;

            std::optional<flyrat::hardware::TofFrame> tof_frame;
            double tof_stamp_s = 0.0;
            {
                std::lock_guard<std::mutex> lock(tof_state_mutex);
                tof_frame = latest_down_tof;
                tof_stamp_s = latest_down_tof_stamp_s;
            }
            const VerticalSample vertical
                = vertical_pipeline.update(result.timestamp, raw_z,
                    world_velocity, result.velocity.valid, tof_frame,
                    tof_stamp_s, options.tof_delay_ms / 1000.0, orientation);
            const double corrected_z = vertical.z;
            const double corrected_vz = vertical.vz;
            tof_ms = vertical.tof_ms;
            vertical_ms = vertical.vertical_ms;
            report_vz = corrected_vz;
            report_tof_h = vertical.tof_height;
            report_tof_age
                = std::isfinite(vertical.tof_age_s) ? vertical.tof_age_s : -1.0;
            report_tof_valid = vertical.tof_valid;
            report_vertical_valid = vertical.vertical_valid;

            {
                std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                auto& state = control_snapshot.state;
                state.vio_valid = result.velocity.valid
                    && result.state == flyrat::odometry::State::kTracking;
                state.yaw_rad = std::atan2(
                    T_world_body(1, 0), T_world_body(0, 0));
                state.velocity_world = world_velocity;
                state.body_to_world = orientation;
                state.have_body_attitude = true;
                state.corrected_vz = corrected_vz;
                state.vertical_valid = vertical.vertical_valid;
                state.vio_stamp_s
                    = std::chrono::duration<double>(
                          Clock::now().time_since_epoch())
                          .count();
            }

            payload.position = { T_world_body(0, 3), T_world_body(1, 3),
                corrected_z };
            payload.orientation = { orientation.x(), orientation.y(),
                orientation.z(), orientation.w() };
            if (result.velocity.valid) {
                payload.velocity = { world_velocity.x(), world_velocity.y(),
                    corrected_vz };
                payload.velocity_valid = 1;
            }
            payload.vertical_valid = vertical.vertical_valid ? 1 : 0;
            payload.valid = 1;
            last_pose_s = result.timestamp;
            ++published;
            if (bag) {
                // Keep the raw VIO pose in the bag; the corrected output can
                // be reproduced offline with the recorded ToF stream.
                const auto bag_start = Clock::now();
                bag->writePose(result.timestamp, T_world_body.block<3, 1>(0, 3),
                    orientation, true, stateCode(result.state));
                bag_ms = std::chrono::duration<double, std::milli>(
                    Clock::now() - bag_start)
                             .count();
            }
            if (velocity_log) {
                const auto csv_start = Clock::now();
                writeVerticalCsvRow(*velocity_log, result.timestamp, raw_z,
                    world_velocity, vertical);
                csv_ms = std::chrono::duration<double, std::milli>(
                    Clock::now() - csv_start)
                             .count();
            }
        } else {
            ++invalid;
            std::lock_guard<std::mutex> lock(control_snapshot.mutex);
            auto& state = control_snapshot.state;
            state.vio_valid = false;
            state.vertical_valid = false;
            state.corrected_vz = 0.0;
        }

        const auto pose_start = Clock::now();
        pose_stream.publish(payload,
            static_cast<std::int64_t>(std::llround(
                (result.pose.valid ? result.timestamp : frame->stamp_s) * 1e9)));
        const double pose_ms = std::chrono::duration<double, std::milli>(
            Clock::now() - pose_start)
                                   .count();
        const double publish_ms = std::chrono::duration<double, std::milli>(
            Clock::now() - publish_start)
                                      .count();

        const auto processed_at = Clock::now();
        const double processed_wall_s
            = std::chrono::duration<double>(processed_at.time_since_epoch())
                  .count();
        const double interval_ms = last_processed_wall_s >= 0.0
            ? (processed_wall_s - last_processed_wall_s) * 1000.0
            : 0.0;
        last_processed_wall_s = processed_wall_s;

        TraceRow trace_row;
        trace_row.sequence = frame->sequence;
        trace_row.stamp_s = frame->stamp_s;
        trace_row.queue_ms = queue_ms;
        trace_row.decode_ms = frame->decode_ms;
        trace_row.imu_wait_ms = imu_wait_ms;
        trace_row.collect_ms = collect_ms;
        trace_row.track_ms = track_ms;
        trace_row.tof_ms = tof_ms;
        trace_row.vertical_ms = vertical_ms;
        trace_row.pose_ms = pose_ms;
        trace_row.bag_ms = bag_ms;
        trace_row.csv_ms = csv_ms;
        trace_row.publish_ms = publish_ms;
        trace_row.interval_ms = interval_ms;
        trace_row.age_ms = track_age_ms;
        trace_row.tof_age_ms = report_tof_age;
        trace_row.tof_valid = report_tof_valid ? 1 : 0;
        trace_row.vertical_valid = report_vertical_valid ? 1 : 0;
        trace_row.state = stateCode(result.state);
        trace_row.valid = result.pose.valid ? 1 : 0;
        trace.row(trace_row);

        const auto now = Clock::now();
        if (now - last_report >= std::chrono::seconds(2)) {
            const double wall_s
                = std::chrono::duration<double>(now - last_report).count();
            const double cpu_s = processCpuTimeSeconds();
            const double cpu_pct = (cpu_s - last_cpu_s) / wall_s * 100.0;
            struct rusage usage {
            };
            getrusage(RUSAGE_SELF, &usage);
            const auto received = frame_buffer.received();
            const auto camera_stats = camera.stats();
            const std::uint64_t source_frames
                = replaying ? replay_frames.load() : camera_stats.frames;
            const int source_running = replaying ? 1 : camera_stats.running;
            const int source_errors = replaying ? 0 : camera_stats.errors;
            const std::uint64_t source_throttled
                = replaying ? 0 : camera_stats.throttled;
            const double camera_fps
                = (received - last_report_received) / wall_s;
            const double slam_fps
                = (processed - last_report_processed) / wall_s;
            const double track_avg
                = report_frames > 0 ? track_ms_sum / report_frames : 0.0;
            const double age_avg
                = report_frames > 0 ? age_ms_sum / report_frames : 0.0;
            std::cerr << "flyrat_pilot: state=" << stateName(result.state)
                      << " frames=" << processed
                      << " poses=" << published
                      << " invalid=" << invalid
                      << " skipped=" << skipped
                      << " imu=" << imu_buffer.size()
                      << " tof=" << tof_frames.load()
                      << " vz=" << report_vz
                      << " tof_h=" << report_tof_h
                      << " tof_age=" << report_tof_age
                      << " vflag=" << (report_vertical_valid ? 1 : 0)
                      << " camera_drops=" << decoder.errors()
                      << " decode_fallbacks=" << decoder.fallbacks()
                      << " cam_frames=" << source_frames
                      << " cam_running=" << source_running
                      << " cam_errors=" << source_errors
                      << " cam_throttled=" << source_throttled
                      << " camera_fps=" << camera_fps
                      << " slam_fps=" << slam_fps
                      << " track_ms=" << track_avg << "/" << track_ms_max
                      << " age_ms=" << age_avg << "/" << age_ms_max
                      << " cpu=" << cpu_pct
                      << "% rss_mb=" << usage.ru_maxrss / 1024.0
                      << " t=" << last_pose_s << "\n";
            last_report = now;
            last_report_processed = processed;
            last_report_received = received;
            last_cpu_s = cpu_s;
            track_ms_sum = 0.0;
            track_ms_max = 0.0;
            age_ms_sum = 0.0;
            age_ms_max = 0.0;
            report_frames = 0;
        }

        if (options.max_frames > 0
            && processed >= static_cast<std::uint64_t>(options.max_frames)) {
            break;
        }
    }
    return PipelineResult { processed,
        std::chrono::duration<double>(Clock::now() - run_start).count() };
}

} // namespace flyrat::pilot
