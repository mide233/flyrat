// SPDX-License-Identifier: MIT
#include "pipeline/pipeline_loop.hpp"

#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "app_options.hpp"
#include "capture/frame_decoder.hpp"
#include "control/control_thread.hpp"
#include "core/clock_mapper.hpp"
#include "core/frame_buffer.hpp"
#include "core/imu_buffer.hpp"
#include "core/odometry_state.hpp"
#include "diagnostics/trace_writer.hpp"
#include "flyrat/estimation/tof_height.hpp"
#include "flyrat/hardware/mono_jpeg_source.hpp"
#include "flyrat/mapping/local_occupancy_grid.hpp"
#include "flyrat/mapping/loop_mapper.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "flyrat/thread_name.hpp"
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

std::vector<std::uint8_t> copyContiguousGray(const cv::Mat& img)
{
    std::vector<std::uint8_t> out(
        static_cast<std::size_t>(img.rows) * static_cast<std::size_t>(img.cols));
    if (img.isContinuous()) {
        std::memcpy(out.data(), img.data, out.size());
    } else {
        for (int r = 0; r < img.rows; ++r) {
            std::memcpy(out.data() + static_cast<std::size_t>(r) * img.cols,
                img.ptr<std::uint8_t>(r), static_cast<std::size_t>(img.cols));
        }
    }
    return out;
}

} // namespace

PipelineResult run_pipeline(PipelineContext& context)
{
    const Clock::time_point run_start = Clock::now();

    const Options& options = *context.options;
    flyrat::odometry::Odometry& odometry = *context.odometry;
    flyrat::mapping::LoopMapper* mapper = context.mapper;
    VerticalPipeline& vertical_pipeline = *context.vertical;
    FrameBuffer& frame_buffer = *context.frame_buffer;
    ImuBuffer& imu_buffer = *context.imu_buffer;
    FrameDecoder& decoder = *context.decoder;
    flyrat::hardware::MonoJpegSource& camera = *context.camera;
    PoseStream& pose_stream = *context.pose_stream;
    TraceWriter& trace = *context.trace;
    BagWriter* bag = context.bag;
    std::ostream* velocity_log = context.velocity_log;
    ControlSnapshot& control_snapshot = *context.control;
    std::mutex& tof_state_mutex = *context.tof_mutex;
    std::optional<flyrat::hardware::TofFrame>& latest_down_tof
        = *context.latest_down_tof;
    double& latest_down_tof_stamp_s = *context.latest_down_tof_stamp_s;
    std::optional<flyrat::hardware::TofFrame>* latest_front_tof
        = context.latest_front_tof;
    double* latest_front_tof_stamp_s = context.latest_front_tof_stamp_s;
    const std::atomic<std::uint64_t>& tof_frames = *context.tof_frames;
    const std::atomic<std::uint64_t>& replay_frames
        = *context.replay_frames;
    const std::atomic<bool>& replay_finished = *context.replay_finished;
    std::atomic<bool>& stop = *context.stop;
    std::atomic<bool>& reset = *context.reset;
    const Eigen::Isometry3d& T_body_tof = context.T_body_tof;
    const Eigen::Isometry3d& T_body_tof_front = context.T_body_tof_front;
    const bool has_tof_front = context.has_tof_front;
    const float tof_fov_deg = context.tof_fov_deg;
    const float tof_min_range_m = context.tof_min_range_m;
    const bool replaying = context.replaying;

    double last_frame_s = -1.0;
    // Align ToF height extractor with calibrated T_body_tof & FoV so per-zone
    // tilt projection and planar flatness filtering match the physical rig.
    vertical_pipeline.tof_config_mut().R_body_tof = T_body_tof.linear();
    vertical_pipeline.tof_config_mut().fov_deg = tof_fov_deg;
    vertical_pipeline.tof_config_mut().min_range_m = tof_min_range_m;

    flyrat::mapping::LocalOccupancyGrid local_occupancy_grid;
    flyrat::mapping::LocalOccupancyGrid& occupancy_grid
        = context.occ_grid ? *context.occ_grid : local_occupancy_grid;
    std::mutex* occ_mutex = context.occ_mutex;
    double last_occ_down_stamp_s = -1.0;
    double last_occ_front_stamp_s = -1.0;
    auto last_occ_publish = Clock::now();
    constexpr auto kOccPublishPeriod = std::chrono::milliseconds(500);
    std::uint32_t occ_publish_ticks = 0;
    // Dedicate big cores (A76 on Cubie A7Z) or cores 2-3 (RK3566) to
    // OpenVINS + OpenCV worker threads, isolated from RT I/O and LoopMapper.
    flyrat::pinThreadForRole(flyrat::ThreadRole::kSlamFrontend);
    double last_pose_s = -1.0;
    Eigen::Quaterniond last_attitude = Eigen::Quaterniond::Identity();
    bool have_attitude = false;

    std::uint64_t processed = 0;
    std::uint64_t published = 0;
    std::uint64_t invalid = 0;
    std::uint64_t skipped = 0;
    std::uint64_t tof_ekf_updates = 0;
    std::uint32_t last_published_loops = 0;
    auto last_map_publish = Clock::now();
    const auto map_publish_period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / std::max(0.1, options.map_publish_hz)));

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
    bool have_arm_state = false;
    bool prev_armed = false;
    bool had_armed_flight = false;
    bool post_disarm_reset_done = false;
    double disarmed_since_s = -1.0;
    double last_vio_z = 0.0;
    double last_vio_speed = 0.0;
    bool last_vio_ok = false;
    double last_tof_h_val = 0.0;
    bool last_tof_h_ok = false;

    while (!stop) {
        // Clean flight-cycle reset:
        //  1) After landing/disarming for >= 2 s following an armed flight,
        //     reset OpenVINS + map + vertical filter while motors are OFF so
        //     any hard-landing divergence never carries into the next flight.
        //  2) On disarmed->armed edge, clear map/vertical history; also reset
        //     OpenVINS immediately if it is already diverged on the ground.
        if (!replaying && options.control && options.reset_map_on_arm) {
            bool cur_armed = false;
            double status_stamp_s = 0.0;
            {
                std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                cur_armed = control_snapshot.state.armed;
                status_stamp_s = control_snapshot.state.status_stamp_s;
            }
            const double mono_now_s = std::chrono::duration<double>(
                Clock::now().time_since_epoch()).count();
            if (status_stamp_s > 0.0 && mono_now_s - status_stamp_s <= 0.5) {
                if (!have_arm_state) {
                    have_arm_state = true;
                    prev_armed = cur_armed;
                    had_armed_flight = cur_armed;
                    disarmed_since_s = cur_armed ? -1.0 : mono_now_s;
                } else {
                    if (cur_armed) {
                        had_armed_flight = true;
                        post_disarm_reset_done = false;
                    }
                    if (!cur_armed && prev_armed) {
                        disarmed_since_s = mono_now_s;
                    } else if (!cur_armed && had_armed_flight && !post_disarm_reset_done
                        && disarmed_since_s > 0.0
                        && (mono_now_s - disarmed_since_s) >= 2.0) {
                        odometry.reset();
                        vertical_pipeline.reset();
                        if (occ_mutex) {
                            std::lock_guard<std::mutex> lock(*occ_mutex);
                            occupancy_grid.reset();
                        } else {
                            occupancy_grid.reset();
                        }
                        last_occ_down_stamp_s = -1.0;
                        last_occ_front_stamp_s = -1.0;
                        if (mapper) {
                            mapper->reset();
                        }
                        last_frame_s = -1.0;
                        last_pose_s = -1.0;
                        have_attitude = false;
                        last_attitude = Eigen::Quaterniond::Identity();
                        last_published_loops = 0;
                        last_vio_ok = false;
                        post_disarm_reset_done = true;
                        std::cerr << "flyrat_pilot: post-flight ground reset after "
                                  << (mono_now_s - disarmed_since_s)
                                  << " s disarmed (reset OpenVINS, map, vertical filter)\n";
                    } else if (cur_armed && !prev_armed) {
                        const bool vio_diverged = last_vio_ok
                            && (std::fabs(last_vio_z) > 0.6
                                || last_vio_speed > 0.6
                                || (last_tof_h_ok
                                    && std::fabs(last_vio_z - last_tof_h_val) > 0.6));
                        if (disarmed_since_s > 0.0
                            && (mono_now_s - disarmed_since_s) >= 2.0) {
                            if (mapper) {
                                mapper->reset();
                            }
                            if (occ_mutex) {
                                std::lock_guard<std::mutex> lock(*occ_mutex);
                                occupancy_grid.reset();
                            } else {
                                occupancy_grid.reset();
                            }
                            last_occ_down_stamp_s = -1.0;
                            last_occ_front_stamp_s = -1.0;
                            vertical_pipeline.reset();
                            last_published_loops = 0;
                            std::cerr << "flyrat_pilot: arm detected after "
                                      << (mono_now_s - disarmed_since_s)
                                      << " s disarmed; cleared map and "
                                         "vertical filter\n";
                        }
                        if (vio_diverged) {
                            odometry.reset();
                            vertical_pipeline.reset();
                            last_frame_s = -1.0;
                            last_pose_s = -1.0;
                            have_attitude = false;
                            last_attitude = Eigen::Quaterniond::Identity();
                            last_vio_ok = false;
                            std::cerr << "flyrat_pilot: WARNING: VIO diverged at arm "
                                      << "(z=" << last_vio_z
                                      << " |v|=" << last_vio_speed
                                      << " tof=" << last_tof_h_val
                                      << "); forced OpenVINS reset\n";
                        }
                        disarmed_since_s = -1.0;
                    }
                    prev_armed = cur_armed;
                }
            }
        }

        if (reset.exchange(false)) {
            odometry.reset();
            vertical_pipeline.reset();
            if (occ_mutex) {
                std::lock_guard<std::mutex> lock(*occ_mutex);
                occupancy_grid.reset();
            } else {
                occupancy_grid.reset();
            }
            last_occ_down_stamp_s = -1.0;
            last_occ_front_stamp_s = -1.0;
            if (mapper) {
                mapper->reset();
            }
            last_frame_s = -1.0;
            last_pose_s = -1.0;
            have_attitude = false;
            last_attitude = Eigen::Quaterniond::Identity();
            last_published_loops = 0;
            std::cerr << "flyrat_pilot: odometry & map reset\n";
        }

        auto frame = frame_buffer.waitTakeLatest(std::chrono::milliseconds(5));
        if (!frame) {
            if (replaying && replay_finished) {
                break;
            }
            continue;
        }
        struct ConsumedGuard {
            std::atomic<std::uint64_t>* counter;
            ~ConsumedGuard()
            {
                if (counter) {
                    counter->fetch_add(1, std::memory_order_release);
                }
            }
        } consumed_guard { context.consumed_frames };
        const auto dequeued_at = Clock::now();
        const double queue_ms
            = std::chrono::duration<double, std::milli>(
                  dequeued_at - frame->decoded_at)
                  .count();
        if (frame->stamp_s <= last_frame_s + 1e-6) {
            continue;
        }
        const double now_s = context.clock
            ? context.clock->toEpoch(Clock::now())
            : std::chrono::duration<double>(
                  std::chrono::system_clock::now().time_since_epoch())
                  .count();
        if (!replaying && now_s - frame->stamp_s > 0.5) {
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

        // Snapshot latest downward & forward ToF frames once for OpenVINS,
        // the 1-D vertical filter, LoopMapper, and 3D rolling occupancy grid.
        std::optional<flyrat::hardware::TofFrame> tof_frame;
        double tof_stamp_s = 0.0;
        std::optional<flyrat::hardware::TofFrame> front_tof_frame;
        double front_tof_stamp_s = 0.0;
        {
            std::lock_guard<std::mutex> lock(tof_state_mutex);
            tof_frame = latest_down_tof;
            tof_stamp_s = latest_down_tof_stamp_s;
            if (latest_front_tof && latest_front_tof_stamp_s) {
                front_tof_frame = *latest_front_tof;
                front_tof_stamp_s = *latest_front_tof_stamp_s;
            }
        }

        double max_gyro_rad_s = 0.0;
        for (const auto& s : imu) {
            max_gyro_rad_s = std::max(max_gyro_rad_s, s.gyro.norm());
        }

        flyrat::odometry::TofDepthHint tof_hint;
        if (tof_frame && options.odometry_tof_ekf && max_gyro_rad_s <= 1.5) {
            const double tof_eff_stamp_s
                = tof_stamp_s - options.tof_delay_ms / 1000.0;
            const double tof_age = std::abs(frame->stamp_s - tof_eff_stamp_s);
            if (tof_age <= 0.15) {
                tof_hint.timestamp = tof_eff_stamp_s;
                const int res = std::max(1, std::min(tof_frame->resolution, 8));
                const int zone_count
                    = std::min(res * res, flyrat::hardware::kTofMaxZones);
                const float min_r = tof_min_range_m;
                const float max_r
                    = static_cast<float>(vertical_pipeline.tof_config().max_range_m);
                tof_hint.has_grid = true;
                tof_hint.grid_resolution = res;
                tof_hint.grid_fov_deg = tof_fov_deg;
                tof_hint.grid_min_range_m = min_r;
                tof_hint.grid_max_range_m = max_r;
                tof_hint.T_body_tof = T_body_tof;
                for (int zi = 0; zi < zone_count; ++zi) {
                    const auto& z = tof_frame->zones[static_cast<std::size_t>(zi)];
                    const float d = static_cast<float>(z.distance_mm) * 0.001f;
                    const bool ok = z.valid() && z.nb_target > 0
                        && std::isfinite(d) && d >= min_r && d <= max_r;
                    tof_hint.grid_valid[zi] = ok ? 1 : 0;
                    tof_hint.grid_depth_m[zi] = ok ? d : 0.0f;
                }

                const auto pre_h = flyrat::estimation::extract_downward_height(
                    *tof_frame,
                    have_attitude ? last_attitude : Eigen::Quaterniond::Identity(),
                    tof_eff_stamp_s,
                    vertical_pipeline.tof_config());
                if (pre_h.valid) {
                    tof_hint.valid = true;
                    tof_hint.height_m = pre_h.height_m;
                    tof_hint.sigma_m = options.odometry_tof_sigma;
                    tof_hint.timestamp = pre_h.stamp_s;
                }
            }
        }

        const auto track_start = Clock::now();
        const double track_now_s = context.clock
            ? context.clock->toEpoch(track_start)
            : std::chrono::duration<double>(
                  std::chrono::system_clock::now().time_since_epoch())
                  .count();
        const double track_age_ms = (track_now_s - frame->stamp_s) * 1000.0;
        const auto result = odometry.track(
            flyrat::odometry::ImageView { frame->image.cols, frame->image.rows,
                static_cast<int>(frame->image.step),
                frame->image.ptr<std::uint8_t>() },
            frame->stamp_s, imu,
            (tof_hint.valid || tof_hint.has_grid) ? &tof_hint : nullptr);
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
        if (result.tof_update_accepted) {
            ++tof_ekf_updates;
        }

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

        const std::int64_t publish_ns = static_cast<std::int64_t>(std::llround(
            (result.pose.valid ? result.timestamp : frame->stamp_s) * 1e9));

        if (result.pose.valid) {
            // OpenVINS directly outputs the FLU body pose T_odom_body.
            Eigen::Quaterniond orientation = result.pose.orientation;
            orientation.normalize();
            const Eigen::Matrix3d R_odom_body = orientation.toRotationMatrix();
            last_attitude = orientation;
            have_attitude = true;

            const Eigen::Vector3d& p_odom_body = result.pose.position;
            const double raw_z = p_odom_body.z();
            const Eigen::Vector3d world_velocity = result.velocity.world;

            // Run downward ToF extraction for diagnostics & LoopMapper metadata,
            // but keep OpenVINS 6-DoF (IMU + vision + strictly gated ToF EKF)
            // as the primary Z / Vz source so brief objects underneath and
            // 360-deg rolls/flips never yank the published vertical state.
            // Feed frame-interval mean gravity-subtracted world vertical accel
            // into the IMU-aided VerticalKalmanFilter (with separate floor_z
            // tracking so obstacle overflights never spike z or vz).
            double mean_az_world = 0.0;
            bool vertical_accel_valid = false;
            if (!imu.empty() && result.bias_valid) {
                double az_sum = 0.0;
                std::size_t az_n = 0;
                for (const auto& s : imu) {
                    const Eigen::Vector3d a_corr = s.accel - result.bias_accel;
                    if (!a_corr.allFinite()) {
                        continue;
                    }
                    const Eigen::Vector3d a_w = R_odom_body * a_corr;
                    az_sum += (a_w.z() - 9.80665);
                    ++az_n;
                }
                if (az_n > 0) {
                    mean_az_world = az_sum / static_cast<double>(az_n);
                    vertical_accel_valid = std::isfinite(mean_az_world);
                }
            }

            const VerticalSample vertical
                = vertical_pipeline.update(result.timestamp, raw_z,
                    world_velocity, result.velocity.valid, tof_frame,
                    tof_stamp_s, options.tof_delay_ms / 1000.0, orientation,
                    mean_az_world, vertical_accel_valid);
            const double fused_z = raw_z;
            const double fused_vz = result.velocity.valid ? world_velocity.z() : 0.0;
            tof_ms = vertical.tof_ms;
            vertical_ms = vertical.vertical_ms;
            report_vz = fused_vz;
            report_tof_h = vertical.tof_height;
            report_tof_age
                = std::isfinite(vertical.tof_age_s) ? vertical.tof_age_s : -1.0;
            report_tof_valid = vertical.tof_valid && (max_gyro_rad_s <= 1.5);
            report_vertical_valid = result.velocity.valid;
            last_vio_z = fused_z;
            last_vio_speed = world_velocity.allFinite() ? world_velocity.norm() : 0.0;
            last_vio_ok = result.pose.valid && result.velocity.valid;
            last_tof_h_val = vertical.tof_height;
            last_tof_h_ok = report_tof_valid;

            const bool vio_healthy = result.velocity.valid
                && result.state == flyrat::odometry::State::kTracking
                && world_velocity.allFinite()
                && world_velocity.norm() < 5.0;
            {
                std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                auto& state = control_snapshot.state;
                state.vio_valid = vio_healthy;
                state.yaw_rad = std::atan2(R_odom_body(1, 0), R_odom_body(0, 0));
                state.position_z = fused_z;
                state.position_world = Eigen::Vector3d(
                    p_odom_body.x(), p_odom_body.y(), fused_z);
                state.velocity_world = world_velocity;
                state.body_to_world = orientation;
                state.bias_accel = result.bias_valid
                    ? result.bias_accel
                    : Eigen::Vector3d::Zero();
                state.bias_gyro = result.bias_valid
                    ? result.bias_gyro
                    : Eigen::Vector3d::Zero();
                state.bias_valid = result.bias_valid;
                state.have_body_attitude = true;
                state.corrected_vz = fused_vz;
                state.vertical_valid = vio_healthy;
                state.vertical_kalman_valid = options.use_vertical_kalman
                    && vertical.vertical_valid && !vertical.degraded
                    && (max_gyro_rad_s <= 1.5);
                state.vertical_kalman_z = vertical.z;
                state.vertical_kalman_vz = vertical.vz;
                state.vio_epoch_s = result.timestamp;
                state.vio_time_offset_s = result.time_offset_s;
                state.vio_stamp_s
                    = std::chrono::duration<double>(
                          Clock::now().time_since_epoch())
                          .count();
            }

            payload.position = { p_odom_body.x(), p_odom_body.y(), fused_z };
            payload.orientation = { orientation.x(), orientation.y(),
                orientation.z(), orientation.w() };
            if (result.velocity.valid) {
                payload.velocity = { world_velocity.x(), world_velocity.y(),
                    fused_vz };
                payload.velocity_valid = 1;
            }
            payload.vertical_valid = result.velocity.valid ? 1 : 0;
            payload.valid = 1;
            last_pose_s = result.timestamp;
            ++published;

            // Feed asynchronous LoopMapper on recommended keyframes.
            if (mapper && result.is_keyframe) {
                flyrat::mapping::KeyframeInput kf;
                kf.timestamp = result.timestamp;
                kf.T_odom_body = Eigen::Isometry3d::Identity();
                kf.T_odom_body.linear() = R_odom_body;
                kf.T_odom_body.translation() = Eigen::Vector3d(
                    p_odom_body.x(), p_odom_body.y(), fused_z);
                kf.width = frame->image.cols;
                kf.height = frame->image.rows;
                kf.gray_image = copyContiguousGray(frame->image);
                kf.tof_height_m = vertical.tof_height;
                kf.tof_valid = report_tof_valid;

                if (tof_frame && max_gyro_rad_s <= 2.5) {
                    const auto tof_pts_sensor = flyrat::hardware::project_tof_points(
                        *tof_frame, tof_fov_deg, tof_min_range_m);
                    kf.tof_points_body.reserve(tof_pts_sensor.size());
                    for (const auto& pt : tof_pts_sensor) {
                        const Eigen::Vector3d p_body = T_body_tof
                            * Eigen::Vector3d(pt.x, pt.y, pt.z);
                        kf.tof_points_body.push_back(p_body.cast<float>());
                    }
                }

                if (!result.map_points.empty()) {
                    const Eigen::Isometry3d T_body_odom = kf.T_odom_body.inverse();
                    kf.visual_points_body.reserve(result.map_points.size());
                    for (const auto& mp : result.map_points) {
                        const Eigen::Vector3d p_body = T_body_odom * mp.position;
                        if (p_body.allFinite() && p_body.norm() < 15.0) {
                            kf.visual_points_body.push_back(p_body.cast<float>());
                        }
                    }
                }

                mapper->addKeyframe(std::move(kf));
            }

            // Integrate downward & forward ToF into the 3D rolling occupancy grid
            // only when VIO is healthy and angular rate is calm.
            if (vio_healthy && max_gyro_rad_s <= 1.2) {
                Eigen::Isometry3d T_odom_body = Eigen::Isometry3d::Identity();
                T_odom_body.linear() = R_odom_body;
                T_odom_body.translation() = Eigen::Vector3d(
                    p_odom_body.x(), p_odom_body.y(), fused_z);

                constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
                const double half_tan = std::tan(0.5 * tof_fov_deg * kDegToRad);
                auto collectFreeRays = [&](const flyrat::hardware::TofFrame& f,
                                           const Eigen::Isometry3d& T_odom_sensor,
                                           double free_depth_m) {
                    std::vector<Eigen::Vector3d> frees;
                    const int n = f.resolution;
                    if (n != 4 && n != 8) {
                        return frees;
                    }
                    for (int row = 0; row < n; ++row) {
                        const double ny = ((static_cast<double>(row) + 0.5)
                                              / static_cast<double>(n) - 0.5) * 2.0;
                        for (int col = 0; col < n; ++col) {
                            const auto& z = f.zones[
                                static_cast<std::size_t>(row * n + col)];
                            if (z.target_status == 255) {
                                const double nx = ((static_cast<double>(col) + 0.5)
                                                      / static_cast<double>(n) - 0.5) * 2.0;
                                const Eigen::Vector3d p_s(
                                    free_depth_m * nx * half_tan,
                                    free_depth_m * ny * half_tan,
                                    free_depth_m);
                                frees.push_back(T_odom_sensor * p_s);
                            }
                        }
                    }
                    return frees;
                };

                if (tof_frame && tof_stamp_s > last_occ_down_stamp_s + 1e-4
                    && std::abs(frame->stamp_s - tof_stamp_s) <= 0.2) {
                    const Eigen::Isometry3d T_odom_tof = T_odom_body * T_body_tof;
                    const auto pts_s = flyrat::hardware::project_tof_points(
                        *tof_frame, tof_fov_deg, tof_min_range_m);
                    std::vector<Eigen::Vector3d> hits;
                    hits.reserve(pts_s.size());
                    for (const auto& pt : pts_s) {
                        hits.push_back(T_odom_tof * Eigen::Vector3d(pt.x, pt.y, pt.z));
                    }
                    const auto frees = collectFreeRays(*tof_frame, T_odom_tof, 2.5);
                    if (!hits.empty() || !frees.empty()) {
                        if (occ_mutex) {
                            std::lock_guard<std::mutex> lock(*occ_mutex);
                            occupancy_grid.integrateScan(
                                T_odom_tof.translation(), hits, frees);
                        } else {
                            occupancy_grid.integrateScan(
                                T_odom_tof.translation(), hits, frees);
                        }
                    }
                    last_occ_down_stamp_s = tof_stamp_s;
                }

                if (has_tof_front && front_tof_frame
                    && front_tof_stamp_s > last_occ_front_stamp_s + 1e-4
                    && std::abs(frame->stamp_s - front_tof_stamp_s) <= 0.2) {
                    const Eigen::Isometry3d T_odom_front = T_odom_body * T_body_tof_front;
                    const auto pts_s = flyrat::hardware::project_tof_points(
                        *front_tof_frame, tof_fov_deg, tof_min_range_m);
                    std::vector<Eigen::Vector3d> hits;
                    hits.reserve(pts_s.size());
                    double min_front_m = -1.0;
                    for (const auto& pt : pts_s) {
                        if (min_front_m < 0.0 || pt.z < min_front_m) {
                            min_front_m = pt.z;
                        }
                        hits.push_back(T_odom_front * Eigen::Vector3d(pt.x, pt.y, pt.z));
                    }
                    {
                        std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                        control_snapshot.state.front_tof_min_m = min_front_m;
                    }
                    const auto frees = collectFreeRays(*front_tof_frame, T_odom_front, 2.0);
                    if (!hits.empty() || !frees.empty()) {
                        if (occ_mutex) {
                            std::lock_guard<std::mutex> lock(*occ_mutex);
                            occupancy_grid.integrateScan(
                                T_odom_front.translation(), hits, frees);
                        } else {
                            occupancy_grid.integrateScan(
                                T_odom_front.translation(), hits, frees);
                        }
                    }
                    last_occ_front_stamp_s = front_tof_stamp_s;
                }
            }

            if (bag) {
                const auto bag_start = Clock::now();
                bag->writePose(result.timestamp, p_odom_body,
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
        pose_stream.publish(payload, publish_ns);

        // Broadcast map transform, loop graph, 2.5D elevation grid, and point
        // cloud at map_publish_hz (or immediately when a new loop closes).
        if (mapper) {
            const auto now_pub = Clock::now();
            const auto mst = mapper->stats();
            const bool new_loop = (mst.loop_closures > last_published_loops);
            if (new_loop || (now_pub - last_map_publish >= map_publish_period)) {
                const auto snap = mapper->snapshot();
                pose_stream.publishMapTransform(snap.map_transform, publish_ns);
                if (!snap.loop_graph.keyframes.empty()) {
                    pose_stream.publishLoopGraph(snap.loop_graph, publish_ns);
                }
                if (!snap.elevation_grid.cells.empty()) {
                    pose_stream.publishElevationGrid(snap.elevation_grid, publish_ns);
                }
                if (!snap.map_points.empty()) {
                    pose_stream.publishMapPoints(snap.map_points, publish_ns);
                }
                last_published_loops = mst.loop_closures;
                last_map_publish = now_pub;
            }
        }

        // Broadcast 3D rolling occupancy grid at ~2 Hz (always publish, even
        // when empty, so Foxglove clears stale cubes after decay/reset).
        {
            const auto now_occ = Clock::now();
            if (now_occ - last_occ_publish >= kOccPublishPeriod) {
                ++occ_publish_ticks;
                std::vector<Eigen::Vector3i> coords;
                float res_m = 0.10f;
                if (occ_mutex) {
                    std::lock_guard<std::mutex> lock(*occ_mutex);
                    if ((occ_publish_ticks % 4U) == 0U) {
                        occupancy_grid.decay(1);
                    }
                    occupancy_grid.updateEsdf();
                    coords = occupancy_grid.occupiedGridCoords(3500);
                    res_m = static_cast<float>(occupancy_grid.resolution());
                } else {
                    if ((occ_publish_ticks % 4U) == 0U) {
                        occupancy_grid.decay(1);
                    }
                    occupancy_grid.updateEsdf();
                    coords = occupancy_grid.occupiedGridCoords(3500);
                    res_m = static_cast<float>(occupancy_grid.resolution());
                }
                sensors::OccupancyGridPayload occ_payload;
                occ_payload.resolution_m = res_m;
                occ_payload.voxels.reserve(coords.size());
                for (const auto& c : coords) {
                    if (c.x() >= -32768 && c.x() <= 32767
                        && c.y() >= -32768 && c.y() <= 32767
                        && c.z() >= -32768 && c.z() <= 32767) {
                        occ_payload.voxels.push_back({
                            static_cast<std::int16_t>(c.x()),
                            static_cast<std::int16_t>(c.y()),
                            static_cast<std::int16_t>(c.z()) });
                    }
                }
                pose_stream.publishOccupancyGrid(occ_payload, publish_ns);
                last_occ_publish = now_occ;
            }
        }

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
            struct rusage usage {};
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
                      << " tof_ekf=" << tof_ekf_updates
                      << " vz=" << report_vz
                      << " tof_h=" << report_tof_h
                      << " tof_age=" << report_tof_age
                      << " vflag=" << (report_vertical_valid ? 1 : 0);
            if (mapper) {
                const auto mst = mapper->stats();
                std::cerr << " kfs=" << mst.keyframes
                          << " loops=" << mst.loop_closures
                          << " cells=" << mst.elevation_cells
                          << " bow=" << (mst.using_bow ? 1 : 0);
            }
            std::cerr << " camera_drops=" << decoder.errors()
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
