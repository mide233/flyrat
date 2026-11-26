// SPDX-License-Identifier: MIT
//
// On-vehicle SLAM runtime.
//
// The pilot decodes the side-by-side MJPEG stream locally, converts the MSP IMU
// stream with the same calibration as the host sensor receiver, runs SchurVINS
// and streams body poses over TCP. The host bridge publishes them as ROS 2
// odometry, path and TF so Foxglove can display the vehicle pose.
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "app_options.hpp"
#include "capture/camera_source.hpp"
#include "control/control_thread.hpp"
#include "capture/frame_decoder.hpp"
#include "capture/replay_source.hpp"
#include "core/clock_mapper.hpp"
#include "core/body_camera.hpp"
#include "core/odometry_state.hpp"
#include "core/frame_buffer.hpp"
#include "core/imu_buffer.hpp"
#include "control/velocity_controller.hpp"
#include "diagnostics/trace_writer.hpp"
#include "flyrat/hardware/mpp_jpeg_decoder.hpp"
#include "flyrat/hardware/serial_transport.hpp"
#include "flyrat/hardware/stereo_jpeg_source.hpp"
#include "flyrat/hardware/tof.hpp"
#include "flyrat/msp_interact.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "flyrat/thread_name.hpp"
#include "pipeline/pipeline_loop.hpp"
#include "pipeline/vertical_pipeline.hpp"

#include "slam/imu_converter.hpp"
#include "slam/msp_link.hpp"
#include "slam/pose_stream.hpp"
#include "sensor_bag.hpp"

namespace {

using Clock = std::chrono::steady_clock;
using flyrat::pilot::BagReader;
using flyrat::pilot::BagRecord;
using flyrat::pilot::CameraLoopContext;
using flyrat::pilot::ControlSnapshot;
using flyrat::pilot::ControlState;
using flyrat::pilot::ControlThreadContext;
using flyrat::pilot::run_control_thread;
using flyrat::pilot::FrameDecoder;
using flyrat::pilot::ReplayLoopContext;
using flyrat::pilot::run_camera_loop;
using flyrat::pilot::run_replay_loop;
using flyrat::pilot::ClockMapper;
using flyrat::pilot::FrameBuffer;
using flyrat::pilot::FramePacket;
using flyrat::pilot::ImuBuffer;
using flyrat::pilot::make_msp_link;
using flyrat::pilot::MspLinkContext;
using flyrat::pilot::Options;
using flyrat::pilot::BagWriter;
using flyrat::pilot::loadBodyCamera;
using flyrat::pilot::stateCode;
using flyrat::pilot::stateName;
using flyrat::pilot::toEigen;
using flyrat::pilot::encodeTofPayload;
using flyrat::pilot::parseOptions;
using flyrat::pilot::VerticalPipeline;
using flyrat::pilot::writeVerticalCsvHeader;
using flyrat::pilot::PipelineContext;
using flyrat::pilot::PipelineResult;
using flyrat::pilot::run_pipeline;
using flyrat::pilot::printUsage;
using flyrat::pilot::TraceRow;
using flyrat::pilot::TraceWriter;

std::atomic<bool> g_stop { false };
std::atomic<bool> g_reset { false };

void handleSignal(int signal)
{
    if (signal == SIGINT || signal == SIGTERM) {
        g_stop = true;
    } else if (signal == SIGUSR1) {
        g_reset = true;
    }
}

} // namespace

int main(int argc, char** argv)
{
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
    std::signal(SIGUSR1, handleSignal);
    flyrat::setThreadName("pilot-main");

    Options options;
    try {
        options = parseOptions(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "flyrat_pilot: " << error.what() << "\n";
        printUsage(argv[0]);
        return 2;
    }

    try {
        const ClockMapper clock;
        const auto intrinsics = flyrat::pilot::loadImuIntrinsics(options.imu_config);
        const Eigen::Matrix4d T_body_camera = toEigen(loadBodyCamera(options.camera_config));

        cv::setNumThreads(options.opencv_threads);

        TraceWriter trace;
        const bool trace_enabled = trace.open(options.trace_dir);

        flyrat::odometry::Options odometry_options;
        odometry_options.mode = flyrat::odometry::Mode::kImuStereo;
        odometry_options.camera_config_path = options.camera_config;
        odometry_options.tuning.acc_scale = options.odometry_acc_scale;
        odometry_options.tuning.acc_bias = Eigen::Vector3d(options.odometry_acc_bias_x,
            options.odometry_acc_bias_y, options.odometry_acc_bias_z);
        odometry_options.tuning.gyro_scale = options.odometry_gyro_scale;
        odometry_options.tuning.imu_delay_s = options.odometry_imu_delay_s;
        odometry_options.tuning.obs_stddev = options.odometry_obs_stddev;
        odometry_options.tuning.quality_max_fts_drop = options.odometry_max_fts_drop;
        odometry_options.tuning.acc_noise_scale = options.odometry_acc_noise_scale;
        odometry_options.tuning.gyro_noise_scale = options.odometry_gyro_noise_scale;
        odometry_options.tuning.acc_walk_scale = options.odometry_acc_walk_scale;
        odometry_options.tuning.gyro_walk_scale = options.odometry_gyro_walk_scale;
        odometry_options.tuning.zupt_sigma = options.odometry_zupt_sigma;
        odometry_options.tuning.zupt_accel_std = options.odometry_zupt_accel_std;
        odometry_options.tuning.zupt_gyro_max_dps = options.odometry_zupt_gyro_max_dps;
        if (trace_enabled) {
            odometry_options.trace_dir = options.trace_dir;
        }
        flyrat::odometry::Odometry odometry(odometry_options);

        if (options.check_config) {
            std::cout << "camera_config=" << options.camera_config << "\n"
                      << "imu_config=" << options.imu_config << "\n"
                      << "imu_intrinsics_enable=" << intrinsics.enable << "\n"
                      << "imu_time_offset=" << intrinsics.time_offset_s << "\n"
                      << "T_body_camera=\n"
                      << T_body_camera << "\n";
            return 0;
        }

        flyrat::pilot::PoseStreamConfig stream_config;
        stream_config.listen_address = options.pose_address;
        stream_config.listen_port = options.pose_port;
        flyrat::pilot::PoseStream pose_stream(stream_config);

        ImuBuffer imu_buffer;
        std::unique_ptr<BagWriter> bag;
        if (!options.record_dir.empty()) {
            bag = std::make_unique<BagWriter>();
            if (!bag->open(options.record_dir, options.width, options.height,
                    options.fps)) {
                throw std::runtime_error(
                    "cannot create sensor bag in " + options.record_dir);
            }
            std::cerr << "flyrat_pilot: recording to " << bag->path() << "\n";
        }
        const bool replaying = !options.replay_dir.empty();

        std::atomic<std::uint64_t> tof_frames { 0 };
        std::mutex tof_state_mutex;
        std::optional<flyrat::hardware::TofFrame> latest_down_tof;
        double latest_down_tof_stamp_s = 0.0;

        flyrat::estimation::VerticalKalmanConfig vertical_filter_config;
        vertical_filter_config.accel_noise = options.vertical_accel_noise;
        vertical_filter_config.measurement_sigma_m = options.vertical_tof_sigma;
        VerticalPipeline vertical_pipeline(
            options.tof_lever_z, vertical_filter_config);
        ControlSnapshot control_snapshot;
        control_snapshot.state.raw_rc.fill(1500);
        std::ofstream velocity_log;
        if (!options.velocity_log.empty()) {
            velocity_log.open(options.velocity_log, std::ios::trunc);
            if (!velocity_log) {
                throw std::runtime_error(
                    "cannot open velocity log " + options.velocity_log);
            }
            velocity_log << std::setprecision(17);
            writeVerticalCsvHeader(velocity_log);
        }

        std::unique_ptr<flyrat::hardware::TofArray> tof;
        if (!replaying && options.tof) {
            flyrat::hardware::TofConfig tof_config;
            tof_config.i2c_device = options.tof_i2c;
            tof_config.ranging_hz = options.tof_hz;
            tof = std::make_unique<flyrat::hardware::TofArray>(tof_config);
            tof->set_callback([&](const flyrat::hardware::TofFrame& frame) {
                ++tof_frames;
                const double stamp_s = clock.toEpoch(frame.stamp);
                if (bag) {
                    bag->writeTof(stamp_s, frame);
                }
                pose_stream.publishTof(
                    encodeTofPayload(frame), std::llround(stamp_s * 1e9));
                if (frame.sensor == 0) {
                    std::lock_guard<std::mutex> lock(tof_state_mutex);
                    latest_down_tof = frame;
                    latest_down_tof_stamp_s = stamp_s;
                }
            });
            const auto tof_start = Clock::now();
            std::cerr << "flyrat_pilot: initialising four ToF sensors on "
                      << options.tof_i2c << " (up to ~10 s)\n";
            tof->start();
            const double tof_init_s = std::chrono::duration<double>(
                Clock::now() - tof_start)
                                          .count();
            std::cerr << "flyrat_pilot: ToF ready in " << tof_init_s << " s\n";
        }

        std::unique_ptr<flyrat::MspInteract> msp;
        if (!replaying) {
            MspLinkContext msp_context;
            msp_context.options = &options;
            msp_context.clock = &clock;
            msp_context.intrinsics = &intrinsics;
            msp_context.imu_buffer = &imu_buffer;
            msp_context.bag = bag.get();
            msp_context.control = &control_snapshot;
            msp_context.telemetry = &pose_stream;
            msp = make_msp_link(msp_context);
        }

        FrameBuffer frame_buffer;
        FrameDecoder decoder(options.width, options.height, options.decode);
        flyrat::hardware::StereoJpegConfig camera_config;
        camera_config.device = options.camera_device;
        camera_config.width = options.width;
        camera_config.height = options.height;
        camera_config.fps = options.fps;
        flyrat::hardware::StereoJpegSource camera(camera_config);

        std::thread camera_thread;
        std::thread replay_thread;
        std::atomic<std::uint64_t> replay_frames { 0 };
        std::atomic<bool> replay_finished { false };

        if (!replaying) {
            msp->start();
            camera.start();
        }
        pose_stream.start();
        std::atomic<bool> control_stop { false };
        std::thread control_thread;
        // Ensure an exception anywhere below cannot unwind while the camera,
        // replay or control threads are still joinable. std::thread's
        // destructor calls std::terminate in that case and hides the original
        // error. The normal exit path calls std::_Exit(0) before this runs.
        struct ThreadGuard {
            std::atomic<bool>& control_stop;
            flyrat::hardware::StereoJpegSource& camera;
            std::thread& camera_thread;
            std::thread& replay_thread;
            std::thread& control_thread;
            ~ThreadGuard()
            {
                g_stop = true;
                control_stop = true;
                camera.stop();
                if (camera_thread.joinable()) {
                    camera_thread.join();
                }
                if (replay_thread.joinable()) {
                    replay_thread.join();
                }
                if (control_thread.joinable()) {
                    control_thread.join();
                }
            }
        } thread_guard {
            control_stop, camera, camera_thread, replay_thread, control_thread
        };
        std::ofstream control_log;
        std::unique_ptr<flyrat::pilot::VelocityController> controller;
        if (options.control) {
            flyrat::pilot::VelocityControllerConfig control_config;
            if (options.control_stage == "forward") {
                control_config.stage = flyrat::pilot::ControlStage::kForward;
            } else if (options.control_stage == "full") {
                control_config.stage = flyrat::pilot::ControlStage::kFull;
            } else {
                control_config.stage = flyrat::pilot::ControlStage::kAlt;
            }
            control_config.max_speed_mps = options.control_max_speed;
            control_config.max_climb_mps = options.control_max_climb;
            control_config.max_tilt_deg = options.control_max_tilt;
            control_config.max_accel_mps2 = options.control_max_accel;
            control_config.pulse_tilt_deg = options.control_pulse_tilt;
            control_config.min_height_m = options.control_min_height;
            control_config.hover_throttle = options.hover_throttle;
            control_config.ki_horizontal = options.control_ki_horizontal;
            control_config.horizontal_incremental =
                options.control_incremental_pid;
            control_config.kp_vertical = options.control_kp_vertical;
            control_config.ki_vertical = options.control_ki_vertical;
            control_config.vertical_incremental =
                options.control_vertical_incremental;
            control_config.invert_pitch = options.control_pitch_sign < 0.0;
            control_config.invert_roll = options.control_roll_sign < 0.0;
            control_config.ignore_armed = options.control_ignore_armed;
            controller
                = std::make_unique<flyrat::pilot::VelocityController>(control_config);

            if (!options.control_log.empty()) {
                control_log.open(options.control_log, std::ios::trunc);
                if (!control_log) {
                    throw std::runtime_error(
                        "cannot open control log " + options.control_log);
                }
                control_log << std::setprecision(17)
                            << "time,mode,latched,msp_active,msp_valid,armed,"
                               "vio_valid,yaw,vx_world,vy_world,vx_heading,"
                               "vy_heading,vx_desired,vy_desired,vz_desired,"
                               "vz_measured,ax,ay,pitch_deg,roll_deg,throttle,"
                               "yaw_pulse,tof_valid,tof_height,hold_height,"
                               "roll_pulse,pitch_pulse\n"
                            << std::flush;
            }

            ControlThreadContext control_ctx;
            control_ctx.options = &options;
            control_ctx.snapshot = &control_snapshot;
            control_ctx.tof_mutex = &tof_state_mutex;
            control_ctx.latest_down_tof = &latest_down_tof;
            control_ctx.latest_down_tof_stamp_s = &latest_down_tof_stamp_s;
            control_ctx.tof_height_config = &vertical_pipeline.tof_config();
            control_ctx.msp = msp.get();
            control_ctx.controller = controller.get();
            control_ctx.control_log = &control_log;
            control_ctx.stop = &g_stop;
            control_ctx.control_stop = &control_stop;
            control_thread = std::thread([&, control_ctx]() {
                run_control_thread(control_ctx);
            });
        }
        if (replaying) {
            ReplayLoopContext replay_ctx;
            replay_ctx.directory = options.replay_dir;
            replay_ctx.width = options.width;
            replay_ctx.height = options.height;
            replay_ctx.decoder = &decoder;
            replay_ctx.frame_buffer = &frame_buffer;
            replay_ctx.imu_buffer = &imu_buffer;
            replay_ctx.replay_frames = &replay_frames;
            replay_ctx.replay_finished = &replay_finished;
            replay_ctx.tof_frames = &tof_frames;
            replay_ctx.tof_mutex = &tof_state_mutex;
            replay_ctx.latest_down_tof = &latest_down_tof;
            replay_ctx.latest_down_tof_stamp_s = &latest_down_tof_stamp_s;
            replay_ctx.stop = &g_stop;
            replay_thread = std::thread([&, replay_ctx]() {
                try {
                    run_replay_loop(replay_ctx);
                } catch (const std::exception& error) {
                    std::cerr << "flyrat_pilot: replay thread failed: "
                              << error.what() << "\n";
                } catch (...) {
                    std::cerr << "flyrat_pilot: replay thread failed: "
                                 "unknown exception\n";
                }
                g_stop = true;
            });
        } else {
            CameraLoopContext camera_ctx;
            camera_ctx.camera = &camera;
            camera_ctx.clock = &clock;
            camera_ctx.decoder = &decoder;
            camera_ctx.frame_buffer = &frame_buffer;
            camera_ctx.bag = bag.get();
            camera_ctx.warmup_s = options.warmup_s;
            camera_ctx.stop = &g_stop;
            camera_thread = std::thread([&, camera_ctx]() {
                try {
                    run_camera_loop(camera_ctx);
                } catch (const std::exception& error) {
                    std::cerr << "flyrat_pilot: camera thread failed: "
                              << error.what() << "\n";
                } catch (...) {
                    std::cerr << "flyrat_pilot: camera thread failed: "
                                 "unknown exception\n";
                }
                g_stop = true;
            });
        }

        std::cerr << "flyrat_pilot: SLAM started; pose stream on "
                  << options.pose_address << ":" << options.pose_port
                  << ", " << (replaying ? "replay " + options.replay_dir
                                        : "camera " + options.camera_device)
                  << " " << options.width << "x" << options.height
                  << "@" << options.fps << " fps";
        if (!replaying) {
            std::cerr << " (capture " << camera.stats().capture_fps << " fps)";
        }
        std::cerr << ", decode " << (decoder.hardware_enabled() ? "mpp" : "cpu")
                  << (bag ? ", record " + bag->path() : "")
                  << (trace.enabled() ? ", trace " + options.trace_dir : "")
                  << "\n";

        PipelineContext pipeline_context;
        pipeline_context.options = &options;
        pipeline_context.odometry = &odometry;
        pipeline_context.vertical = &vertical_pipeline;
        pipeline_context.frame_buffer = &frame_buffer;
        pipeline_context.imu_buffer = &imu_buffer;
        pipeline_context.decoder = &decoder;
        pipeline_context.camera = &camera;
        pipeline_context.pose_stream = &pose_stream;
        pipeline_context.trace = &trace;
        pipeline_context.bag = bag.get();
        pipeline_context.velocity_log = velocity_log ? &velocity_log : nullptr;
        pipeline_context.control = &control_snapshot;
        pipeline_context.tof_mutex = &tof_state_mutex;
        pipeline_context.latest_down_tof = &latest_down_tof;
        pipeline_context.latest_down_tof_stamp_s = &latest_down_tof_stamp_s;
        pipeline_context.tof_frames = &tof_frames;
        pipeline_context.replay_frames = &replay_frames;
        pipeline_context.replay_finished = &replay_finished;
        pipeline_context.stop = &g_stop;
        pipeline_context.reset = &g_reset;
        pipeline_context.T_body_camera = T_body_camera;
        pipeline_context.replaying = replaying;

        const PipelineResult pipeline_result = run_pipeline(pipeline_context);

        // The main loop can end on --max-frames or an internal error, not only
        // on SIGINT. Tell the camera thread to leave before joining it.
        g_stop = true;

        const double run_duration_s = pipeline_result.duration_s;
        std::cerr << "flyrat_pilot: duration=" << run_duration_s
                  << "s frames=" << pipeline_result.processed << " fps="
                  << (run_duration_s > 0.0
                         ? static_cast<double>(pipeline_result.processed)
                               / run_duration_s
                         : 0.0)
                  << "\n";

        // Stop recording before the camera/MPP teardown: the IMU callback keeps
        // running until MSP stops, and a slow teardown would otherwise append
        // tens of seconds of IMU-only data to a bag that already covered the
        // final image frame.
        if (tof) {
            tof->stop();
        }
        if (bag) {
            const auto stats = bag->close();
            std::cerr << "flyrat_pilot: bag " << bag->path()
                      << " frames=" << stats.frames
                      << " imu=" << stats.imu_samples
                      << " tof=" << stats.tof_frames
                      << " poses=" << stats.poses
                      << " dropped=" << stats.dropped
                      << " bytes=" << stats.bytes << "\n";
        }
        camera.stop();
        if (camera_thread.joinable()) {
            camera_thread.join();
        }
        if (replay_thread.joinable()) {
            replay_thread.join();
        }
        decoder.stop();
        control_stop = true;
        if (control_thread.joinable()) {
            control_thread.join();
        }
        if (control_log) {
            control_log.close();
        }
        if (msp) {
            msp->stop();
        }
        pose_stream.stop();
        if (!options.trajectory.empty()) {
            odometry.saveTrajectory(options.trajectory);
            std::cerr << "flyrat_pilot: saved trajectory to " << options.trajectory
                      << "\n";
        }
        std::cerr << "flyrat_pilot: stopped after "
                  << pipeline_result.processed << " frames\n";
        trace.summary();
        trace.close();
        // The vendored SVO and the Rockchip MPP decoder both own worker threads
        // whose teardown can block on this kernel. All application state has
        // been saved above, so leave without running those global destructors.
        std::_Exit(0);
    } catch (const std::exception& error) {
        std::cerr << "flyrat_pilot: " << error.what() << "\n";
        return 1;
    }
}
