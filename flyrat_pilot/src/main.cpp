// SPDX-License-Identifier: MIT
//
// On-vehicle SLAM + mapping runtime for the BETAFPV CUBE G4 + downward OV9281
// + downward VL53L5CX + RK3566 hardware platform.
//
// The pilot decodes the downward monocular MJPEG stream locally (Rockchip MPP
// hardware decode or CPU fallback), converts the 200 Hz MSP IMU stream, fuses
// downward ToF into OpenVINS (MSCKF + SLAM features + tightly-coupled ToF height
// EKF update), runs asynchronous DBoW2 BRIEF loop closure + 4-DoF Ceres PGO +
// 2.5D elevation mapping, and streams telemetry over TCP to the host ROS 2
// bridge for Foxglove visualization.
#include <opencv2/core.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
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

#include <Eigen/Geometry>

#include "app_options.hpp"
#include "capture/camera_source.hpp"
#include "capture/frame_decoder.hpp"
#include "capture/replay_source.hpp"
#include "control/acro_controller.hpp"
#include "control/control_thread.hpp"
#include "control/velocity_controller.hpp"
#include "flyrat/mapping/local_occupancy_grid.hpp"
#include "core/body_camera.hpp"
#include "core/clock_mapper.hpp"
#include "core/frame_buffer.hpp"
#include "core/imu_buffer.hpp"
#include "core/odometry_state.hpp"
#include "diagnostics/trace_writer.hpp"
#include "flyrat/hardware/mono_jpeg_source.hpp"
#include "flyrat/hardware/mpp_jpeg_decoder.hpp"
#include "flyrat/hardware/serial_transport.hpp"
#include "flyrat/hardware/tof.hpp"
#include "flyrat/mapping/loop_mapper.hpp"
#include "flyrat/msp_interact.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "flyrat/thread_name.hpp"
#include "pipeline/pipeline_loop.hpp"
#include "pipeline/vertical_pipeline.hpp"
#include "sensor_bag.hpp"
#include "slam/imu_converter.hpp"
#include "slam/msp_link.hpp"
#include "slam/pose_stream.hpp"

namespace {

using Clock = std::chrono::steady_clock;
using flyrat::pilot::BagWriter;
using flyrat::pilot::CameraLoopContext;
using flyrat::pilot::ClockMapper;
using flyrat::pilot::ControlSnapshot;
using flyrat::pilot::ControlThreadContext;
using flyrat::pilot::encodeTofPayload;
using flyrat::pilot::FrameBuffer;
using flyrat::pilot::FrameDecoder;
using flyrat::pilot::ImuBuffer;
using flyrat::pilot::loadSensorRigCalibration;
using flyrat::pilot::make_msp_link;
using flyrat::pilot::MspLinkContext;
using flyrat::pilot::Options;
using flyrat::pilot::parseOptions;
using flyrat::pilot::PipelineContext;
using flyrat::pilot::PipelineResult;
using flyrat::pilot::printUsage;
using flyrat::pilot::ReplayLoopContext;
using flyrat::pilot::run_camera_loop;
using flyrat::pilot::run_control_thread;
using flyrat::pilot::run_pipeline;
using flyrat::pilot::run_replay_loop;
using flyrat::pilot::TraceWriter;
using flyrat::pilot::VerticalPipeline;
using flyrat::pilot::writeVerticalCsvHeader;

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

std::string firstExistingFile(const std::initializer_list<std::string>& candidates)
{
    for (const auto& path : candidates) {
        if (!path.empty() && std::filesystem::is_regular_file(path)) {
            return path;
        }
    }
    return {};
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
        const auto rig_cal = loadSensorRigCalibration(options.camera_config);

        if (!rig_cal.calibrated) {
            std::cerr << "flyrat_pilot: WARNING: " << options.camera_config
                      << " is marked calibrated=false (nominal geometry); "
                         "run Kalibr before precision flights\n";
        }

        cv::setNumThreads(options.opencv_threads);

        TraceWriter trace;
        const bool trace_enabled = trace.open(options.trace_dir);

        flyrat::odometry::Options odometry_options;
        odometry_options.mode = flyrat::odometry::Mode::kImuMono;
        odometry_options.camera_config_path = options.camera_config;
        odometry_options.tuning.acc_scale = options.odometry_acc_scale;
        odometry_options.tuning.acc_bias = Eigen::Vector3d(options.odometry_acc_bias_x,
            options.odometry_acc_bias_y, options.odometry_acc_bias_z);
        odometry_options.tuning.gyro_scale = options.odometry_gyro_scale;
        odometry_options.tuning.imu_delay_s = options.odometry_imu_delay_s;
        odometry_options.tuning.acc_noise_scale = options.odometry_acc_noise_scale;
        odometry_options.tuning.gyro_noise_scale = options.odometry_gyro_noise_scale;
        odometry_options.tuning.acc_walk_scale = options.odometry_acc_walk_scale;
        odometry_options.tuning.gyro_walk_scale = options.odometry_gyro_walk_scale;
        odometry_options.tuning.num_pts = options.odometry_num_pts;
        odometry_options.tuning.max_clones = options.odometry_max_clones;
        odometry_options.tuning.max_slam_features = options.odometry_max_slam;
        odometry_options.tuning.num_opencv_threads = options.opencv_threads;
        odometry_options.tuning.use_zupt = options.odometry_use_zupt;
        odometry_options.tuning.enable_tof_fusion = options.odometry_tof_ekf;
        odometry_options.tuning.tof_sigma_m = options.odometry_tof_sigma;
        if (trace_enabled) {
            odometry_options.trace_dir = options.trace_dir;
        }
        flyrat::odometry::Odometry odometry(odometry_options);

        // Resolve optional DBoW2 vocabulary & BRIEF pattern paths.
        const std::string vocab_path = options.vocab_path.empty()
            ? firstExistingFile({
                  "/home/radxa/flyrat/vocab/brief_k10L6.bin",
                  "/opt/flyrat/vocab/brief_k10L6.bin",
                  "/userdata/flyrat/vocab/brief_k10L6.bin",
                  "/workspaces/flyrat/build/vocab/brief_k10L6.bin",
              })
            : options.vocab_path;
        const std::string brief_pattern_path = options.brief_pattern_path.empty()
            ? firstExistingFile({
                  "/home/radxa/flyrat/vocab/brief_pattern.yml",
                  "/opt/flyrat/vocab/brief_pattern.yml",
                  "/userdata/flyrat/vocab/brief_pattern.yml",
                  "/workspaces/flyrat/libflyrat/configs/vocab/brief_pattern.yml",
              })
            : options.brief_pattern_path;

        if (options.check_config) {
            std::cout << "camera_config=" << options.camera_config << "\n"
                      << "calibrated=" << (rig_cal.calibrated ? 1 : 0) << "\n"
                      << "image=" << rig_cal.width << "x" << rig_cal.height << "\n"
                      << "imu_config=" << options.imu_config << "\n"
                      << "imu_intrinsics_enable=" << intrinsics.enable << "\n"
                      << "imu_time_offset=" << intrinsics.time_offset_s << "\n"
                      << "vocab_path=" << (vocab_path.empty() ? "(ORB fallback)" : vocab_path) << "\n"
                      << "brief_pattern=" << (brief_pattern_path.empty() ? "(none)" : brief_pattern_path) << "\n"
                      << "T_body_camera=\n"
                      << rig_cal.T_body_camera.matrix() << "\n"
                      << "T_body_tof=\n"
                      << rig_cal.T_body_tof.matrix() << "\n";
            return 0;
        }

        std::unique_ptr<flyrat::mapping::LoopMapper> mapper;
        if (options.mapping) {
            flyrat::mapping::LoopMapperConfig map_cfg;
            map_cfg.vocab_path = vocab_path;
            map_cfg.brief_pattern_path = brief_pattern_path;
            map_cfg.image_width = rig_cal.width;
            map_cfg.image_height = rig_cal.height;
            map_cfg.fx = rig_cal.fx;
            map_cfg.fy = rig_cal.fy;
            map_cfg.cx = rig_cal.cx;
            map_cfg.cy = rig_cal.cy;
            map_cfg.T_body_camera = rig_cal.T_body_camera;
            map_cfg.grid_resolution_m = options.map_grid_resolution_m;
            map_cfg.async_worker = true;

            const auto map_init_start = Clock::now();
            mapper = std::make_unique<flyrat::mapping::LoopMapper>(map_cfg);
            const double map_init_ms = std::chrono::duration<double, std::milli>(
                Clock::now() - map_init_start)
                                           .count();
            const auto mst = mapper->stats();
            std::cerr << "flyrat_pilot: LoopMapper ready in " << map_init_ms
                      << " ms (place_rec="
                      << (mst.using_bow ? "DBoW2-BRIEF" : "ORB-fallback")
                      << ", grid=" << options.map_grid_resolution_m << " m)\n";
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
        std::optional<flyrat::hardware::TofFrame> latest_front_tof;
        double latest_front_tof_stamp_s = 0.0;
        std::mutex occ_mutex;
        flyrat::mapping::LocalOccupancyGrid occ_grid;

        flyrat::estimation::VerticalKalmanConfig vertical_filter_config;
        vertical_filter_config.accel_noise = options.vertical_accel_noise;
        vertical_filter_config.measurement_sigma_m = options.vertical_tof_sigma;
        const double lever_z = (options.tof_lever_z != 0.0)
            ? options.tof_lever_z
            : rig_cal.T_body_tof.translation().z();
        VerticalPipeline vertical_pipeline(lever_z, vertical_filter_config);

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
            tof_config.gpio_chip = options.tof_gpio_chip;
            tof_config.sensor_count = options.tof_count;
            tof_config.resolution = options.tof_resolution;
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
                } else if (frame.sensor == 1) {
                    std::lock_guard<std::mutex> lock(tof_state_mutex);
                    latest_front_tof = frame;
                    latest_front_tof_stamp_s = stamp_s;
                }
            });
            const auto tof_start = Clock::now();
            std::cerr << "flyrat_pilot: initialising " << options.tof_count
                      << " ToF sensor(s) on " << options.tof_i2c
                      << " (gpio=" << (options.tof_gpio_chip.empty() ? "sysfs" : options.tof_gpio_chip)
                      << ", " << options.tof_resolution
                      << "x" << options.tof_resolution << "@" << options.tof_hz
                      << " Hz)\n";
            tof->start();
            const double tof_init_s = std::chrono::duration<double>(
                Clock::now() - tof_start)
                                          .count();
            std::cerr << "flyrat_pilot: ToF array ready in " << tof_init_s
                      << " s\n";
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
        flyrat::hardware::MonoJpegConfig camera_config;
        camera_config.device = options.camera_device;
        camera_config.width = options.width;
        camera_config.height = options.height;
        camera_config.fps = options.fps;
        flyrat::hardware::MonoJpegSource camera(camera_config);

        std::thread camera_thread;
        std::thread replay_thread;
        std::atomic<std::uint64_t> replay_frames { 0 };
        std::atomic<std::uint64_t> consumed_frames { 0 };
        std::atomic<bool> replay_finished { false };

        if (!replaying) {
            msp->start();
            camera.start();
        }
        pose_stream.start();
        std::atomic<bool> control_stop { false };
        std::thread control_thread;

        struct ThreadGuard {
            std::atomic<bool>& control_stop;
            flyrat::hardware::MonoJpegSource& camera;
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
        std::unique_ptr<flyrat::pilot::AcroTrajectoryController> acro_controller;
        if (options.control) {
            if (options.control_mode == "acro") {
                auto acro_cfg = flyrat::pilot::AcroTrajectoryController::defaultIndoorConfig();
                acro_cfg.trajectory_mode = options.trajectory_mode;
                acro_cfg.trajectory_span_m = options.trajectory_span_m;
                acro_cfg.full_stick_rate_dps = options.acro_max_rate_dps;
                acro_cfg.shield.d_slow_m = options.esdf_d_slow_m;
                acro_cfg.shield.d_stop_m = options.esdf_d_stop_m;
                acro_cfg.enable_auto_takeoff = options.auto_takeoff;
                acro_cfg.takeoff_height_m = options.takeoff_height_m;
                acro_cfg.enable_auto_land = options.auto_land;
                acro_cfg.hover_throttle = options.hover_throttle;
                acro_cfg.vbat_ref_v = options.vbat_ref_v;
                acro_cfg.vbat_comp = options.vbat_ref_v > 0.0;
                acro_cfg.stick_deadband_us = options.control_stick_deadband_us;
                acro_cfg.stick_half_range_us = options.control_stick_half_range_us;
                acro_cfg.min_height_m = options.control_min_height;
                acro_cfg.invert_pitch = options.control_pitch_sign < 0.0;
                acro_cfg.invert_roll = options.control_roll_sign < 0.0;
                acro_cfg.ignore_armed = options.control_ignore_armed;
                acro_controller
                    = std::make_unique<flyrat::pilot::AcroTrajectoryController>(acro_cfg);
            } else {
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
                control_config.vbat_ref_v = options.vbat_ref_v;
                control_config.vbat_comp = options.vbat_ref_v > 0.0;
                control_config.kp_horizontal = options.control_kp_horizontal;
                control_config.ki_horizontal = options.control_ki_horizontal;
                control_config.kd_horizontal = options.control_kd_horizontal;
                control_config.kp_vertical = options.control_kp_vertical;
                control_config.ki_vertical = options.control_ki_vertical;
                control_config.kd_vertical = options.control_kd_vertical;
                control_config.stick_deadband_us = options.control_stick_deadband_us;
                control_config.stick_half_range_us = options.control_stick_half_range_us;
                control_config.full_auto_alt_hold = options.control_full_auto_alt_hold;
                control_config.invert_pitch = options.control_pitch_sign < 0.0;
                control_config.invert_roll = options.control_roll_sign < 0.0;
                control_config.ignore_armed = options.control_ignore_armed;
                controller
                    = std::make_unique<flyrat::pilot::VelocityController>(control_config);
            }

            if (!options.control_log.empty()) {
                control_log.open(options.control_log, std::ios::trunc);
                if (!control_log) {
                    throw std::runtime_error(
                        "cannot open control log " + options.control_log);
                }
                if (options.control_mode == "acro") {
                    control_log << std::setprecision(17)
                                << "time,mode,latched,msp_active,msp_valid,armed,"
                                   "vio_valid,yaw,vx_world,vy_world,vx_ref,vy_ref,"
                                   "x_ref,y_ref,z_ref,vz_world,wx_cmd,wy_cmd,wz_cmd,"
                                   "thrust_accel,throttle,yaw_pulse,tof_valid,"
                                   "tof_height,shield_braking,roll_pulse,pitch_pulse,"
                                   "throttle_pulse,z_odom,esdf_dist_m,solve_ms,"
                                   "vbat_v,vbat_scale,thrust_to_accel,rc_thr_pulse,thr_unlocked\n"
                                << std::flush;
                } else {
                    control_log << std::setprecision(17)
                                << "time,mode,latched,msp_active,msp_valid,armed,"
                                   "vio_valid,yaw,vx_world,vy_world,vx_heading,"
                                   "vy_heading,vx_desired,vy_desired,vz_desired,"
                                   "vz_measured,ax,ay,pitch_deg,roll_deg,throttle,"
                                   "yaw_pulse,tof_valid,tof_height,hold_height,"
                                   "roll_pulse,pitch_pulse,throttle_pulse,z_odom,"
                                   "hold_z,pred_horizon_ms,vbat_v,vbat_scale\n"
                                << std::flush;
                }
            }

            ControlThreadContext control_ctx;
            control_ctx.options = &options;
            control_ctx.clock = &clock;
            control_ctx.imu_buffer = &imu_buffer;
            control_ctx.snapshot = &control_snapshot;
            control_ctx.tof_mutex = &tof_state_mutex;
            control_ctx.latest_down_tof = &latest_down_tof;
            control_ctx.latest_down_tof_stamp_s = &latest_down_tof_stamp_s;
            control_ctx.tof_height_config = &vertical_pipeline.tof_config();
            control_ctx.msp = msp.get();
            control_ctx.controller = controller.get();
            control_ctx.acro_controller = acro_controller.get();
            control_ctx.occ_mutex = &occ_mutex;
            control_ctx.occ_grid = &occ_grid;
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
            replay_ctx.clock = &clock;
            replay_ctx.width = options.width;
            replay_ctx.height = options.height;
            replay_ctx.decoder = &decoder;
            replay_ctx.frame_buffer = &frame_buffer;
            replay_ctx.imu_buffer = &imu_buffer;
            replay_ctx.replay_frames = &replay_frames;
            replay_ctx.consumed_frames = &consumed_frames;
            replay_ctx.replay_finished = &replay_finished;
            replay_ctx.tof_frames = &tof_frames;
            replay_ctx.tof_mutex = &tof_state_mutex;
            replay_ctx.latest_down_tof = &latest_down_tof;
            replay_ctx.latest_down_tof_stamp_s = &latest_down_tof_stamp_s;
            replay_ctx.latest_front_tof = &latest_front_tof;
            replay_ctx.latest_front_tof_stamp_s = &latest_front_tof_stamp_s;
            replay_ctx.stop = &g_stop;
            replay_ctx.fast = options.replay_fast;
            replay_ctx.imu_lookahead_s = options.imu_lookahead;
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

        std::cerr << "flyrat_pilot: OpenVINS+ToF SLAM started; stream on "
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
        pipeline_context.clock = &clock;
        pipeline_context.odometry = &odometry;
        pipeline_context.mapper = mapper.get();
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
        pipeline_context.latest_front_tof = &latest_front_tof;
        pipeline_context.latest_front_tof_stamp_s = &latest_front_tof_stamp_s;
        pipeline_context.occ_mutex = &occ_mutex;
        pipeline_context.occ_grid = &occ_grid;
        pipeline_context.tof_frames = &tof_frames;
        pipeline_context.replay_frames = &replay_frames;
        pipeline_context.consumed_frames = &consumed_frames;
        pipeline_context.replay_finished = &replay_finished;
        pipeline_context.stop = &g_stop;
        pipeline_context.reset = &g_reset;
        pipeline_context.T_body_tof = rig_cal.T_body_tof;
        pipeline_context.T_body_tof_front = rig_cal.T_body_tof_front;
        pipeline_context.has_tof_front = rig_cal.has_tof_front;
        pipeline_context.tof_fov_deg = rig_cal.tof_fov_deg;
        pipeline_context.tof_min_range_m = rig_cal.tof_min_range_m;
        pipeline_context.replaying = replaying;

        const PipelineResult pipeline_result = run_pipeline(pipeline_context);

        g_stop = true;

        const double run_duration_s = pipeline_result.duration_s;
        std::cerr << "flyrat_pilot: duration=" << run_duration_s
                  << "s frames=" << pipeline_result.processed << " fps="
                  << (run_duration_s > 0.0
                         ? static_cast<double>(pipeline_result.processed)
                               / run_duration_s
                         : 0.0)
                  << "\n";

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
        if (mapper) {
            if (!options.map_trajectory.empty()) {
                mapper->saveTrajectory(options.map_trajectory);
                std::cerr << "flyrat_pilot: saved loop-closed trajectory to "
                          << options.map_trajectory << "\n";
            }
            mapper->shutdown();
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
        std::_Exit(0);
    } catch (const std::exception& error) {
        std::cerr << "flyrat_pilot: " << error.what() << "\n";
        return 1;
    }
}
