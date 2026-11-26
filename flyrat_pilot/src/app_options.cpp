// SPDX-License-Identifier: MIT
//
// Command line parsing for flyrat_pilot. See app_options.hpp.
#include "app_options.hpp"

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace flyrat::pilot {

void printUsage(const char* program)
{
    std::cout
        << "Usage: " << program << " [options]\n"
        << "  --camera-config PATH   stereo calibration YAML\n"
        << "  --imu-config PATH      IMU scale/misalignment YAML\n"
        << "  --msp-device DEV       flight controller serial device\n"
        << "  --msp-baud BAUD        MSP baud rate (default 921600)\n"
        << "  --msp-raw-rc-hz HZ     pre-override RC poll rate (default 50, 0 off)\n"
        << "  --tof                  record the four VL53L5CX sensors (owns i2c-2;\n"
        << "                         stop flyrat_sensor_forwarder first)\n"
        << "  --tof-i2c DEV          ToF I2C device (default /dev/i2c-2)\n"
        << "  --tof-hz HZ            ToF ranging rate, 4x4 only (default 60)\n"
        << "  --tof-lever-z M        ToF sensor z in body frame, down negative\n"
        << "  --tof-delay-ms MS      ToF timestamp delay (default 0)\n"
        << "  --vertical-accel-noise Q  vertical Kalman acceleration noise (default 1.5)\n"
        << "  --vertical-tof-sigma M    ToF range noise, metres (default 0.02)\n"
        << "  --velocity-log PATH    write per-frame velocity CSV\n"
        << "  --control              enable VIO/ToF velocity hold (default off)\n"
        << "  --control-dry-run      compute control but do not send MSP RC\n"
        << "  --control-stage MODE   alt, forward, or full (default alt)\n"
        << "  --hover-throttle X     hover throttle 0..1 (default 0.5)\n"
        << "  --max-speed MPS        horizontal speed limit (default 1.0)\n"
        << "  --max-climb MPS        vertical speed limit (default 0.8)\n"
        << "  --max-tilt DEG         tilt limit (default 20)\n"
        << "  --max-accel MPS2       horizontal acceleration clamp (default 2.0)\n"
        << "  --pulse-tilt DEG       angle that maps to full stick (default 8)\n"
        << "  --ki-horizontal F      horizontal integral gain, 1/s (default 0.3)\n"
        << "  --horizontal-pid MODE  incremental or positional (default incremental)\n"
        << "  --kp-vertical F        vertical rate gain, throttle per m/s (default 0.15)\n"
        << "  --ki-vertical F        vertical integral gain, 1/s (default 0.12)\n"
        << "  --vertical-pid MODE    incremental or positional (default incremental)\n"
        << "  --min-height M         minimum ToF height (default 0.2)\n"
        << "  --pitch-sign S         pitch output sign, +1 or -1 (default +1)\n"
        << "  --roll-sign S          roll output sign, +1 or -1 (default +1)\n"
        << "  --control-log PATH     write control CSV to PATH\n"
        << "  --control-rate HZ      control loop rate (default 50)\n"
        << "  --control-ignore-armed bench only: ignore MSP armed flag\n"
        << "  --camera-device DEV    V4L2 MJPEG device (default /dev/video10)\n"
        << "  --width N              side-by-side width (default 1280)\n"
        << "  --height N             image height (default 480)\n"
        << "  --fps N                delivered camera frame rate (default 25);\n"
        << "                         capture always runs at the sensor maximum\n"
        << "  --decode MODE          MJPEG decoder: cpu (default) or mpp\n"
        << "  --pose-address ADDR    pose stream listen address\n"
        << "  --pose-port PORT       pose stream port (default 5001)\n"
        << "  --trajectory PATH      TUM output, empty disables\n"
        << "  --imu-lookahead SEC    IMU samples after each frame (default 0.010)\n"
        << "  --imu-history SEC      IMU history for the first frame (default 0.1)\n"
        << "  --acc-scale F          scale accelerometer input (default 1.0)\n"
        << "  --acc-bias X,Y,Z       accelerometer bias in m/s^2 (default 0,0,0)\n"
        << "  --gyro-scale F         scale gyroscope input (default 1.0)\n"
        << "  --imu-delay SEC        extra camera-IMU delay (default 0.0)\n"
        << "  --obs-stddev PX        visual observation sigma in pixels (default 2.0)\n"
        << "  --max-fts-drop N       feature drop before a frame is dropped as\n"
        << "                         lost (default 100)\n"
        << "  --acc-noise-scale F    IMU accel noise multiplier (default 10)\n"
        << "  --gyro-noise-scale F   IMU gyro noise multiplier (default 1.0)\n"
        << "  --acc-walk-scale F     accel bias random-walk multiplier (default 100)\n"
        << "  --gyro-walk-scale F    gyro bias random-walk multiplier (default 1.0)\n"
        << "  --zupt-sigma MPS       zero-velocity update sigma; 0 disables\n"
        << "  --zupt-accel-std MS2   max accel std for a zero-velocity update (default 0.3)\n"
        << "  --zupt-gyro-max DPS    max mean gyro rate for a zero-velocity update (default 5.0)\n"
        << "  --opencv-threads N     OpenCV worker threads (default 2)\n"
        << "  --warmup SEC           drop camera frames before SLAM starts (default 1.0)\n"
        << "  --max-frames N         stop after N processed frames (testing)\n"
        << "  --trace DIR            write per-frame timing CSVs to DIR\n"
        << "  --record DIR           record camera JPEG + IMU into DIR\n"
        << "  --replay DIR           replay a recorded DIR instead of camera/MSP\n"
        << "  --check-config         validate calibration files and exit\n";
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(std::string(name) + " requires a value");
            }
            return argv[++i];
        };
        if (arg == "--camera-config") {
            options.camera_config = value("--camera-config");
        } else if (arg == "--imu-config") {
            options.imu_config = value("--imu-config");
        } else if (arg == "--msp-device") {
            options.msp_device = value("--msp-device");
        } else if (arg == "--msp-baud") {
            options.msp_baud = std::stoi(value("--msp-baud"));
        } else if (arg == "--msp-raw-rc-hz") {
            options.msp_raw_rc_hz = std::stoi(value("--msp-raw-rc-hz"));
        } else if (arg == "--tof") {
            options.tof = true;
        } else if (arg == "--tof-i2c") {
            options.tof_i2c = value("--tof-i2c");
        } else if (arg == "--tof-hz") {
            options.tof_hz = std::stoi(value("--tof-hz"));
        } else if (arg == "--tof-lever-z") {
            options.tof_lever_z = std::stod(value("--tof-lever-z"));
        } else if (arg == "--tof-delay-ms") {
            options.tof_delay_ms = std::stod(value("--tof-delay-ms"));
        } else if (arg == "--vertical-accel-noise") {
            options.vertical_accel_noise = std::stod(value("--vertical-accel-noise"));
        } else if (arg == "--vertical-tof-sigma") {
            options.vertical_tof_sigma = std::stod(value("--vertical-tof-sigma"));
        } else if (arg == "--velocity-log") {
            options.velocity_log = value("--velocity-log");
        } else if (arg == "--control") {
            options.control = true;
        } else if (arg == "--control-dry-run") {
            options.control_dry_run = true;
        } else if (arg == "--control-stage") {
            options.control_stage = value("--control-stage");
        } else if (arg == "--hover-throttle") {
            options.hover_throttle = std::stod(value("--hover-throttle"));
        } else if (arg == "--max-speed") {
            options.control_max_speed = std::stod(value("--max-speed"));
        } else if (arg == "--max-climb") {
            options.control_max_climb = std::stod(value("--max-climb"));
        } else if (arg == "--max-tilt") {
            options.control_max_tilt = std::stod(value("--max-tilt"));
        } else if (arg == "--max-accel") {
            options.control_max_accel = std::stod(value("--max-accel"));
        } else if (arg == "--pulse-tilt") {
            options.control_pulse_tilt = std::stod(value("--pulse-tilt"));
        } else if (arg == "--ki-horizontal") {
            options.control_ki_horizontal = std::stod(value("--ki-horizontal"));
        } else if (arg == "--horizontal-pid") {
            const std::string mode = value("--horizontal-pid");
            if (mode == "incremental") {
                options.control_incremental_pid = true;
            } else if (mode == "positional") {
                options.control_incremental_pid = false;
            } else {
                throw std::runtime_error("--horizontal-pid must be incremental or positional");
            }
        } else if (arg == "--kp-vertical") {
            options.control_kp_vertical = std::stod(value("--kp-vertical"));
        } else if (arg == "--ki-vertical") {
            options.control_ki_vertical = std::stod(value("--ki-vertical"));
        } else if (arg == "--vertical-pid") {
            const std::string mode = value("--vertical-pid");
            if (mode == "incremental") {
                options.control_vertical_incremental = true;
            } else if (mode == "positional") {
                options.control_vertical_incremental = false;
            } else {
                throw std::runtime_error("--vertical-pid must be incremental or positional");
            }
        } else if (arg == "--min-height") {
            options.control_min_height = std::stod(value("--min-height"));
        } else if (arg == "--pitch-sign") {
            options.control_pitch_sign = std::stod(value("--pitch-sign"));
        } else if (arg == "--roll-sign") {
            options.control_roll_sign = std::stod(value("--roll-sign"));
        } else if (arg == "--control-log") {
            options.control_log = value("--control-log");
        } else if (arg == "--control-rate") {
            options.control_rate_hz = std::stoi(value("--control-rate"));
        } else if (arg == "--control-ignore-armed") {
            options.control_ignore_armed = true;
        } else if (arg == "--camera-device") {
            options.camera_device = value("--camera-device");
        } else if (arg == "--width") {
            options.width = std::stoi(value("--width"));
        } else if (arg == "--height") {
            options.height = std::stoi(value("--height"));
        } else if (arg == "--fps") {
            options.fps = std::stoi(value("--fps"));
        } else if (arg == "--decode") {
            options.decode = value("--decode");
        } else if (arg == "--pose-address") {
            options.pose_address = value("--pose-address");
        } else if (arg == "--pose-port") {
            options.pose_port = std::stoi(value("--pose-port"));
        } else if (arg == "--trajectory") {
            options.trajectory = value("--trajectory");
        } else if (arg == "--imu-lookahead") {
            options.imu_lookahead = std::stod(value("--imu-lookahead"));
        } else if (arg == "--imu-history") {
            options.imu_history = std::stod(value("--imu-history"));
        } else if (arg == "--acc-scale") {
            options.odometry_acc_scale = std::stod(value("--acc-scale"));
        } else if (arg == "--acc-bias") {
            const std::string text = value("--acc-bias");
            if (std::sscanf(text.c_str(), "%lf,%lf,%lf",
                    &options.odometry_acc_bias_x, &options.odometry_acc_bias_y,
                    &options.odometry_acc_bias_z) != 3) {
                throw std::runtime_error("--acc-bias expects X,Y,Z");
            }
        } else if (arg == "--gyro-scale") {
            options.odometry_gyro_scale = std::stod(value("--gyro-scale"));
        } else if (arg == "--imu-delay") {
            options.odometry_imu_delay_s = std::stod(value("--imu-delay"));
        } else if (arg == "--obs-stddev") {
            options.odometry_obs_stddev = std::stod(value("--obs-stddev"));
        } else if (arg == "--max-fts-drop") {
            options.odometry_max_fts_drop = std::stoi(value("--max-fts-drop"));
        } else if (arg == "--acc-noise-scale") {
            options.odometry_acc_noise_scale = std::stod(value("--acc-noise-scale"));
        } else if (arg == "--gyro-noise-scale") {
            options.odometry_gyro_noise_scale = std::stod(value("--gyro-noise-scale"));
        } else if (arg == "--acc-walk-scale") {
            options.odometry_acc_walk_scale = std::stod(value("--acc-walk-scale"));
        } else if (arg == "--gyro-walk-scale") {
            options.odometry_gyro_walk_scale = std::stod(value("--gyro-walk-scale"));
        } else if (arg == "--zupt-sigma") {
            options.odometry_zupt_sigma = std::stod(value("--zupt-sigma"));
        } else if (arg == "--zupt-accel-std") {
            options.odometry_zupt_accel_std = std::stod(value("--zupt-accel-std"));
        } else if (arg == "--zupt-gyro-max") {
            options.odometry_zupt_gyro_max_dps = std::stod(value("--zupt-gyro-max"));
        } else if (arg == "--opencv-threads") {
            options.opencv_threads = std::stoi(value("--opencv-threads"));
        } else if (arg == "--warmup") {
            options.warmup_s = std::stod(value("--warmup"));
        } else if (arg == "--max-frames") {
            options.max_frames = std::stoi(value("--max-frames"));
        } else if (arg == "--trace") {
            options.trace_dir = value("--trace");
        } else if (arg == "--record") {
            options.record_dir = value("--record");
        } else if (arg == "--replay") {
            options.replay_dir = value("--replay");
        } else if (arg == "--check-config") {
            options.check_config = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            std::exit(0);
        } else {
            throw std::runtime_error("unknown option: " + arg);
        }
    }
    if (options.width <= 0 || options.height <= 0 || (options.width % 2) != 0) {
        throw std::runtime_error("width must be positive and even");
    }
    if (options.fps <= 0 || options.pose_port <= 0 || options.pose_port > 65535) {
        throw std::runtime_error("invalid fps or pose port");
    }
    if (options.decode != "cpu" && options.decode != "mpp") {
        throw std::runtime_error("decode must be 'cpu' or 'mpp'");
    }
    if (options.msp_raw_rc_hz < 0 || options.msp_raw_rc_hz > 100) {
        throw std::runtime_error("msp raw RC rate must be between 0 and 100 Hz");
    }
    if (options.tof_i2c.empty()) {
        throw std::runtime_error("--tof-i2c requires a device path");
    }
    if (options.tof_hz < 1 || options.tof_hz > 60) {
        throw std::runtime_error("ToF rate must be between 1 and 60 Hz at 4x4");
    }
    if (options.tof_delay_ms < 0.0) {
        throw std::runtime_error("ToF delay must be non-negative");
    }
    if (options.vertical_accel_noise <= 0.0 || options.vertical_tof_sigma <= 0.0) {
        throw std::runtime_error("vertical gains must be non-negative");
    }
    if (options.control_stage != "alt" && options.control_stage != "forward" &&
        options.control_stage != "full") {
        throw std::runtime_error("control stage must be alt, forward, or full");
    }
    if (options.hover_throttle <= 0.0 || options.hover_throttle >= 1.0) {
        throw std::runtime_error("hover throttle must be between 0 and 1");
    }
    if (options.control_max_speed <= 0.0 || options.control_max_climb <= 0.0) {
        throw std::runtime_error("control speed limits must be positive");
    }
    if (options.control_max_tilt <= 0.0 || options.control_max_tilt > 80.0) {
        throw std::runtime_error("control tilt must be between 0 and 80 degrees");
    }
    if (options.control_max_accel <= 0.0) {
        throw std::runtime_error("--max-accel must be positive");
    }
    if (options.control_pulse_tilt <= 0.0) {
        throw std::runtime_error("--pulse-tilt must be positive");
    }
    if (options.control_kp_vertical < 0.0) {
        throw std::runtime_error("--kp-vertical must be non-negative");
    }
    if (options.control_ki_vertical < 0.0) {
        throw std::runtime_error("--ki-vertical must be non-negative");
    }
    if (options.control_ki_horizontal < 0.0) {
        throw std::runtime_error("--ki-horizontal must be non-negative");
    }
    if (options.control_min_height < 0.0) {
        throw std::runtime_error("minimum height must be non-negative");
    }
    if (options.control_pitch_sign != 1.0 && options.control_pitch_sign != -1.0) {
        throw std::runtime_error("pitch sign must be +1 or -1");
    }
    if (options.control_roll_sign != 1.0 && options.control_roll_sign != -1.0) {
        throw std::runtime_error("roll sign must be +1 or -1");
    }
    if (options.control_rate_hz < 10 || options.control_rate_hz > 100) {
        throw std::runtime_error("control rate must be between 10 and 100 Hz");
    }
    if (options.control && !options.replay_dir.empty()) {
        throw std::runtime_error("control is only supported with live MSP");
    }
    if (!options.record_dir.empty() && !options.replay_dir.empty()) {
        throw std::runtime_error("--record and --replay are mutually exclusive");
    }
    if (options.imu_lookahead < 0.0 || options.imu_lookahead > 0.1
        || options.imu_history <= 0.0) {
        throw std::runtime_error("invalid IMU lookahead/history");
    }
    if (options.opencv_threads < 1 || options.opencv_threads > 8) {
        throw std::runtime_error("opencv threads must be between 1 and 8");
    }
    if (options.warmup_s < 0.0 || options.warmup_s > 5.0) {
        throw std::runtime_error("warmup must be between 0 and 5 seconds");
    }
    return options;
}


} // namespace flyrat::pilot
