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
        << "  --camera-config PATH   downward mono+IMU+ToF calibration YAML\n"
        << "  --imu-config PATH      IMU scale/misalignment YAML\n"
        << "  --msp-device DEV       flight controller serial device (default /dev/ttyAS4)\n"
        << "  --msp-baud BAUD        MSP baud rate (default 500000)\n"
        << "  --msp-raw-rc-hz HZ     pre-override RC poll rate (default 50, 0 off)\n"
        << "  --tof                  enable VL53L5CX ToF array (owns /dev/i2c-7;\n"
        << "                         stop flyrat_sensor_forwarder first)\n"
        << "  --tof-i2c DEV          ToF I2C device (default /dev/i2c-7)\n"
        << "  --tof-gpio-chip DEV    ToF GPIO v2 chip (default /dev/gpiochip0, empty=sysfs)\n"
        << "  --tof-count N          number of ToF sensors 1..4 (default 2: down+front)\n"
        << "  --tof-resolution N     ToF zone grid: 4 (4x4, default) or 8 (8x8)\n"
        << "  --tof-hz HZ            ToF ranging rate (default 60 at 4x4, max 15 at 8x8)\n"
        << "  --tof-lever-z M        ToF sensor z in body frame, down negative\n"
        << "  --tof-delay-ms MS      ToF timestamp delay (default 0)\n"
        << "  --vertical-accel-noise Q  vertical Kalman acceleration noise (default 1.5)\n"
        << "  --vertical-tof-sigma M    vertical filter ToF noise, metres (default 0.02)\n"
        << "  --velocity-log PATH    write per-frame velocity CSV\n"
        << "  --control              enable VIO/ToF velocity hold (default off)\n"
        << "  --control-dry-run      compute control but do not send MSP RC\n"
        << "  --control-mode MODE    angle (legacy PID) or acro (Ommpc+SE3, default angle)\n"
        << "  --control-stage MODE   alt, forward, or full (default alt)\n"
        << "  --trajectory-mode MODE hover, line, or square (acro mode, default hover)\n"
        << "  --trajectory-span M    line/square span in metres (default 1.0)\n"
        << "  --acro-max-rate-dps D  Betaflight linear ACRO rate at full stick (default 400)\n"
        << "  --esdf-d-slow M        ESDF slowdown distance (default 1.00)\n"
        << "  --esdf-d-stop M        ESDF hard-stop distance (default 0.45)\n"
        << "  --takeoff-height M     ground auto-takeoff height in m, 0 disables (default 1.00)\n"
        << "  --no-auto-takeoff      disable ground auto-takeoff in acro mode\n"
        << "  --no-auto-land         disable low-throttle auto-land in acro mode\n"
        << "  --no-vertical-kalman   disable decoupled 1D VerticalKalmanFilter Z/Vz aiding\n"
        << "  --hover-throttle X     hover throttle 0..1 (default 0.35)\n"
        << "  --vbat-ref V           3S ref voltage for thrust FF, 0 disables (default 11.4)\n"
        << "  --no-reset-map-on-arm  keep pre-arm LoopMapper/vertical state on arming\n"
        << "  --max-speed MPS        horizontal speed limit (default 1.0)\n"
        << "  --max-climb MPS        vertical speed limit (default 0.8)\n"
        << "  --max-tilt DEG         tilt limit (default 20)\n"
        << "  --max-accel MPS2       horizontal acceleration clamp (default 2.5)\n"
        << "  --pulse-tilt DEG       angle that maps to full stick (default 20, linear FC rates)\n"
        << "  --kp-horizontal F      horizontal velocity P gain, 1/s (default 1.50)\n"
        << "  --ki-horizontal F      horizontal velocity I gain, 1/s^2 (default 0.55)\n"
        << "  --kd-horizontal F      horizontal D-on-measurement gain (default 0.12)\n"
        << "  --kp-vertical F        vertical rate P gain, throttle per m/s (default 0.18)\n"
        << "  --ki-vertical F        vertical rate I gain (default 0.09)\n"
        << "  --kd-vertical F        vertical D-on-measurement gain (default 0.015)\n"
        << "  --stick-deadband US    center stick deadband in us (default 25)\n"
        << "  --stick-range US       receiver half-range in us (default 410)\n"
        << "  --no-full-alt-hold     disable auto altitude lock in full throttle deadband\n"
        << "  --no-imu-prediction    disable 200 Hz IMU forward state prediction in control\n"
        << "  --min-height M         minimum ToF height (default 0.2)\n"
        << "  --pitch-sign S         pitch output sign, +1 or -1 (default +1)\n"
        << "  --roll-sign S          roll output sign, +1 or -1 (default +1)\n"
        << "  --control-log PATH     write control CSV to PATH\n"
        << "  --control-rate HZ      control loop rate (default 50)\n"
        << "  --control-ignore-armed bench only: ignore MSP armed flag\n"
        << "  --camera-device DEV    V4L2 MJPEG device (default /dev/flyrat_cam_down)\n"
        << "  --width N              mono camera width (default 640)\n"
        << "  --height N             mono camera height (default 400)\n"
        << "  --fps N                delivered camera frame rate (default 25);\n"
        << "                         capture always runs at the sensor maximum\n"
        << "  --decode MODE          MJPEG decoder: cpu (default) or mpp\n"
        << "  --pose-address ADDR    telemetry stream listen address (default 127.0.0.1)\n"
        << "  --pose-port PORT       telemetry stream port (default 5001)\n"
        << "  --trajectory PATH      odom TUM output, empty disables\n"
        << "  --map-trajectory PATH  loop-closed map TUM output, empty disables\n"
        << "  --imu-lookahead SEC    IMU samples after each frame (default 0.010)\n"
        << "  --imu-history SEC      IMU history for the first frame (default 0.1)\n"
        << "  --acc-scale F          scale accelerometer input (default 1.0)\n"
        << "  --acc-bias X,Y,Z       accelerometer bias in m/s^2 (default 0,0,0)\n"
        << "  --gyro-scale F         scale gyroscope input (default 1.0)\n"
        << "  --imu-delay SEC        extra camera-IMU delay (default 0.0)\n"
        << "  --acc-noise-scale F    IMU accel noise multiplier (default 3.5)\n"
        << "  --gyro-noise-scale F   IMU gyro noise multiplier (default 1.0)\n"
        << "  --acc-walk-scale F     accel bias random-walk multiplier (default 1.0)\n"
        << "  --gyro-walk-scale F    gyro bias random-walk multiplier (default 1.0)\n"
        << "  --num-pts N            OpenVINS max tracked features (default 150)\n"
        << "  --max-clones N         OpenVINS sliding-window clones (default 11)\n"
        << "  --max-slam N           OpenVINS max SLAM landmarks (default 15)\n"
        << "  --no-zupt              disable OpenVINS zero-velocity updates\n"
        << "  --no-tof-ekf           disable tightly-coupled ToF EKF height update\n"
        << "  --tof-ekf-sigma M      ToF EKF update noise sigma (default 0.035)\n"
        << "  --no-mapping           disable onboard loop closure & 2.5D elevation map\n"
        << "  --vocab PATH           DBoW2 BRIEF binary vocabulary (brief_k10L6.bin)\n"
        << "  --brief-pattern PATH   BRIEF pattern YAML (brief_pattern.yml)\n"
        << "  --map-grid-res M       2.5D elevation grid cell size in m (default 0.10)\n"
        << "  --map-publish-hz HZ    map snapshot broadcast rate (default 1.0)\n"
        << "  --opencv-threads N     OpenCV worker threads (default 2)\n"
        << "  --warmup SEC           drop camera frames before SLAM starts (default 1.0)\n"
        << "  --max-frames N         stop after N processed frames (testing)\n"
        << "  --trace DIR            write per-frame timing CSVs to DIR\n"
        << "  --record DIR           record camera JPEG + IMU + ToF into DIR\n"
        << "  --replay DIR           replay a recorded DIR instead of camera/MSP\n"
        << "  --replay-fast          replay as fast as possible with deterministic sync\n"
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
        } else if (arg == "--tof-gpio-chip") {
            options.tof_gpio_chip = value("--tof-gpio-chip");
        } else if (arg == "--tof-count") {
            options.tof_count = std::stoi(value("--tof-count"));
        } else if (arg == "--tof-resolution") {
            options.tof_resolution = std::stoi(value("--tof-resolution"));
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
        } else if (arg == "--control-mode") {
            options.control_mode = value("--control-mode");
        } else if (arg == "--control-stage") {
            options.control_stage = value("--control-stage");
        } else if (arg == "--trajectory-mode") {
            options.trajectory_mode = value("--trajectory-mode");
        } else if (arg == "--trajectory-span") {
            options.trajectory_span_m = std::stod(value("--trajectory-span"));
        } else if (arg == "--acro-max-rate-dps") {
            options.acro_max_rate_dps = std::stod(value("--acro-max-rate-dps"));
        } else if (arg == "--esdf-d-slow") {
            options.esdf_d_slow_m = std::stod(value("--esdf-d-slow"));
        } else if (arg == "--esdf-d-stop") {
            options.esdf_d_stop_m = std::stod(value("--esdf-d-stop"));
        } else if (arg == "--takeoff-height") {
            options.takeoff_height_m = std::stod(value("--takeoff-height"));
            if (options.takeoff_height_m == 0.0) {
                options.auto_takeoff = false;
            }
        } else if (arg == "--no-auto-takeoff") {
            options.auto_takeoff = false;
        } else if (arg == "--no-auto-land") {
            options.auto_land = false;
        } else if (arg == "--use-vertical-kalman") {
            options.use_vertical_kalman = true;
        } else if (arg == "--no-vertical-kalman") {
            options.use_vertical_kalman = false;
        } else if (arg == "--hover-throttle") {
            options.hover_throttle = std::stod(value("--hover-throttle"));
        } else if (arg == "--vbat-ref") {
            options.vbat_ref_v = std::stod(value("--vbat-ref"));
        } else if (arg == "--no-reset-map-on-arm") {
            options.reset_map_on_arm = false;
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
        } else if (arg == "--kp-horizontal") {
            options.control_kp_horizontal = std::stod(value("--kp-horizontal"));
        } else if (arg == "--ki-horizontal") {
            options.control_ki_horizontal = std::stod(value("--ki-horizontal"));
        } else if (arg == "--kd-horizontal") {
            options.control_kd_horizontal = std::stod(value("--kd-horizontal"));
        } else if (arg == "--kp-vertical") {
            options.control_kp_vertical = std::stod(value("--kp-vertical"));
        } else if (arg == "--ki-vertical") {
            options.control_ki_vertical = std::stod(value("--ki-vertical"));
        } else if (arg == "--kd-vertical") {
            options.control_kd_vertical = std::stod(value("--kd-vertical"));
        } else if (arg == "--stick-deadband") {
            options.control_stick_deadband_us = std::stod(value("--stick-deadband"));
        } else if (arg == "--stick-range") {
            options.control_stick_half_range_us = std::stod(value("--stick-range"));
        } else if (arg == "--no-full-alt-hold") {
            options.control_full_auto_alt_hold = false;
        } else if (arg == "--no-imu-prediction") {
            options.imu_prediction = false;
        } else if (arg == "--horizontal-pid" || arg == "--vertical-pid") {
            // Deprecated legacy flags kept as no-op for script compatibility.
            (void)value(arg.c_str());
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
        } else if (arg == "--map-trajectory") {
            options.map_trajectory = value("--map-trajectory");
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
        } else if (arg == "--acc-noise-scale") {
            options.odometry_acc_noise_scale = std::stod(value("--acc-noise-scale"));
        } else if (arg == "--gyro-noise-scale") {
            options.odometry_gyro_noise_scale = std::stod(value("--gyro-noise-scale"));
        } else if (arg == "--acc-walk-scale") {
            options.odometry_acc_walk_scale = std::stod(value("--acc-walk-scale"));
        } else if (arg == "--gyro-walk-scale") {
            options.odometry_gyro_walk_scale = std::stod(value("--gyro-walk-scale"));
        } else if (arg == "--num-pts") {
            options.odometry_num_pts = std::stoi(value("--num-pts"));
        } else if (arg == "--max-clones") {
            options.odometry_max_clones = std::stoi(value("--max-clones"));
        } else if (arg == "--max-slam") {
            options.odometry_max_slam = std::stoi(value("--max-slam"));
        } else if (arg == "--no-zupt") {
            options.odometry_use_zupt = false;
        } else if (arg == "--no-tof-ekf") {
            options.odometry_tof_ekf = false;
        } else if (arg == "--tof-ekf-sigma") {
            options.odometry_tof_sigma = std::stod(value("--tof-ekf-sigma"));
        } else if (arg == "--no-mapping") {
            options.mapping = false;
        } else if (arg == "--vocab") {
            options.vocab_path = value("--vocab");
        } else if (arg == "--brief-pattern") {
            options.brief_pattern_path = value("--brief-pattern");
        } else if (arg == "--map-grid-res") {
            options.map_grid_resolution_m = std::stod(value("--map-grid-res"));
        } else if (arg == "--map-publish-hz") {
            options.map_publish_hz = std::stod(value("--map-publish-hz"));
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
        } else if (arg == "--replay-fast") {
            options.replay_fast = true;
        } else if (arg == "--check-config") {
            options.check_config = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            std::exit(0);
        } else {
            throw std::runtime_error("unknown option: " + arg);
        }
    }
    if (options.width <= 0 || options.height <= 0) {
        throw std::runtime_error("width and height must be positive");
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
    if (options.tof_count < 1 || options.tof_count > 4) {
        throw std::runtime_error("--tof-count must be between 1 and 4");
    }
    if (options.tof_resolution != 4 && options.tof_resolution != 8) {
        throw std::runtime_error("--tof-resolution must be 4 or 8");
    }
    const int max_tof_hz = (options.tof_resolution == 8) ? 15 : 60;
    if (options.tof_hz < 1 || options.tof_hz > max_tof_hz) {
        throw std::runtime_error("ToF rate out of range for selected resolution");
    }
    if (options.tof_delay_ms < 0.0) {
        throw std::runtime_error("ToF delay must be non-negative");
    }
    if (options.vertical_accel_noise <= 0.0 || options.vertical_tof_sigma <= 0.0) {
        throw std::runtime_error("vertical gains must be positive");
    }
    if (options.odometry_num_pts < 20 || options.odometry_max_clones < 4
        || options.odometry_max_slam < 0 || options.odometry_tof_sigma <= 0.0) {
        throw std::runtime_error("invalid OpenVINS tuning parameters");
    }
    if (options.map_grid_resolution_m <= 0.01 || options.map_publish_hz <= 0.0) {
        throw std::runtime_error("invalid mapping parameters");
    }
    if (options.control_mode != "angle" && options.control_mode != "acro") {
        throw std::runtime_error("control mode must be angle or acro");
    }
    if (options.trajectory_mode != "hover" && options.trajectory_mode != "line"
        && options.trajectory_mode != "square") {
        throw std::runtime_error("trajectory mode must be hover, line, or square");
    }
    if (options.trajectory_span_m <= 0.1 || options.acro_max_rate_dps < 50.0
        || options.esdf_d_stop_m < 0.1 || options.esdf_d_slow_m <= options.esdf_d_stop_m
        || options.takeoff_height_m < 0.0 || options.takeoff_height_m > 3.0) {
        throw std::runtime_error("invalid acro/trajectory/esdf parameters");
    }
    if (options.control_stage != "alt" && options.control_stage != "forward" &&
        options.control_stage != "full") {
        throw std::runtime_error("control stage must be alt, forward, or full");
    }
    if (options.hover_throttle <= 0.0 || options.hover_throttle >= 1.0) {
        throw std::runtime_error("hover throttle must be between 0 and 1");
    }
    if (options.vbat_ref_v < 0.0 || options.vbat_ref_v > 30.0) {
        throw std::runtime_error("vbat-ref must be between 0 and 30 V");
    }
    if (options.control_max_speed <= 0.0 || options.control_max_climb <= 0.0) {
        throw std::runtime_error("control speed limits must be positive");
    }
    if (options.control_max_tilt <= 0.0 || options.control_max_tilt > 80.0) {
        throw std::runtime_error("control tilt must be between 0 and 80 degrees");
    }
    if (options.control_max_accel <= 0.0 || options.control_pulse_tilt <= 0.0) {
        throw std::runtime_error("--max-accel and --pulse-tilt must be positive");
    }
    if (options.control_kp_horizontal < 0.0 || options.control_ki_horizontal < 0.0
        || options.control_kd_horizontal < 0.0 || options.control_kp_vertical < 0.0
        || options.control_ki_vertical < 0.0 || options.control_kd_vertical < 0.0
        || options.control_min_height < 0.0
        || options.control_stick_deadband_us < 0.0
        || options.control_stick_half_range_us <= options.control_stick_deadband_us) {
        throw std::runtime_error("control gains, deadband and min height are invalid");
    }
    if ((options.control_pitch_sign != 1.0 && options.control_pitch_sign != -1.0)
        || (options.control_roll_sign != 1.0 && options.control_roll_sign != -1.0)) {
        throw std::runtime_error("pitch/roll sign must be +1 or -1");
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
