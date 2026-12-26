// SPDX-License-Identifier: MIT
//
// Command line options for flyrat_pilot.
//
// Options is a plain data struct so tests and tools can build a configuration
// without going through argv; parseOptions() is the only place that knows the
// flag names and the valid ranges.
#pragma once

#include <string>

namespace flyrat::pilot {

struct Options {
    std::string camera_config
        = "/workspaces/flyrat/libflyrat/configs/camera/ov9281_640x400.yaml";
    std::string imu_config
        = "/workspaces/flyrat/flyrat_play/ros2_ws/src/flyrat_sensors/config/"
          "imu_intrinsics.yaml";
    std::string msp_device = "/dev/ttyAS4";
    int msp_baud = 500000;
    int msp_raw_rc_hz = 50;
    bool tof = false;
    std::string tof_i2c = "/dev/i2c-7";
    std::string tof_gpio_chip = "/dev/gpiochip0";
    int tof_count = 2; // 0 = downward (0x60), 1 = forward (0x62)
    int tof_resolution = 4; // 4 (4x4 @ up to 60 Hz) or 8 (8x8 @ up to 15 Hz)
    int tof_hz = 60;
    double tof_lever_z = 0.0;
    double tof_delay_ms = 0.0;
    double vertical_accel_noise = 1.5;
    double vertical_tof_sigma = 0.02;
    std::string camera_device = "/dev/flyrat_cam_down";
    int width = 640;
    int height = 400;
    int fps = 25;
    std::string decode = "cpu";
    std::string pose_address = "127.0.0.1";
    int pose_port = 5001;
    std::string trajectory = "/tmp/flyrat_pilot.tum";
    std::string map_trajectory;
    double imu_lookahead = 0.010;
    double imu_history = 0.1;

    // OpenVINS mono-inertial + downward ToF tuning; see odometry::Tuning.
    double odometry_acc_scale = 1.0;
    double odometry_acc_bias_x = 0.0;
    double odometry_acc_bias_y = 0.0;
    double odometry_acc_bias_z = 0.0;
    double odometry_gyro_scale = 1.0;
    double odometry_imu_delay_s = 0.0;
    double odometry_acc_noise_scale = 3.5;
    double odometry_gyro_noise_scale = 1.0;
    double odometry_acc_walk_scale = 1.0;
    double odometry_gyro_walk_scale = 1.0;
    int odometry_num_pts = 150;
    int odometry_max_clones = 11;
    int odometry_max_slam = 15;
    bool odometry_use_zupt = true;
    bool odometry_tof_ekf = true;
    double odometry_tof_sigma = 0.035;

    // Onboard loop closure & 2.5D mapping (flyrat::mapping::LoopMapper).
    bool mapping = true;
    std::string vocab_path;
    std::string brief_pattern_path;
    double map_grid_resolution_m = 0.10;
    double map_publish_hz = 1.0;

    int opencv_threads = 2;
    double warmup_s = 1.0;
    int max_frames = 0;
    std::string trace_dir;
    std::string record_dir;
    std::string replay_dir;
    bool replay_fast = false;
    std::string velocity_log;
    bool control = false;
    bool control_dry_run = false;
    std::string control_mode = "angle"; // angle or acro (Ommpc + SE3 fallback)
    std::string control_stage = "alt";
    std::string trajectory_mode = "hover"; // hover, line, square
    double trajectory_span_m = 1.0;
    double acro_max_rate_dps = 400.0;
    double esdf_d_slow_m = 1.00;
    double esdf_d_stop_m = 0.45;
    double takeoff_height_m = 0.80;
    bool auto_takeoff = true;
    bool auto_land = true;
    bool use_vertical_kalman = true;
    double hover_throttle = 0.35;
    double vbat_ref_v = 11.4;
    bool reset_map_on_arm = true;
    double control_max_speed = 1.0;
    double control_max_climb = 0.8;
    double control_max_tilt = 20.0;
    double control_max_accel = 2.5;
    double control_pulse_tilt = 20.0;
    double control_min_height = 0.2;
    double control_kp_horizontal = 1.50;
    double control_ki_horizontal = 0.55;
    double control_kd_horizontal = 0.12;
    double control_kp_vertical = 0.18;
    double control_ki_vertical = 0.09;
    double control_kd_vertical = 0.015;
    double control_stick_deadband_us = 25.0;
    double control_stick_half_range_us = 410.0;
    bool control_full_auto_alt_hold = true;
    bool imu_prediction = true;
    double control_pitch_sign = 1.0;
    double control_roll_sign = 1.0;
    std::string control_log;
    int control_rate_hz = 50;
    bool control_ignore_armed = false;
    bool check_config = false;
};

// Print the flag list to stdout. Called for --help.
void printUsage(const char* program);

// Parse argv into Options. Throws std::runtime_error on an unknown flag or an
// out-of-range value.
Options parseOptions(int argc, char** argv);

} // namespace flyrat::pilot
