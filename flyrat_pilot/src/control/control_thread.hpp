// SPDX-License-Identifier: MIT
//
// 50 Hz velocity-hold control loop and the state it consumes.
//
// The MSP callbacks publish ControlState under a mutex; the control thread
// copies one snapshot per cycle, converts it into a VelocityControllerInput,
// and sends RC overrides unless --control-dry-run is set. AUX4 high engages the
// hold, AUX4 low releases it, and the autostart interlock requires one AUX4-low
// sample before the hold may engage.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <optional>

#include <Eigen/Geometry>

#include "app_options.hpp"
#include "control/acro_controller.hpp"
#include "control/velocity_controller.hpp"
#include "core/clock_mapper.hpp"
#include "core/imu_buffer.hpp"
#include "flyrat/estimation/tof_height.hpp"
#include "flyrat/hardware/tof.hpp"
#include "flyrat/mapping/local_occupancy_grid.hpp"
#include "flyrat/msp_interact.hpp"

namespace flyrat::pilot {

struct ControlState {
    bool vio_valid = false;
    bool msp_active = false;
    bool msp_valid = false;
    bool armed = false;
    bool fc_attitude_valid = false;
    bool have_body_attitude = false;
    double yaw_rad = 0.0;
    double position_z = 0.0;
    double corrected_vz = 0.0;
    bool vertical_valid = false;
    bool vertical_kalman_valid = false;
    double vertical_kalman_z = 0.0;
    double vertical_kalman_vz = 0.0;
    double fc_roll_rad = 0.0;
    double fc_pitch_rad = 0.0;
    double fc_yaw_rad = 0.0;
    Eigen::Vector3d position_world = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();
    Eigen::Quaterniond body_to_world = Eigen::Quaterniond::Identity();
    Eigen::Vector3d bias_accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_gyro = Eigen::Vector3d::Zero();
    bool bias_valid = false;
    std::array<std::uint16_t, 16> raw_rc {};
    double raw_rc_stamp_s = 0.0;
    std::uint16_t rc_throttle_pulse = 1500;
    bool rc_valid = false;
    double rc_stamp_s = 0.0;
    double status_stamp_s = 0.0;
    double attitude_stamp_s = 0.0;
    double vio_stamp_s = 0.0;
    double vio_epoch_s = 0.0;
    double vio_time_offset_s = 0.0;
    double vbat_v = 0.0;
    bool vbat_valid = false;
    double vbat_stamp_s = 0.0;
    double front_tof_min_m = -1.0;
};

struct ControlSnapshot {
    std::mutex mutex;
    ControlState state;
};

struct ControlThreadContext {
    const Options* options = nullptr;
    const ClockMapper* clock = nullptr;
    const ImuBuffer* imu_buffer = nullptr;
    ControlSnapshot* snapshot = nullptr;
    std::mutex* tof_mutex = nullptr;
    std::optional<flyrat::hardware::TofFrame>* latest_down_tof = nullptr;
    double* latest_down_tof_stamp_s = nullptr;
    const flyrat::estimation::TofHeightConfig* tof_height_config = nullptr;
    flyrat::MspInteract* msp = nullptr;
    VelocityController* controller = nullptr;
    AcroTrajectoryController* acro_controller = nullptr;
    std::mutex* occ_mutex = nullptr;
    const flyrat::mapping::LocalOccupancyGrid* occ_grid = nullptr;
    std::ofstream* control_log = nullptr;
    std::atomic<bool>* stop = nullptr;
    std::atomic<bool>* control_stop = nullptr;
};

// Runs until *stop or *control_stop is set. Intended to be the body of the
// control thread.
void run_control_thread(const ControlThreadContext& ctx);

} // namespace flyrat::pilot
