// SPDX-License-Identifier: MIT
#include "slam/msp_link.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>

#include "app_options.hpp"
#include "control/control_thread.hpp"
#include "core/clock_mapper.hpp"
#include "core/imu_buffer.hpp"
#include "slam/pose_stream.hpp"
#include "flyrat/hardware/serial_transport.hpp"
#include "sensor_bag.hpp"
#include "slam/imu_converter.hpp"

namespace flyrat::pilot {

std::unique_ptr<flyrat::MspInteract> make_msp_link(const MspLinkContext& context)
{
    const auto& options = *context.options;
    const auto& clock = *context.clock;
    const auto& intrinsics = *context.intrinsics;
    auto& imu_buffer = *context.imu_buffer;
    auto& control_snapshot = *context.control;
    BagWriter* bag = context.bag;

    flyrat::MspConfig msp_config;
    msp_config.poll.imu_hz = 200;
    msp_config.poll.attitude_hz = options.control ? 25 : 0;
    msp_config.poll.status_hz = options.control ? 10 : 0;
    msp_config.poll.altitude_hz = 0;
    msp_config.poll.rc_hz = 0;
    msp_config.poll.analog_hz = 0;
    msp_config.poll.motor_hz = 0;
    msp_config.poll.gps_hz = 0;
    msp_config.poll.debug_hz = 0;
    msp_config.poll.raw_rc_hz = options.control ? 50 : options.msp_raw_rc_hz;

    auto msp = std::make_unique<flyrat::MspInteract>(msp_config,
        std::make_unique<flyrat::hardware::SerialTransport>(
            options.msp_device, options.msp_baud));
    msp->set_imu_callback(
        [&](const flyrat::Sample<flyrat::ImuSample>& sample) {
            flyrat::sensors::ImuPayload raw;
            for (std::size_t i = 0; i < 3; ++i) {
                raw.acc[i] = sample.value.acc[i];
                raw.gyro[i] = sample.value.gyro[i];
                raw.mag[i] = sample.value.mag[i];
            }
            const double stamp_s = clock.toEpoch(sample.stamp);
            const auto converted
                = flyrat::pilot::convertImuSample(intrinsics, raw, stamp_s);
            imu_buffer.push(converted);
            if (bag) {
                bag->writeImu(converted);
            }
            if (context.telemetry) {
                context.telemetry->publishImu(
                    raw, std::llround(stamp_s * 1e9));
            }
        });
    // MspInteract copies a callback before it posts each event, so mutable
    // state captured here is discarded after every sample. Keep the snapshot
    // update only; the control loop logs raw RC at 1 Hz.
    msp->set_raw_rc_callback(
        [&](const flyrat::Sample<flyrat::RawRcFrame>& sample) {
            std::lock_guard<std::mutex> lock(control_snapshot.mutex);
            auto& state = control_snapshot.state;
            state.msp_active = sample.value.active;
            state.msp_valid = sample.value.valid;
            state.raw_rc = sample.value.raw;
            state.raw_rc_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_status_callback(
        [&](const flyrat::Sample<flyrat::StatusFrame>& sample) {
            std::lock_guard<std::mutex> lock(control_snapshot.mutex);
            control_snapshot.state.armed = sample.value.armed;
            control_snapshot.state.status_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_attitude_callback(
        [&](const flyrat::Sample<flyrat::Attitude>& sample) {
            constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
            std::lock_guard<std::mutex> lock(control_snapshot.mutex);
            auto& state = control_snapshot.state;
            state.fc_roll_rad = sample.value.roll_deg * kDegToRad;
            state.fc_pitch_rad = sample.value.pitch_deg * kDegToRad;
            state.fc_yaw_rad = sample.value.yaw_deg * kDegToRad;
            state.fc_attitude_valid = true;
            state.attitude_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_link_callback([](bool connected, const std::string& why) {
        std::cerr << "msp: " << (connected ? "connected" : "disconnected")
                  << (why.empty() ? "" : " (" + why + ")") << "\n";
    });
    return msp;
}

} // namespace flyrat::pilot
