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

    flyrat::MspConfig msp_config;
    msp_config.poll.imu_hz = 200;
    msp_config.poll.attitude_hz = options.control ? 25 : 0;
    msp_config.poll.status_hz = options.control ? 10 : 0;
    msp_config.poll.altitude_hz = 0;
    msp_config.poll.rc_hz = options.control ? 20 : 0;
    msp_config.poll.analog_hz = options.control ? 5 : 0;
    msp_config.poll.motor_hz = 0;
    msp_config.poll.gps_hz = 0;
    msp_config.poll.debug_hz = 0;
    msp_config.poll.raw_rc_hz = options.control ? 50 : options.msp_raw_rc_hz;

    // MspInteract owns these callbacks for its whole lifetime, which outlives
    // this function (and the caller's MspLinkContext block). Capture the
    // pointed-to objects by value instead of capturing the context or the
    // local references by reference.
    const auto* clock_p = context.clock;
    const auto* intrinsics_p = context.intrinsics;
    auto* imu_buffer_p = context.imu_buffer;
    auto* bag_p = context.bag;
    auto* telemetry_p = context.telemetry;
    auto* control_p = context.control;

    auto msp = std::make_unique<flyrat::MspInteract>(msp_config,
        std::make_unique<flyrat::hardware::SerialTransport>(
            options.msp_device, options.msp_baud));
    msp->set_imu_callback(
        [clock_p, intrinsics_p, imu_buffer_p, bag_p,
            telemetry_p](const flyrat::Sample<flyrat::ImuSample>& sample) {
            flyrat::sensors::ImuPayload raw;
            for (std::size_t i = 0; i < 3; ++i) {
                raw.acc[i] = sample.value.acc[i];
                raw.gyro[i] = sample.value.gyro[i];
                raw.mag[i] = sample.value.mag[i];
            }
            const double stamp_s = clock_p->toEpoch(sample.stamp);
            const auto converted
                = flyrat::pilot::convertImuSample(
                    *intrinsics_p, raw, stamp_s);
            imu_buffer_p->push(converted);
            if (bag_p) {
                bag_p->writeImu(converted);
            }
            if (telemetry_p) {
                telemetry_p->publishImu(raw, std::llround(stamp_s * 1e9));
            }
        });
    // MspInteract copies a callback before it posts each event, so mutable
    // state captured here is discarded after every sample. Keep the snapshot
    // update only; the control loop logs raw RC at 1 Hz.
    msp->set_raw_rc_callback(
        [control_p](const flyrat::Sample<flyrat::RawRcFrame>& sample) {
            std::lock_guard<std::mutex> lock(control_p->mutex);
            auto& state = control_p->state;
            state.msp_active = sample.value.active;
            state.msp_valid = sample.value.valid;
            state.raw_rc = sample.value.raw;
            state.raw_rc_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_rc_callback(
        [control_p](const flyrat::Sample<flyrat::RcFrame>& sample) {
            // Betaflight MSP_RC (105) returns internal rcData[] in AERT order
            // ([0]=Roll, [1]=Pitch, [2]=Yaw, [3]=Throttle), unlike
            // MSP_RAW_RC_ORIGINAL / MSP_SET_RAW_RC which use AETR.
            if (sample.value.channels.size() < 4) {
                return;
            }
            std::lock_guard<std::mutex> lock(control_p->mutex);
            control_p->state.rc_throttle_pulse = sample.value.channels[3];
            control_p->state.rc_valid = true;
            control_p->state.rc_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_status_callback(
        [control_p](const flyrat::Sample<flyrat::StatusFrame>& sample) {
            std::lock_guard<std::mutex> lock(control_p->mutex);
            control_p->state.armed = sample.value.armed;
            control_p->state.status_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_attitude_callback(
        [control_p](const flyrat::Sample<flyrat::Attitude>& sample) {
            constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
            std::lock_guard<std::mutex> lock(control_p->mutex);
            auto& state = control_p->state;
            state.fc_roll_rad = sample.value.roll_deg * kDegToRad;
            state.fc_pitch_rad = sample.value.pitch_deg * kDegToRad;
            state.fc_yaw_rad = sample.value.yaw_deg * kDegToRad;
            state.fc_attitude_valid = true;
            state.attitude_stamp_s
                = std::chrono::duration<double>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count();
        });
    msp->set_analog_callback(
        [control_p](const flyrat::Sample<flyrat::AnalogFrame>& sample) {
            std::lock_guard<std::mutex> lock(control_p->mutex);
            auto& state = control_p->state;
            state.vbat_v = sample.value.voltage_v;
            state.vbat_valid = sample.value.voltage_v > 0.0;
            state.vbat_stamp_s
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
