// SPDX-License-Identifier: MIT
//
// Forwards real vehicle sensors to a development machine over a TCP tunnel
// (normally `adb forward tcp:5000 tcp:5000`).
//
// The forwarder is deliberately a separate program from the flight runtime:
// IMU, downward ToF and the downward monochrome camera can be streamed while
// algorithms are being developed or calibrated. Sensor callbacks only encode
// and enqueue; a dedicated writer thread performs socket I/O, so a slow host
// can drop image frames without stalling the IMU or ToF readers.
#pragma once

#include <memory>
#include <string>

#include "flyrat/hardware/mono_jpeg_source.hpp"
#include "flyrat/hardware/tof.hpp"

namespace flyrat::pilot {

struct SensorForwarderConfig {
    std::string listen_address = "127.0.0.1";
    int listen_port = 5000;

    bool enable_imu = true;
    std::string msp_device = "/dev/ttyAS4";
    int msp_baud = 500000;

    bool enable_tof = true;
    hardware::TofConfig tof;

    bool enable_camera = true;
    hardware::MonoJpegConfig camera;
};

class SensorForwarder {
public:
    explicit SensorForwarder(SensorForwarderConfig config);
    ~SensorForwarder();

    SensorForwarder(const SensorForwarder&) = delete;
    SensorForwarder& operator=(const SensorForwarder&) = delete;

    // Opens the listening socket and starts the enabled sensors. Sensor
    // failures are reported on stderr but do not prevent the other sensors
    // from being forwarded.
    void start();
    void stop();

    bool running() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::pilot
