// SPDX-License-Identifier: MIT
//
// TCP server that streams the on-vehicle SLAM pose and the sensor samples the
// host bridge mirrors for Foxglove: IMU counts and the four ToF frames. Images
// deliberately stay out of this link; the sensor forwarder exists for those.
//
// Poses are latest-only. IMU and ToF share a bounded queue that drops the
// oldest sample when the host falls behind, so a slow tunnel can never block
// the estimator or the sensor callbacks.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "flyrat/hardware/tof.hpp"
#include "flyrat/sensors/protocol.hpp"

namespace flyrat::pilot {

struct PoseStreamConfig {
    std::string listen_address = "127.0.0.1";
    int listen_port = 5001;
};

// Packs one hardware ToF frame into the fixed-size wire payload. The first
// resolution*resolution zones are copied; the rest stay zero.
sensors::TofPayload encodeTofPayload(const flyrat::hardware::TofFrame& frame);

class PoseStream {
public:
    explicit PoseStream(PoseStreamConfig config);
    ~PoseStream();

    PoseStream(const PoseStream&) = delete;
    PoseStream& operator=(const PoseStream&) = delete;

    void start();
    void stop();

    // device_time_ns should be a Unix-epoch timestamp so the host can use it
    // directly for the ROS message header.
    void publish(const sensors::PosePayload& pose, std::int64_t device_time_ns);
    void publishImu(const sensors::ImuPayload& imu, std::int64_t device_time_ns);
    void publishTof(const sensors::TofPayload& tof, std::int64_t device_time_ns);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::pilot
