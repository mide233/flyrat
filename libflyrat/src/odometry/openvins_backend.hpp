// SPDX-License-Identifier: MIT
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "flyrat/odometry/odometry.hpp"

namespace flyrat::odometry {

class OpenvinsBackend {
public:
    OpenvinsBackend(const std::string& camera_config_path,
        const std::string& trace_dir,
        const Tuning& tuning);
    ~OpenvinsBackend();

    OpenvinsBackend(const OpenvinsBackend&) = delete;
    OpenvinsBackend& operator=(const OpenvinsBackend&) = delete;

    Result track(ImageView image, double timestamp,
        const std::vector<ImuSample>& imu,
        const TofDepthHint* tof);

    void reset();
    void saveTrajectory(const std::string& path) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::odometry
