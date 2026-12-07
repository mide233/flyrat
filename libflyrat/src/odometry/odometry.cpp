// SPDX-License-Identifier: MIT
//
// Monocular visual-inertial + downward ToF odometry facade.
#include "flyrat/odometry/odometry.hpp"

#include <fstream>
#include <utility>

#ifdef FLYRAT_ODOMETRY_WITH_OPENVINS
#include "openvins_backend.hpp"
#endif

namespace flyrat::odometry {

struct Odometry::Impl {
    explicit Impl(Options value)
        : options(std::move(value))
    {
    }

    Options options;
    bool shutdown = false;
#ifdef FLYRAT_ODOMETRY_WITH_OPENVINS
    std::unique_ptr<OpenvinsBackend> backend;
#endif
};

Odometry::Odometry(Options options)
    : impl_(std::make_unique<Impl>(std::move(options)))
{
    if (impl_->options.camera_config_path.empty()) {
        throw OdometryError("camera_config_path is empty");
    }
    std::ifstream config(impl_->options.camera_config_path);
    if (!config) {
        throw OdometryError(
            "cannot open camera configuration: " + impl_->options.camera_config_path);
    }

#ifdef FLYRAT_ODOMETRY_WITH_OPENVINS
    if (impl_->options.mode != Mode::kImuMono) {
        throw OdometryError("OpenVINS backend requires Mode::kImuMono");
    }
    impl_->backend = std::make_unique<OpenvinsBackend>(
        impl_->options.camera_config_path, impl_->options.trace_dir,
        impl_->options.tuning);
#endif
}

Odometry::~Odometry() = default;

Result Odometry::track(ImageView image, double timestamp,
    const std::vector<ImuSample>& imu, const TofDepthHint* tof)
{
    if (impl_->shutdown) {
        throw OdometryError("odometry has been shut down");
    }
    if (image.empty()) {
        throw OdometryError("image is empty");
    }

#ifdef FLYRAT_ODOMETRY_WITH_OPENVINS
    return impl_->backend->track(image, timestamp, imu, tof);
#else
    (void)imu;
    (void)tof;
    Result result;
    result.state = State::kNotInitialized;
    result.timestamp = timestamp;
    return result;
#endif
}

void Odometry::reset()
{
#ifdef FLYRAT_ODOMETRY_WITH_OPENVINS
    if (impl_->backend) {
        impl_->backend->reset();
    }
#endif
}

void Odometry::shutdown()
{
    impl_->shutdown = true;
}

void Odometry::saveTrajectory(const std::string& path) const
{
#ifdef FLYRAT_ODOMETRY_WITH_OPENVINS
    if (impl_->backend) {
        impl_->backend->saveTrajectory(path);
        return;
    }
#endif
    (void)path;
    throw OdometryError("trajectory output requires a built odometry backend");
}

} // namespace flyrat::odometry
