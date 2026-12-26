// SPDX-License-Identifier: MIT
#include "pipeline/vertical_pipeline.hpp"

#include <chrono>
#include <ostream>

namespace flyrat::pilot {

namespace {

using Clock = std::chrono::steady_clock;

} // namespace

VerticalPipeline::VerticalPipeline(double lever_arm_z,
    const flyrat::estimation::VerticalKalmanConfig& config)
    : filter_(config)
{
    tof_config_.lever_arm_z = lever_arm_z;
}

VerticalSample VerticalPipeline::update(double stamp_s, double vio_z,
    const Eigen::Vector3d& world_velocity, bool vio_valid,
    const std::optional<flyrat::hardware::TofFrame>& tof_frame,
    double tof_stamp_s, double tof_delay_s,
    const Eigen::Quaterniond& body_to_world,
    double accel_z, bool accel_valid)
{
    VerticalSample sample;

    const auto tof_start = Clock::now();
    flyrat::estimation::TofHeightSample height;
    if (tof_frame) {
        height = flyrat::estimation::extract_downward_height(*tof_frame,
            body_to_world, tof_stamp_s - tof_delay_s, tof_config_);
        sample.tof_height = height.height_m;
    }
    sample.tof_ms = std::chrono::duration<double, std::milli>(
        Clock::now() - tof_start)
                        .count();

    flyrat::estimation::VerticalKalmanInput vertical_input;
    vertical_input.stamp_s = stamp_s;
    vertical_input.vio_z = vio_z;
    vertical_input.vio_valid = vio_valid;
    vertical_input.vio_vz = world_velocity.z();
    vertical_input.vio_vz_valid = vio_valid && world_velocity.allFinite();
    vertical_input.accel_z = accel_z;
    vertical_input.accel_valid = accel_valid;
    vertical_input.tof = height;
    // The same range frame is passed again on cycles that had no new sample;
    // only the first sighting updates the filter.
    if (tof_frame) {
        if (!have_tof_stamp_ || tof_stamp_s > last_tof_stamp_s_) {
            vertical_input.new_measurement = true;
            have_tof_stamp_ = true;
            last_tof_stamp_s_ = tof_stamp_s;
        }
    }
    const auto vertical_start = Clock::now();
    const auto vertical_output = filter_.update(vertical_input);
    sample.vertical_ms = std::chrono::duration<double, std::milli>(
        Clock::now() - vertical_start)
                             .count();

    sample.z = vertical_output.z;
    sample.vz = vertical_output.vz;
    sample.vertical_valid = vertical_output.vertical_valid;
    sample.degraded = vertical_output.degraded;
    sample.error_m = vertical_output.innovation_m;
    sample.tof_age_s = vertical_output.tof_age_s;
    sample.tof_valid = height.valid;
    return sample;
}

void VerticalPipeline::reset()
{
    filter_.reset();
    have_tof_stamp_ = false;
    last_tof_stamp_s_ = 0.0;
}

void writeVerticalCsvHeader(std::ostream& out)
{
    out << "time,vio_z,vio_vz,tof_h,fused_z,fused_vz,error,"
           "tof_age,vertical_valid,degraded,vx_world,vy_world\n"
        << std::flush;
}

void writeVerticalCsvRow(std::ostream& out, double stamp_s, double raw_z,
    const Eigen::Vector3d& world_velocity, const VerticalSample& sample)
{
    out << stamp_s << "," << raw_z << "," << world_velocity.z() << ","
        << sample.tof_height << "," << sample.z << "," << sample.vz << ","
        << sample.error_m << "," << sample.tof_age_s << ","
        << (sample.vertical_valid ? 1 : 0) << ","
        << (sample.degraded ? 1 : 0) << ","
        << world_velocity.x() << "," << world_velocity.y() << "\n"
        << std::flush;
}

} // namespace flyrat::pilot
