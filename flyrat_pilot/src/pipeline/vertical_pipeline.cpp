// SPDX-License-Identifier: MIT
#include "pipeline/vertical_pipeline.hpp"

#include <chrono>
#include <ostream>

namespace flyrat::pilot {

namespace {

using Clock = std::chrono::steady_clock;

flyrat::estimation::VerticalCorrectorConfig makeCorrectorConfig(
    double kz, double kv, double bias_gain)
{
    flyrat::estimation::VerticalCorrectorConfig config;
    config.kz = kz;
    config.kv = kv;
    config.bias_gain = bias_gain;
    return config;
}

} // namespace

VerticalPipeline::VerticalPipeline(double lever_arm_z, double kz, double kv,
    double bias_gain)
    : corrector_(makeCorrectorConfig(kz, kv, bias_gain))
{
    tof_config_.lever_arm_z = lever_arm_z;
}

VerticalSample VerticalPipeline::update(double stamp_s, double vio_z,
    const Eigen::Vector3d& world_velocity, bool vio_valid,
    const std::optional<flyrat::hardware::TofFrame>& tof_frame,
    double tof_stamp_s, double tof_delay_s,
    const Eigen::Quaterniond& body_to_world)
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

    flyrat::estimation::VerticalInput vertical_input;
    vertical_input.stamp_s = stamp_s;
    vertical_input.z = vio_z;
    vertical_input.vz = world_velocity.z();
    vertical_input.vio_valid = vio_valid;
    vertical_input.tof = height;
    const auto vertical_start = Clock::now();
    const auto vertical_output = corrector_.update(vertical_input);
    sample.vertical_ms = std::chrono::duration<double, std::milli>(
        Clock::now() - vertical_start)
                             .count();

    sample.z = vertical_output.z;
    sample.vz = vertical_output.vz;
    sample.vertical_valid = vertical_output.vertical_valid;
    sample.degraded = vertical_output.degraded;
    sample.error_m = vertical_output.error_m;
    sample.tof_age_s = vertical_output.tof_age_s;
    sample.tof_valid = height.valid;
    return sample;
}

void VerticalPipeline::reset()
{
    corrector_.reset();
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
