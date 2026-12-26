// SPDX-License-Identifier: MIT
//
// Reads camera intrinsics, body->camera extrinsic and body->ToF extrinsic from
// the downward monocular calibration YAML (e.g. ov9281_640x400.yaml).
#pragma once

#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace flyrat::pilot {

struct SensorRigCalibration {
    bool calibrated = false;
    int width = 640;
    int height = 400;
    double fx = 320.0;
    double fy = 320.0;
    double cx = 320.0;
    double cy = 200.0;
    Eigen::Isometry3d T_body_camera = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_body_tof = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_body_tof_front = Eigen::Isometry3d::Identity();
    bool has_tof_front = false;
    float tof_fov_deg = 45.0f;
    float tof_min_range_m = 0.06f;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

SensorRigCalibration loadSensorRigCalibration(const std::string& path);

cv::Matx44d loadBodyCamera(const std::string& path);

Eigen::Matrix4d toEigen(const cv::Matx44d& matrix);

} // namespace flyrat::pilot
