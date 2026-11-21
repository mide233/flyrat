// SPDX-License-Identifier: MIT
//
// Reads the body->camera extrinsic from the camera calibration file.
#pragma once

#include <string>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace flyrat::pilot {

cv::Matx44d loadBodyCamera(const std::string& path);

Eigen::Matrix4d toEigen(const cv::Matx44d& matrix);

} // namespace flyrat::pilot
