// SPDX-License-Identifier: MIT
#include "core/body_camera.hpp"

#include <stdexcept>

#include <opencv2/core/persistence.hpp>

namespace flyrat::pilot {

cv::Matx44d loadBodyCamera(const std::string& path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("cannot open camera calibration: " + path);
    }
    cv::Mat matrix;
    fs["imu"]["T_body_camera"] >> matrix;
    if (matrix.rows != 4 || matrix.cols != 4) {
        throw std::runtime_error("imu.T_body_camera must be a 4x4 matrix");
    }
    cv::Matx44d result;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            result(row, col) = matrix.at<double>(row, col);
        }
    }
    return result;
}

Eigen::Matrix4d toEigen(const cv::Matx44d& matrix)
{
    Eigen::Matrix4d result;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            result(row, col) = matrix(row, col);
        }
    }
    return result;
}

} // namespace flyrat::pilot
