// SPDX-License-Identifier: MIT
#include "core/body_camera.hpp"

#include <stdexcept>
#include <vector>

#include <opencv2/core/persistence.hpp>

namespace flyrat::pilot {
namespace {

Eigen::Matrix4d readMat4(const cv::FileNode& node, const char* name)
{
    cv::Mat m;
    node >> m;
    if (m.rows != 4 || m.cols != 4) {
        throw std::runtime_error(std::string(name) + " must be a 4x4 matrix");
    }
    Eigen::Matrix4d out;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            out(r, c) = m.at<double>(r, c);
        }
    }
    return out;
}

Eigen::Isometry3d toIsometry(const Eigen::Matrix4d& m)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = m.block<3, 3>(0, 0);
    T.translation() = m.block<3, 1>(0, 3);
    return T;
}

} // namespace

SensorRigCalibration loadSensorRigCalibration(const std::string& path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("cannot open camera calibration: " + path);
    }

    SensorRigCalibration cal;
    const cv::FileNode cal_node = fs["calibrated"];
    if (!cal_node.empty()) {
        if (cal_node.isString()) {
            const std::string s = static_cast<std::string>(cal_node);
            cal.calibrated = (s == "true" || s == "True" || s == "1" || s == "yes");
        } else {
            cal.calibrated = (static_cast<int>(cal_node) != 0);
        }
    }

    const cv::FileNode cam = fs["camera"];
    if (!cam.empty()) {
        if (!cam["width"].empty()) {
            cam["width"] >> cal.width;
        }
        if (!cam["height"].empty()) {
            cam["height"] >> cal.height;
        }
        if (!cam["fx"].empty()) {
            cam["fx"] >> cal.fx;
        }
        if (!cam["fy"].empty()) {
            cam["fy"] >> cal.fy;
        }
        if (!cam["cx"].empty()) {
            cam["cx"] >> cal.cx;
        }
        if (!cam["cy"].empty()) {
            cam["cy"] >> cal.cy;
        }
        if (!cam["resolution"].empty()) {
            std::vector<int> res;
            cam["resolution"] >> res;
            if (res.size() == 2) {
                cal.width = res[0];
                cal.height = res[1];
            }
        }
        if (!cam["intrinsics"].empty()) {
            std::vector<double> intr;
            cam["intrinsics"] >> intr;
            if (intr.size() >= 4) {
                cal.fx = intr[0];
                cal.fy = intr[1];
                cal.cx = intr[2];
                cal.cy = intr[3];
            }
        }
    }

    const cv::FileNode imu = fs["imu"];
    if (imu.empty() || imu["T_body_camera"].empty()) {
        throw std::runtime_error("imu.T_body_camera missing in " + path);
    }
    cal.T_body_camera = toIsometry(readMat4(imu["T_body_camera"], "imu.T_body_camera"));

    const cv::FileNode tof = fs["tof"];
    if (!tof.empty() && !tof["T_body_tof"].empty()) {
        cal.T_body_tof = toIsometry(readMat4(tof["T_body_tof"], "tof.T_body_tof"));
    } else {
        cal.T_body_tof = cal.T_body_camera;
    }
    if (!tof.empty() && !tof["T_body_tof_front"].empty()) {
        cal.T_body_tof_front = toIsometry(
            readMat4(tof["T_body_tof_front"], "tof.T_body_tof_front"));
        cal.has_tof_front = true;
    }
    if (!tof.empty() && !tof["fov_deg"].empty()) {
        double fov = 45.0;
        tof["fov_deg"] >> fov;
        if (fov > 5.0 && fov < 150.0) {
            cal.tof_fov_deg = static_cast<float>(fov);
        }
    }
    if (!tof.empty() && !tof["min_range_m"].empty()) {
        double min_r = 0.06;
        tof["min_range_m"] >> min_r;
        if (min_r >= 0.0 && min_r < 1.0) {
            cal.tof_min_range_m = static_cast<float>(min_r);
        }
    }

    return cal;
}

cv::Matx44d loadBodyCamera(const std::string& path)
{
    const auto cal = loadSensorRigCalibration(path);
    const Eigen::Matrix4d m = cal.T_body_camera.matrix();
    cv::Matx44d result;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            result(row, col) = m(row, col);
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
