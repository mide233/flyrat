// SPDX-License-Identifier: MIT
//
// Odometry node for the real-vehicle sensor stream.
//
// The receiver publishes the camera images and the IMU asynchronously over ROS
// 2. This node synchronises the two images, keeps a short IMU history, and
// runs the estimator on a dedicated worker thread. Only the newest
// unsynchronised stereo pair is kept, so a slow estimator drops frames instead
// of building latency.
//
// The backend is SchurVINS (stereo-inertial). This node owns the ROS-facing
// concerns - synchronisation, TF, path, diagnostics and reset - and feeds the
// estimator a small IMU window that includes samples slightly after the image
// stamp, which the SchurVINS/SVO frontend needs for its propagation step.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/persistence.hpp>
#include <opencv2/imgproc.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "flyrat/estimation/tof_height.hpp"
#include "flyrat/estimation/vertical_corrector.hpp"
#include "flyrat/hardware/tof.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "flyrat_sensors_interfaces/msg/tof_frame.hpp"

namespace flyrat::odometry {

namespace {

using Image = sensor_msgs::msg::Image;
using StereoPolicy = message_filters::sync_policies::ApproximateTime<Image, Image>;

const char* state_name(State state)
{
    switch (state) {
    case State::kTracking:
        return "TRACKING";
    case State::kRecentlyLost:
        return "RECENTLY_LOST";
    case State::kLost:
        return "LOST";
    case State::kNotInitialized:
    default:
        return "NOT_INITIALIZED";
    }
}

std::uint8_t diagnostic_level(State state)
{
    switch (state) {
    case State::kTracking:
        return diagnostic_msgs::msg::DiagnosticStatus::OK;
    case State::kRecentlyLost:
    case State::kNotInitialized:
        return diagnostic_msgs::msg::DiagnosticStatus::WARN;
    case State::kLost:
    default:
        return diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    }
}

diagnostic_msgs::msg::KeyValue value(const std::string& key, const std::string& text)
{
    diagnostic_msgs::msg::KeyValue item;
    item.key = key;
    item.value = text;
    return item;
}

cv::Mat to_gray(const Image& msg)
{
    if (msg.height == 0 || msg.width == 0 || msg.step == 0) {
        return {};
    }
    if (msg.data.size() < static_cast<std::size_t>(msg.step) * msg.height) {
        return {};
    }

    int type = 0;
    int conversion = 0;
    if (msg.encoding == "mono8" || msg.encoding == "8UC1") {
        type = CV_8UC1;
    } else if (msg.encoding == "bgr8") {
        type = CV_8UC3;
        conversion = cv::COLOR_BGR2GRAY;
    } else if (msg.encoding == "rgb8") {
        type = CV_8UC3;
        conversion = cv::COLOR_RGB2GRAY;
    } else if (msg.encoding == "bgra8") {
        type = CV_8UC4;
        conversion = cv::COLOR_BGRA2GRAY;
    } else if (msg.encoding == "rgba8") {
        type = CV_8UC4;
        conversion = cv::COLOR_RGBA2GRAY;
    } else {
        return {};
    }

    cv::Mat view(msg.height, msg.width, type,
        const_cast<unsigned char*>(msg.data.data()), msg.step);
    if (type == CV_8UC1) {
        return view.clone();
    }
    cv::Mat gray;
    cv::cvtColor(view, gray, conversion);
    return gray;
}

} // namespace

class OdometryNode : public rclcpp::Node {
public:
    OdometryNode()
        : Node("odometry_node")
    {
        camera_config_path_ = declare_parameter<std::string>("camera_config_path", "");
        left_topic_ = declare_parameter<std::string>(
            "left_topic", "/flyrat/sensors/stereo/left/image_raw");
        right_topic_ = declare_parameter<std::string>(
            "right_topic", "/flyrat/sensors/stereo/right/image_raw");
        imu_topic_ = declare_parameter<std::string>("imu_topic", "/flyrat/sensors/imu");
        mode_ = declare_parameter<std::string>("mode", "imu_stereo");
        world_frame_ = declare_parameter<std::string>("world_frame", "odometry_map");
        body_frame_ = declare_parameter<std::string>("body_frame", "imu_link");
        camera_frame_ = declare_parameter<std::string>(
            "camera_frame", "camera_left_optical_frame");
        right_camera_frame_ = declare_parameter<std::string>(
            "right_camera_frame", "camera_right_optical_frame");
        sync_slop_ = declare_parameter<double>("sync_slop", 0.010);
        imu_buffer_seconds_ = declare_parameter<double>("imu_buffer_seconds", 1.0);
        imu_lookahead_ = declare_parameter<double>("imu_lookahead", 0.015);
        imu_initial_history_ = declare_parameter<double>("imu_initial_history", 0.1);
        path_max_poses_ = declare_parameter<int>("path_max_poses", 1000);
        path_publish_period_ = declare_parameter<double>("path_publish_period", 0.2);
        status_period_ = declare_parameter<double>("status_period", 1.0);
        trajectory_path_ = declare_parameter<std::string>("trajectory_path", "");
        tof_topic_ = declare_parameter<std::string>(
            "tof_topic", "/flyrat/sensors/tof_0");
        enable_tof_vertical_ = declare_parameter<bool>("enable_tof_vertical", true);
        tof_lever_z_ = declare_parameter<double>("tof_lever_z", 0.0);
        tof_delay_ms_ = declare_parameter<double>("tof_delay_ms", 0.0);
        vertical_kz_ = declare_parameter<double>("vertical_kz", 0.25);
        vertical_kv_ = declare_parameter<double>("vertical_kv", 0.8);
        acc_walk_scale_ = declare_parameter<double>("acc_walk_scale", 100.0);
        acc_noise_scale_ = declare_parameter<double>("acc_noise_scale", 10.0);
        quality_max_fts_drop_ =
            declare_parameter<int>("quality_max_fts_drop", 100);
        zupt_sigma_ = declare_parameter<double>("zupt_sigma", 0.0);

        if (camera_config_path_.empty()) {
            throw std::runtime_error("camera_config_path is required");
        }
        if (mode_ != "stereo" && mode_ != "imu_stereo") {
            throw std::runtime_error("mode must be 'stereo' or 'imu_stereo'");
        }
        if (body_frame_.empty() || camera_frame_.empty() ||
            body_frame_ == camera_frame_) {
            throw std::runtime_error(
                "body_frame and camera_frame must be non-empty and different");
        }
        if (right_camera_frame_.empty() || right_camera_frame_ == camera_frame_ ||
            right_camera_frame_ == body_frame_) {
            throw std::runtime_error(
                "right_camera_frame must be non-empty and differ from body/camera frames");
        }
        load_extrinsics();
        if (sync_slop_ <= 0.0 || imu_buffer_seconds_ <= 0.0 ||
            path_publish_period_ <= 0.0 || status_period_ <= 0.0) {
            throw std::runtime_error("time parameters must be positive");
        }
        if (imu_initial_history_ <= 0.0 || imu_lookahead_ < 0.0 ||
            imu_lookahead_ > 0.1) {
            throw std::runtime_error(
                "imu_initial_history must be positive and imu_lookahead must be in [0, 0.1]");
        }
        if (mode_ == "imu_stereo" && imu_lookahead_ <= 0.0) {
            throw std::runtime_error("imu_stereo mode requires imu_lookahead > 0");
        }
        if (enable_tof_vertical_ && tof_topic_.empty()) {
            throw std::runtime_error(
                "tof_topic must be non-empty when enable_tof_vertical is true");
        }
        if (!std::isfinite(tof_lever_z_) || !std::isfinite(tof_delay_ms_) ||
            tof_delay_ms_ < 0.0 || !std::isfinite(vertical_kz_) ||
            !std::isfinite(vertical_kv_) || vertical_kz_ < 0.0 ||
            vertical_kv_ < 0.0) {
            throw std::runtime_error(
                "ToF vertical parameters must be finite and non-negative");
        }
        if (path_max_poses_ < 2) {
            throw std::runtime_error("path_max_poses must be at least 2");
        }
        if (!std::isfinite(acc_walk_scale_) || acc_walk_scale_ <= 0.0 ||
            !std::isfinite(acc_noise_scale_) || acc_noise_scale_ <= 0.0 ||
            !std::isfinite(zupt_sigma_) || zupt_sigma_ < 0.0) {
            throw std::runtime_error(
                "acc_walk_scale and acc_noise_scale must be positive and "
                "zupt_sigma non-negative");
        }

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/flyrat/odometry/odometry", 10);
        path_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/flyrat/odometry/path", rclcpp::QoS(1).transient_local());
        status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
            "/flyrat/odometry/status", 10);
        velocity_body_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/flyrat/velocity_body", 10);
        reset_service_ = create_service<std_srvs::srv::Trigger>(
            "/flyrat/odometry/reset",
            std::bind(&OdometryNode::on_reset, this, std::placeholders::_1,
                std::placeholders::_2));
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        static_tf_broadcaster_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
        publish_static_extrinsics();

        path_.header.frame_id = world_frame_;

        rclcpp::QoS image_qos = rclcpp::SensorDataQoS();
        image_qos.keep_last(2);
        const rmw_qos_profile_t qos = image_qos.get_rmw_qos_profile();
        left_sub_.subscribe(this, left_topic_, qos);
        right_sub_.subscribe(this, right_topic_, qos);
        sync_ = std::make_unique<message_filters::Synchronizer<StereoPolicy>>(
            StereoPolicy(10), left_sub_, right_sub_);
        sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(sync_slop_));
        sync_->registerCallback(
            std::bind(&OdometryNode::on_stereo, this, std::placeholders::_1,
                std::placeholders::_2));

        use_imu_ = mode_ == "imu_stereo";
        const bool use_imu = use_imu_;
        if (use_imu) {
            imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
                imu_topic_, rclcpp::SensorDataQoS(),
                std::bind(&OdometryNode::on_imu, this, std::placeholders::_1));
        }

        if (enable_tof_vertical_ && !use_imu) {
            RCLCPP_WARN(get_logger(),
                "disabling ToF vertical correction: pure stereo world is not gravity aligned");
            enable_tof_vertical_ = false;
        }
        if (enable_tof_vertical_) {
            estimation::TofHeightConfig height_config;
            height_config.lever_arm_z = tof_lever_z_;
            tof_height_config_ = height_config;

            estimation::VerticalCorrectorConfig corrector_config;
            corrector_config.kz = vertical_kz_;
            corrector_config.kv = vertical_kv_;
            vertical_corrector_ =
                std::make_unique<estimation::VerticalCorrector>(corrector_config);

            tof_sub_ = create_subscription<flyrat_sensors_interfaces::msg::TofFrame>(
                tof_topic_, rclcpp::SensorDataQoS().keep_last(5),
                std::bind(&OdometryNode::on_tof, this, std::placeholders::_1));
            RCLCPP_INFO(get_logger(),
                "downward ToF %s -> vertical velocity correction (lever_z %.3f m, delay %.1f ms)",
                tof_topic_.c_str(), tof_lever_z_, tof_delay_ms_);
        }

        Options options;
        options.mode = use_imu ? Mode::kImuStereo : Mode::kStereo;
        options.camera_config_path = camera_config_path_;
        options.tuning.acc_walk_scale = acc_walk_scale_;
        options.tuning.acc_noise_scale = acc_noise_scale_;
        options.tuning.quality_max_fts_drop = quality_max_fts_drop_;
        options.tuning.zupt_sigma = zupt_sigma_;
        RCLCPP_INFO(get_logger(), "loading %s odometry calibration %s",
            use_imu ? "IMU-stereo" : "stereo", camera_config_path_.c_str());
        odometry_ = std::make_unique<Odometry>(options);
        RCLCPP_INFO(get_logger(), "odometry backend initialized");
        const std::string imu_suffix = use_imu ? ", " + imu_topic_ : "";
        RCLCPP_INFO(get_logger(),
            "subscribed to %s, %s%s; publishing /flyrat/odometry/{odometry,path,status} "
            "and /flyrat/velocity_body",
            left_topic_.c_str(), right_topic_.c_str(), imu_suffix.c_str());

        last_status_time_ = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch())
                                .count();
        worker_ = std::thread(&OdometryNode::worker_loop, this);
        status_timer_ = create_wall_timer(
            std::chrono::milliseconds(
                static_cast<int>(status_period_ * 1000.0)),
            std::bind(&OdometryNode::publish_status, this));
    }

    ~OdometryNode() override
    {
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            stop_ = true;
        }
        queue_cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }

        if (odometry_) {
            try {
                odometry_->shutdown();
            } catch (const std::exception& error) {
                RCLCPP_ERROR(get_logger(), "failed to shut down odometry: %s", error.what());
            }
            if (!trajectory_path_.empty()) {
                try {
                    odometry_->saveTrajectory(trajectory_path_);
                    RCLCPP_INFO(get_logger(), "saved trajectory to %s",
                        trajectory_path_.c_str());
                } catch (const std::exception& error) {
                    RCLCPP_ERROR(get_logger(), "failed to save trajectory: %s", error.what());
                }
            }
        }
    }

private:
    struct PendingFrame {
        cv::Mat left;
        cv::Mat right;
        rclcpp::Time stamp;
        double stamp_s = 0.0;
    };

    struct TofSample {
        hardware::TofFrame frame;
        double stamp_s = 0.0;
    };

    struct VerticalTelemetry {
        bool velocity_valid = false;
        bool vertical_valid = false;
        bool degraded = false;
        bool tof_valid = false;
        double tof_age_s = -1.0;
        double tof_height_m = 0.0;
        int tof_valid_zones = 0;
    };

    void load_extrinsics()
    {
        cv::FileStorage config(camera_config_path_, cv::FileStorage::READ);
        if (!config.isOpened()) {
            throw std::runtime_error(
                "cannot open camera configuration: " + camera_config_path_);
        }

        const auto read_isometry = [&](const cv::FileNode& node,
                                       const std::string& key) {
            cv::Mat node_mat;
            node >> node_mat;
            if (node.empty() || node_mat.rows != 4 || node_mat.cols != 4) {
                throw std::runtime_error(
                    key + " must be a 4x4 matrix in " + camera_config_path_);
            }
            cv::Mat mat64;
            node_mat.convertTo(mat64, CV_64F);
            Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
            for (int row = 0; row < 4; ++row) {
                for (int col = 0; col < 4; ++col) {
                    matrix(row, col) = mat64.at<double>(row, col);
                }
            }
            const Eigen::Matrix3d rotation = matrix.block<3, 3>(0, 0);
            if (!rotation.allFinite() ||
                (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
                std::abs(rotation.determinant() - 1.0) > 1e-3) {
                throw std::runtime_error(key + " rotation is not orthonormal");
            }
            Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
            out.linear() = rotation;
            out.translation() = matrix.block<3, 1>(0, 3);
            return out;
        };

        // imu.T_body_camera maps a point in the left optical frame into the
        // IMU/body frame. That is also the pose of the camera in the body
        // frame, exactly what the imu_link -> camera static TF must broadcast.
        T_body_camera_ = read_isometry(
            config["imu"]["T_body_camera"], "imu.T_body_camera");
        // Composing T_world_camera into T_world_body needs the inverse.
        T_camera_body_ = T_body_camera_.inverse();

        // camera.T_left_right maps right-camera coordinates into the left
        // camera frame (p_left = T * p_right), i.e. the pose of the right
        // camera expressed in the left camera frame.
        const bool has_stereo_extrinsic =
            !config["camera"]["T_left_right"].empty();
        if (has_stereo_extrinsic) {
            T_left_right_ = read_isometry(
                config["camera"]["T_left_right"], "camera.T_left_right");
            has_right_camera_extrinsic_ = true;
        } else {
            RCLCPP_WARN(get_logger(),
                "camera.T_left_right is missing; not publishing %s -> %s",
                camera_frame_.c_str(), right_camera_frame_.c_str());
        }
    }

    void publish_static_extrinsics()
    {
        const auto make_transform = [&](const std::string& parent,
                                        const std::string& child,
                                        const Eigen::Isometry3d& pose) {
            const Eigen::Quaterniond orientation(pose.linear());
            geometry_msgs::msg::TransformStamped transform;
            transform.header.stamp = now();
            transform.header.frame_id = parent;
            transform.child_frame_id = child;
            transform.transform.translation.x = pose.translation().x();
            transform.transform.translation.y = pose.translation().y();
            transform.transform.translation.z = pose.translation().z();
            transform.transform.rotation.x = orientation.x();
            transform.transform.rotation.y = orientation.y();
            transform.transform.rotation.z = orientation.z();
            transform.transform.rotation.w = orientation.w();
            return transform;
        };

        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        transforms.push_back(make_transform(
            body_frame_, camera_frame_, T_body_camera_));
        if (has_right_camera_extrinsic_) {
            transforms.push_back(make_transform(
                camera_frame_, right_camera_frame_, T_left_right_));
        }
        static_tf_broadcaster_->sendTransform(transforms);
    }

    void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg)
    {
        const double timestamp = rclcpp::Time(msg->header.stamp).seconds();
        if (!std::isfinite(timestamp)) {
            return;
        }

        ImuSample sample;
        sample.timestamp = timestamp;
        sample.accel = Eigen::Vector3d(
            msg->linear_acceleration.x,
            msg->linear_acceleration.y,
            msg->linear_acceleration.z);
        sample.gyro = Eigen::Vector3d(
            msg->angular_velocity.x,
            msg->angular_velocity.y,
            msg->angular_velocity.z);

        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            imu_buffer_.push_back(sample);
            const double cutoff = timestamp - imu_buffer_seconds_;
            while (!imu_buffer_.empty() && imu_buffer_.front().timestamp < cutoff) {
                imu_buffer_.pop_front();
            }
            imu_buffer_size_.store(imu_buffer_.size());
        }
        last_imu_stamp_.store(timestamp);
        imu_cv_.notify_all();
    }

    void on_tof(
        const flyrat_sensors_interfaces::msg::TofFrame::ConstSharedPtr& msg)
    {
        // Only sensor 0 is the downward-facing rangefinder.
        if (msg->sensor_id != 0) {
            return;
        }
        const double timestamp =
            rclcpp::Time(msg->header.stamp).seconds() - tof_delay_ms_ / 1000.0;
        if (!std::isfinite(timestamp)) {
            return;
        }

        TofSample sample;
        sample.stamp_s = timestamp;
        sample.frame.sensor = msg->sensor_id;
        sample.frame.resolution = msg->resolution;
        sample.frame.silicon_temp_degc = msg->temperature_c;
        for (std::size_t i = 0; i < msg->zones.size(); ++i) {
            sample.frame.zones[i].distance_mm = msg->zones[i].distance_mm;
            sample.frame.zones[i].target_status = msg->zones[i].target_status;
            sample.frame.zones[i].nb_target = msg->zones[i].nb_target;
        }

        {
            std::lock_guard<std::mutex> lock(tof_mutex_);
            tof_buffer_.push_back(sample);
            const double cutoff = timestamp - 2.0;
            while (!tof_buffer_.empty() &&
                   (tof_buffer_.front().stamp_s < cutoff ||
                       tof_buffer_.size() > 256)) {
                tof_buffer_.pop_front();
            }
        }
        tof_frames_.fetch_add(1);
    }

    std::optional<TofSample> latest_tof(double stamp_s)
    {
        std::lock_guard<std::mutex> lock(tof_mutex_);
        if (tof_buffer_.empty()) {
            return std::nullopt;
        }
        for (auto it = tof_buffer_.rbegin(); it != tof_buffer_.rend(); ++it) {
            if (it->stamp_s <= stamp_s) {
                return *it;
            }
        }
        // A small device/host clock offset can put the newest sample a few
        // milliseconds ahead of the image stamp. Accept it only within 50 ms.
        const TofSample& newest = tof_buffer_.back();
        if (newest.stamp_s - stamp_s <= 0.05) {
            return newest;
        }
        return std::nullopt;
    }

    void on_stereo(const Image::ConstSharedPtr& left_msg,
        const Image::ConstSharedPtr& right_msg)
    {
        if (left_msg->header.stamp.sec == 0 && left_msg->header.stamp.nanosec == 0) {
            return;
        }

        cv::Mat left = to_gray(*left_msg);
        cv::Mat right = to_gray(*right_msg);
        if (left.empty() || right.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "unsupported or malformed stereo image encoding: '%s' / '%s'",
                left_msg->encoding.c_str(), right_msg->encoding.c_str());
            return;
        }
        if (left.size() != right.size()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "left/right image size mismatch: %dx%d vs %dx%d",
                left.cols, left.rows, right.cols, right.rows);
            return;
        }

        PendingFrame frame;
        frame.left = std::move(left);
        frame.right = std::move(right);
        frame.stamp = rclcpp::Time(left_msg->header.stamp);
        frame.stamp_s = frame.stamp.seconds();

        input_pairs_.fetch_add(1);
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            if (pending_) {
                dropped_frames_.fetch_add(1);
            }
            pending_ = std::move(frame);
        }
        queue_cv_.notify_one();
    }

    void worker_loop()
    {
        while (true) {
            PendingFrame frame;
            {
                std::unique_lock<std::mutex> lock(queue_mutex_);
                queue_cv_.wait(lock, [this] { return stop_ || pending_.has_value(); });
                if (stop_ && !pending_) {
                    return;
                }
                frame = std::move(*pending_);
                pending_.reset();
            }
            process(std::move(frame));
        }
    }

    void process(PendingFrame frame)
    {
        double previous_stamp = 0.0;
        std::uint64_t epoch = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            previous_stamp = last_frame_stamp_;
            epoch = reset_epoch_.load();
        }
        if (previous_stamp >= 0.0 && frame.stamp_s <= previous_stamp) {
            dropped_frames_.fetch_add(1);
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "stereo timestamp did not advance (%.9f <= %.9f)",
                frame.stamp_s, previous_stamp);
            return;
        }

        std::vector<ImuSample> imu;
        if (use_imu_) {
            std::unique_lock<std::mutex> lock(imu_mutex_);
            // SchurVINS propagates the state up to the image timestamp and
            // needs at least one IMU sample after it for the backward pass.
            // Wait briefly for that look-ahead sample; the image stamps are
            // slightly behind the IMU stream.
            if (!imu_buffer_.empty() &&
                imu_buffer_.back().timestamp > frame.stamp_s - 0.5) {
                imu_cv_.wait_for(lock,
                    std::chrono::duration<double>(imu_lookahead_ + 0.05),
                    [&] {
                        return !imu_buffer_.empty() &&
                               imu_buffer_.back().timestamp >=
                                   frame.stamp_s + imu_lookahead_;
                    });
            }
            const double begin = previous_stamp >= 0.0
                                     ? previous_stamp
                                     : frame.stamp_s - imu_initial_history_;
            const double end = frame.stamp_s + imu_lookahead_;
            for (const ImuSample& sample : imu_buffer_) {
                if (sample.timestamp > begin && sample.timestamp <= end) {
                    imu.push_back(sample);
                }
            }
            // Keep the buffer intact: the next frame re-reads the tail and the
            // backend deduplicates by timestamp. The producer trims samples
            // older than imu_buffer_seconds_.
            imu_buffer_size_.store(imu_buffer_.size());
        }

        Result result;
        try {
            const ImageView left_view { frame.left.cols, frame.left.rows,
                static_cast<int>(frame.left.step), frame.left.data };
            const ImageView right_view { frame.right.cols, frame.right.rows,
                static_cast<int>(frame.right.step), frame.right.data };
            std::lock_guard<std::mutex> lock(odometry_mutex_);
            result = odometry_->track(left_view, right_view, frame.stamp_s, imu);
        } catch (const std::exception& error) {
            failed_frames_.fetch_add(1);
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                "odometry tracking failed: %s", error.what());
            return;
        }

        std::optional<estimation::VerticalOutput> vertical;
        estimation::TofHeightSample tof_height;
        bool have_tof = false;
        if (enable_tof_vertical_ && vertical_corrector_ && result.pose.valid &&
            result.velocity.valid) {
            const Eigen::Isometry3d world_body = to_world_body(result);
            const Eigen::Quaterniond body_to_world(world_body.linear());

            if (const auto sample = latest_tof(frame.stamp_s)) {
                tof_height = estimation::extract_downward_height(
                    sample->frame, body_to_world, sample->stamp_s,
                    tof_height_config_);
                have_tof = true;
            }

            estimation::VerticalInput input;
            input.stamp_s = frame.stamp_s;
            input.z = world_body.translation().z();
            input.vz = result.velocity.world.z();
            input.vio_valid = result.velocity.valid;
            input.tof = tof_height;
            vertical = vertical_corrector_->update(input);
        }
        update_vertical_telemetry(result.velocity.valid, vertical, tof_height,
            have_tof);

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            // A reset may have happened while track() was running; drop this
            // result instead of repopulating the freshly cleared path.
            if (reset_epoch_.load() != epoch) {
                return;
            }
            last_frame_stamp_ = frame.stamp_s;
            if (result.pose.valid) {
                const Eigen::Isometry3d world_body = to_world_body(result);
                const Eigen::Quaterniond orientation(world_body.linear());
                geometry_msgs::msg::PoseStamped pose;
                pose.header.stamp = frame.stamp;
                pose.header.frame_id = world_frame_;
                pose.pose.position.x = world_body.translation().x();
                pose.pose.position.y = world_body.translation().y();
                pose.pose.position.z = world_body.translation().z();
                pose.pose.orientation.x = orientation.x();
                pose.pose.orientation.y = orientation.y();
                pose.pose.orientation.z = orientation.z();
                pose.pose.orientation.w = orientation.w();
                path_.poses.push_back(std::move(pose));
                while (static_cast<int>(path_.poses.size()) > path_max_poses_) {
                    path_.poses.erase(path_.poses.begin());
                }
                path_.header.stamp = frame.stamp;
            }
        }

        state_.store(result.state);
        processed_frames_.fetch_add(1);

        if (result.pose.valid) {
            publish_pose(result, frame.stamp, vertical);
            publish_path_if_due();
        }
    }

    Eigen::Isometry3d to_world_body(const Result& result)
    {
        Eigen::Isometry3d world_camera = Eigen::Isometry3d::Identity();
        world_camera.linear() = result.pose.orientation.toRotationMatrix();
        world_camera.translation() = result.pose.position;
        Eigen::Isometry3d world_body = world_camera * T_camera_body_;

        // A pure-stereo backend may define its world at the first left-camera
        // frame, whose axes are optical (x right, y down, z forward). Rebase
        // the world to the first tracked body pose so odometry_map is the
        // initial imu_link frame (FLU: x forward, y left, z up). Without this,
        // a forward motion shows up as +z and a climb as -y in Foxglove.
        if (!use_imu_) {
            std::lock_guard<std::mutex> lock(world_origin_mutex_);
            if (!have_body_world_origin_) {
                body_world_origin_ = world_body;
                have_body_world_origin_ = true;
                RCLCPP_INFO(get_logger(),
                    "stereo world frame rebased to the first body pose (FLU)");
            }
            return body_world_origin_.inverse() * world_body;
        }
        return world_body;
    }

    void update_vertical_telemetry(bool velocity_valid,
        const std::optional<estimation::VerticalOutput>& vertical,
        const estimation::TofHeightSample& tof_height, bool have_tof)
    {
        VerticalTelemetry telemetry;
        telemetry.velocity_valid = velocity_valid;
        telemetry.vertical_valid = velocity_valid && vertical &&
            vertical->vertical_valid;
        telemetry.degraded = !vertical || vertical->degraded;
        telemetry.tof_valid = have_tof && tof_height.valid;
        telemetry.tof_height_m = have_tof ? tof_height.height_m : 0.0;
        telemetry.tof_valid_zones = have_tof ? tof_height.valid_zones : 0;
        if (vertical && std::isfinite(vertical->tof_age_s)) {
            telemetry.tof_age_s = vertical->tof_age_s;
        }
        std::lock_guard<std::mutex> lock(vertical_mutex_);
        vertical_telemetry_ = telemetry;
    }

    void publish_pose(const Result& result, const rclcpp::Time& stamp,
        const std::optional<estimation::VerticalOutput>& vertical)
    {
        const Eigen::Isometry3d world_body = to_world_body(result);
        const Eigen::Vector3d& position = world_body.translation();
        const Eigen::Quaterniond orientation(world_body.linear());
        if (!position.allFinite() || !Eigen::Vector4d(orientation.x(),
                orientation.y(), orientation.z(), orientation.w()).allFinite()) {
            return;
        }

        nav_msgs::msg::Odometry odometry;
        odometry.header.stamp = stamp;
        odometry.header.frame_id = world_frame_;
        odometry.child_frame_id = body_frame_;
        odometry.pose.pose.position.x = position.x();
        odometry.pose.pose.position.y = position.y();
        odometry.pose.pose.position.z = position.z();
        odometry.pose.pose.orientation.x = orientation.x();
        odometry.pose.pose.orientation.y = orientation.y();
        odometry.pose.pose.orientation.z = orientation.z();
        odometry.pose.pose.orientation.w = orientation.w();

        const bool velocity_valid = result.velocity.valid &&
            result.velocity.world.allFinite();
        Eigen::Vector3d body_velocity = Eigen::Vector3d::Zero();
        if (velocity_valid) {
            Eigen::Vector3d world_velocity = result.velocity.world;
            if (vertical) {
                world_velocity.z() = vertical->vz;
            }
            body_velocity = orientation.conjugate() * world_velocity;
            if (body_velocity.allFinite()) {
                odometry.twist.twist.linear.x = body_velocity.x();
                odometry.twist.twist.linear.y = body_velocity.y();
                odometry.twist.twist.linear.z = body_velocity.z();
            }
        }
        odom_pub_->publish(odometry);

        if (velocity_valid && body_velocity.allFinite()) {
            geometry_msgs::msg::Vector3Stamped velocity;
            velocity.header.stamp = stamp;
            velocity.header.frame_id = body_frame_;
            velocity.vector.x = body_velocity.x();
            velocity.vector.y = body_velocity.y();
            velocity.vector.z = body_velocity.z();
            velocity_body_pub_->publish(velocity);
        }

        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = world_frame_;
        transform.child_frame_id = body_frame_;
        transform.transform.translation.x = position.x();
        transform.transform.translation.y = position.y();
        transform.transform.translation.z = position.z();
        transform.transform.rotation.x = orientation.x();
        transform.transform.rotation.y = orientation.y();
        transform.transform.rotation.z = orientation.z();
        transform.transform.rotation.w = orientation.w();
        tf_broadcaster_->sendTransform(transform);
    }

    void publish_path_if_due()
    {
        const double now = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch())
                               .count();
        nav_msgs::msg::Path path;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (last_path_publish_ >= 0.0 &&
                now - last_path_publish_ < path_publish_period_) {
                return;
            }
            last_path_publish_ = now;
            path = path_;
        }
        path_pub_->publish(path);
    }

    void on_reset(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request;
        try {
            {
                std::lock_guard<std::mutex> lock(odometry_mutex_);
                odometry_->reset();
            }
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                last_frame_stamp_ = -1.0;
                path_.poses.clear();
                path_.header.stamp = now();
                last_path_publish_ = -1.0;
                reset_epoch_.fetch_add(1);
            }
            {
                std::lock_guard<std::mutex> lock(world_origin_mutex_);
                have_body_world_origin_ = false;
                body_world_origin_.setIdentity();
            }
            {
                std::lock_guard<std::mutex> lock(imu_mutex_);
                imu_buffer_.clear();
                imu_buffer_size_.store(0);
                last_imu_stamp_.store(-1.0);
            }
            imu_cv_.notify_all();
            {
                std::lock_guard<std::mutex> lock(queue_mutex_);
                pending_.reset();
            }
            if (vertical_corrector_) {
                {
                    std::lock_guard<std::mutex> lock(tof_mutex_);
                    tof_buffer_.clear();
                }
                vertical_corrector_->reset();
                {
                    std::lock_guard<std::mutex> lock(vertical_mutex_);
                    vertical_telemetry_ = VerticalTelemetry {};
                }
                tof_frames_.store(0);
            }
            state_.store(State::kNotInitialized);
            reset_count_.fetch_add(1);
            response->success = true;
            response->message = "odometry reset";
            RCLCPP_INFO(get_logger(), "odometry reset requested");
        } catch (const std::exception& error) {
            response->success = false;
            response->message = error.what();
            RCLCPP_ERROR(get_logger(), "odometry reset failed: %s", error.what());
        }
    }

    void publish_status()
    {
        const double now_steady = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch())
                                      .count();
        const double elapsed = now_steady - last_status_time_;
        last_status_time_ = now_steady;
        if (elapsed <= 0.0) {
            return;
        }

        const std::uint64_t input = input_pairs_.load();
        const std::uint64_t processed = processed_frames_.load();
        const std::uint64_t dropped = dropped_frames_.load();
        const std::uint64_t failed = failed_frames_.load();
        const double input_fps = static_cast<double>(input - last_input_count_) / elapsed;
        const double processed_fps =
            static_cast<double>(processed - last_processed_count_) / elapsed;
        last_input_count_ = input;
        last_processed_count_ = processed;

        const State state = state_.load();
        const double last_imu = last_imu_stamp_.load();
        const double imu_age = last_imu >= 0.0 ? now().seconds() - last_imu : -1.0;
        const bool imu_missing = last_imu < 0.0;
        const bool imu_stale = !imu_missing && imu_age > 0.5;
        const bool pose_valid = state == State::kTracking;

        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = "flyrat_odometry";
        status.hardware_id = "flyrat_odometry";
        status.level = diagnostic_level(state);

        // Device and host clocks are only approximately aligned, so a small
        // negative age means "just arrived", not "no data"; only an empty
        // buffer counts as missing.
        if (imu_missing || imu_stale) {
            status.level = std::max<uint8_t>(
                status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
        }
        status.message = state_name(state);
        if (imu_missing) {
            status.message += "; no IMU data";
        } else if (imu_stale) {
            status.message += "; IMU data is stale";
        }

        status.values.push_back(value("state", state_name(state)));
        status.values.push_back(value("pose_valid", pose_valid ? "true" : "false"));
        status.values.push_back(value("input_fps", std::to_string(input_fps)));
        status.values.push_back(value("processed_fps", std::to_string(processed_fps)));
        status.values.push_back(value("input_pairs", std::to_string(input)));
        status.values.push_back(value("processed_frames", std::to_string(processed)));
        status.values.push_back(value("dropped_frames", std::to_string(dropped)));
        status.values.push_back(value("failed_frames", std::to_string(failed)));
        status.values.push_back(value("reset_count", std::to_string(reset_count_.load())));
        status.values.push_back(
            value("imu_buffer_samples", std::to_string(imu_buffer_size_.load())));
        status.values.push_back(value("imu_age_s", std::to_string(imu_age)));
        status.values.push_back(value("last_imu_stamp_s", std::to_string(last_imu)));

        VerticalTelemetry vertical;
        {
            std::lock_guard<std::mutex> lock(vertical_mutex_);
            vertical = vertical_telemetry_;
        }
        status.values.push_back(
            value("velocity_valid", vertical.velocity_valid ? "true" : "false"));
        status.values.push_back(
            value("vertical_valid", vertical.vertical_valid ? "true" : "false"));
        status.values.push_back(
            value("vertical_degraded", vertical.degraded ? "true" : "false"));
        status.values.push_back(
            value("tof_valid", vertical.tof_valid ? "true" : "false"));
        status.values.push_back(
            value("tof_age_s", std::to_string(vertical.tof_age_s)));
        status.values.push_back(
            value("tof_height_m", std::to_string(vertical.tof_height_m)));
        status.values.push_back(
            value("tof_valid_zones", std::to_string(vertical.tof_valid_zones)));
        status.values.push_back(
            value("tof_frames", std::to_string(tof_frames_.load())));
        if (enable_tof_vertical_ && vertical.velocity_valid &&
            !vertical.vertical_valid && vertical.tof_age_s > 2.0) {
            status.level = std::max<uint8_t>(status.level,
                diagnostic_msgs::msg::DiagnosticStatus::WARN);
            status.message += "; vertical ToF is stale";
        }

        status_pub_->publish(status);
    }

    std::string camera_config_path_;
    std::string left_topic_;
    std::string right_topic_;
    std::string imu_topic_;
    std::string mode_;
    std::string world_frame_;
    std::string body_frame_;
    std::string camera_frame_;
    std::string right_camera_frame_;
    // imu.T_body_camera: pose of the left camera in the body frame, used by
    // the imu_link -> camera static TF.
    Eigen::Isometry3d T_body_camera_ { Eigen::Isometry3d::Identity() };
    // Inverse of T_body_camera_: maps body coordinates into camera
    // coordinates and composes T_world_camera into T_world_body.
    Eigen::Isometry3d T_camera_body_ { Eigen::Isometry3d::Identity() };
    // camera.T_left_right: pose of the right camera in the left camera frame.
    Eigen::Isometry3d T_left_right_ { Eigen::Isometry3d::Identity() };
    bool has_right_camera_extrinsic_ = false;
    bool use_imu_ = false;
    // Pure stereo only: body pose of the first tracked frame, used to rebase
    // odometry_map from the camera optical frame to the initial body frame.
    bool have_body_world_origin_ = false;
    Eigen::Isometry3d body_world_origin_ { Eigen::Isometry3d::Identity() };
    std::mutex world_origin_mutex_;
    double sync_slop_ = 0.010;
    double imu_buffer_seconds_ = 1.0;
    double imu_lookahead_ = 0.015;
    double imu_initial_history_ = 0.1;
    int path_max_poses_ = 1000;
    double path_publish_period_ = 0.2;
    double status_period_ = 1.0;
    std::string trajectory_path_;

    std::string tof_topic_;
    bool enable_tof_vertical_ = false;
    double tof_lever_z_ = 0.0;
    double tof_delay_ms_ = 0.0;
    double vertical_kz_ = 0.25;
    double vertical_kv_ = 0.8;
    double acc_walk_scale_ = 100.0;
    double acc_noise_scale_ = 10.0;
    int quality_max_fts_drop_ = 100;
    double zupt_sigma_ = 0.0;
    estimation::TofHeightConfig tof_height_config_;
    std::unique_ptr<estimation::VerticalCorrector> vertical_corrector_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_body_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<flyrat_sensors_interfaces::msg::TofFrame>::SharedPtr tof_sub_;
    message_filters::Subscriber<Image> left_sub_;
    message_filters::Subscriber<Image> right_sub_;
    std::unique_ptr<message_filters::Synchronizer<StereoPolicy>> sync_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    std::unique_ptr<Odometry> odometry_;
    std::mutex odometry_mutex_;

    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    std::optional<PendingFrame> pending_;
    bool stop_ = false;
    std::thread worker_;

    std::mutex imu_mutex_;
    std::condition_variable imu_cv_;
    std::deque<ImuSample> imu_buffer_;
    std::atomic<double> last_imu_stamp_ { -1.0 };
    std::atomic<std::size_t> imu_buffer_size_ { 0 };

    std::mutex state_mutex_;
    double last_frame_stamp_ = -1.0;
    nav_msgs::msg::Path path_;
    double last_path_publish_ = -1.0;
    std::atomic<std::uint64_t> reset_epoch_ { 0 };

    std::atomic<State> state_ { State::kNotInitialized };
    std::atomic<std::uint64_t> input_pairs_ { 0 };
    std::atomic<std::uint64_t> processed_frames_ { 0 };
    std::atomic<std::uint64_t> dropped_frames_ { 0 };
    std::atomic<std::uint64_t> failed_frames_ { 0 };
    std::atomic<std::uint64_t> reset_count_ { 0 };
    std::atomic<std::uint64_t> tof_frames_ { 0 };

    std::mutex tof_mutex_;
    std::deque<TofSample> tof_buffer_;
    std::mutex vertical_mutex_;
    VerticalTelemetry vertical_telemetry_;

    double last_status_time_ = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch())
                                   .count();
    std::uint64_t last_input_count_ = 0;
    std::uint64_t last_processed_count_ = 0;
};

} // namespace flyrat::odometry

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<flyrat::odometry::OdometryNode>();
        rclcpp::spin(node);
        node.reset();
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("odometry_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
