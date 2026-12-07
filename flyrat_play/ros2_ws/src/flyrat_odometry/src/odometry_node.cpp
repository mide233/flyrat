// SPDX-License-Identifier: MIT
//
// Host-side OpenVINS mono-inertial + downward ToF odometry node.
//
// Subscribes to downward mono images (/flyrat/sensors/mono/image_raw),
// IMU (/flyrat/sensors/imu), and downward ToF (/flyrat/sensors/tof_0), runs
// flyrat::odometry::Odometry (OpenVINS + tightly-coupled ToF EKF height update)
// plus the 1-D VerticalKalmanFilter, and publishes ROS 2 odometry, path, TF,
// body velocity, and diagnostics.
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
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "flyrat/estimation/tof_height.hpp"
#include "flyrat/estimation/vertical_kalman.hpp"
#include "flyrat/hardware/tof.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "flyrat_sensors_interfaces/msg/tof_frame.hpp"

namespace flyrat::odometry {

namespace {

using Image = sensor_msgs::msg::Image;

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

diagnostic_msgs::msg::KeyValue kv(const std::string& key, const std::string& text)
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
        image_topic_ = declare_parameter<std::string>(
            "image_topic", "/flyrat/sensors/mono/image_raw");
        imu_topic_ = declare_parameter<std::string>("imu_topic", "/flyrat/sensors/imu");
        world_frame_ = declare_parameter<std::string>("world_frame", "odom");
        body_frame_ = declare_parameter<std::string>("body_frame", "imu_link");
        camera_frame_ = declare_parameter<std::string>(
            "camera_frame", "camera_optical_frame");
        tof_frame_ = declare_parameter<std::string>("tof_frame", "tof_optical_frame");
        imu_buffer_seconds_ = declare_parameter<double>("imu_buffer_seconds", 1.0);
        imu_lookahead_ = declare_parameter<double>("imu_lookahead", 0.015);
        imu_initial_history_ = declare_parameter<double>("imu_initial_history", 0.1);
        path_max_poses_ = declare_parameter<int>("path_max_poses", 1000);
        path_publish_period_ = declare_parameter<double>("path_publish_period", 0.2);
        status_period_ = declare_parameter<double>("status_period", 1.0);
        trajectory_path_ = declare_parameter<std::string>("trajectory_path", "");
        tof_topic_ = declare_parameter<std::string>("tof_topic", "/flyrat/sensors/tof_0");
        enable_tof_vertical_ = declare_parameter<bool>("enable_tof_vertical", true);
        tof_lever_z_ = declare_parameter<double>("tof_lever_z", -0.02);
        tof_delay_ms_ = declare_parameter<double>("tof_delay_ms", 0.0);
        vertical_accel_noise_ = declare_parameter<double>("vertical_accel_noise", 1.5);
        vertical_tof_sigma_ = declare_parameter<double>("vertical_tof_sigma", 0.02);
        num_pts_ = declare_parameter<int>("num_pts", 150);
        max_clones_ = declare_parameter<int>("max_clones", 11);
        max_slam_ = declare_parameter<int>("max_slam", 25);
        use_zupt_ = declare_parameter<bool>("use_zupt", true);
        tof_ekf_sigma_ = declare_parameter<double>("tof_ekf_sigma", 0.04);

        if (camera_config_path_.empty()) {
            throw std::runtime_error("camera_config_path is required");
        }
        if (body_frame_.empty() || camera_frame_.empty() || body_frame_ == camera_frame_) {
            throw std::runtime_error("body_frame and camera_frame must be distinct");
        }
        load_extrinsics();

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

        image_sub_ = create_subscription<Image>(
            image_topic_, rclcpp::SensorDataQoS().keep_last(2),
            std::bind(&OdometryNode::on_image, this, std::placeholders::_1));
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, rclcpp::SensorDataQoS(),
            std::bind(&OdometryNode::on_imu, this, std::placeholders::_1));

        if (enable_tof_vertical_) {
            tof_height_config_.lever_arm_z = tof_lever_z_;
            estimation::VerticalKalmanConfig vcfg;
            vcfg.accel_noise = vertical_accel_noise_;
            vcfg.measurement_sigma_m = vertical_tof_sigma_;
            vertical_filter_ = std::make_unique<estimation::VerticalKalmanFilter>(vcfg);
            tof_sub_ = create_subscription<flyrat_sensors_interfaces::msg::TofFrame>(
                tof_topic_, rclcpp::SensorDataQoS().keep_last(5),
                std::bind(&OdometryNode::on_tof, this, std::placeholders::_1));
        }

        Options options;
        options.mode = Mode::kImuMono;
        options.camera_config_path = camera_config_path_;
        options.tuning.num_pts = num_pts_;
        options.tuning.max_clones = max_clones_;
        options.tuning.max_slam_features = max_slam_;
        options.tuning.use_zupt = use_zupt_;
        options.tuning.enable_tof_fusion = enable_tof_vertical_;
        options.tuning.tof_sigma_m = tof_ekf_sigma_;
        RCLCPP_INFO(get_logger(), "loading OpenVINS mono+ToF calibration %s",
            camera_config_path_.c_str());
        odometry_ = std::make_unique<Odometry>(options);

        worker_ = std::thread(&OdometryNode::worker_loop, this);
        status_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(status_period_ * 1000.0)),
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
                if (!trajectory_path_.empty()) {
                    odometry_->saveTrajectory(trajectory_path_);
                    RCLCPP_INFO(get_logger(), "saved trajectory to %s",
                        trajectory_path_.c_str());
                }
            } catch (const std::exception& error) {
                RCLCPP_ERROR(get_logger(), "odometry shutdown failed: %s", error.what());
            }
        }
    }

private:
    struct PendingFrame {
        cv::Mat image;
        rclcpp::Time stamp;
        double stamp_s = 0.0;
    };

    struct TofSample {
        hardware::TofFrame frame;
        double stamp_s = 0.0;
    };

    void load_extrinsics()
    {
        cv::FileStorage config(camera_config_path_, cv::FileStorage::READ);
        if (!config.isOpened()) {
            throw std::runtime_error("cannot open calibration: " + camera_config_path_);
        }
        const auto read_iso = [&](const cv::FileNode& node, const char* name) {
            cv::Mat m;
            node >> m;
            if (node.empty() || m.rows != 4 || m.cols != 4) {
                throw std::runtime_error(std::string(name) + " must be 4x4");
            }
            cv::Mat m64;
            m.convertTo(m64, CV_64F);
            Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    T.linear()(r, c) = m64.at<double>(r, c);
                }
                T.translation()(r) = m64.at<double>(r, 3);
            }
            return T;
        };
        T_body_camera_ = read_iso(config["imu"]["T_body_camera"], "imu.T_body_camera");
        if (!config["tof"].empty() && !config["tof"]["T_body_tof"].empty()) {
            T_body_tof_ = read_iso(config["tof"]["T_body_tof"], "tof.T_body_tof");
            has_tof_extrinsic_ = true;
        }
    }

    void publish_static_extrinsics()
    {
        const auto make_tf = [&](const std::string& parent, const std::string& child,
                                 const Eigen::Isometry3d& pose) {
            const Eigen::Quaterniond q(pose.linear());
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = now();
            t.header.frame_id = parent;
            t.child_frame_id = child;
            t.transform.translation.x = pose.translation().x();
            t.transform.translation.y = pose.translation().y();
            t.transform.translation.z = pose.translation().z();
            t.transform.rotation.x = q.x();
            t.transform.rotation.y = q.y();
            t.transform.rotation.z = q.z();
            t.transform.rotation.w = q.w();
            return t;
        };
        std::vector<geometry_msgs::msg::TransformStamped> tfs;
        tfs.push_back(make_tf(body_frame_, camera_frame_, T_body_camera_));
        if (has_tof_extrinsic_ && !tof_frame_.empty()) {
            tfs.push_back(make_tf(body_frame_, tof_frame_, T_body_tof_));
        }
        static_tf_broadcaster_->sendTransform(tfs);
    }

    void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr& msg)
    {
        const double timestamp = rclcpp::Time(msg->header.stamp).seconds();
        if (!std::isfinite(timestamp)) {
            return;
        }
        ImuSample s;
        s.timestamp = timestamp;
        s.accel = Eigen::Vector3d(
            msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
        s.gyro = Eigen::Vector3d(
            msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            imu_buffer_.push_back(s);
            const double cutoff = timestamp - imu_buffer_seconds_;
            while (!imu_buffer_.empty() && imu_buffer_.front().timestamp < cutoff) {
                imu_buffer_.pop_front();
            }
        }
        imu_cv_.notify_all();
    }

    void on_tof(const flyrat_sensors_interfaces::msg::TofFrame::ConstSharedPtr& msg)
    {
        if (msg->sensor_id != 0) {
            return;
        }
        const double timestamp =
            rclcpp::Time(msg->header.stamp).seconds() - tof_delay_ms_ / 1000.0;
        if (!std::isfinite(timestamp)) {
            return;
        }
        TofSample s;
        s.stamp_s = timestamp;
        s.frame.sensor = msg->sensor_id;
        s.frame.resolution = msg->resolution;
        s.frame.silicon_temp_degc = msg->temperature_c;
        for (std::size_t i = 0; i < msg->zones.size(); ++i) {
            s.frame.zones[i].distance_mm = msg->zones[i].distance_mm;
            s.frame.zones[i].target_status = msg->zones[i].target_status;
            s.frame.zones[i].nb_target = msg->zones[i].nb_target;
        }
        {
            std::lock_guard<std::mutex> lock(tof_mutex_);
            tof_buffer_.push_back(s);
            while (tof_buffer_.size() > 128) {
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
        if (tof_buffer_.back().stamp_s - stamp_s <= 0.05) {
            return tof_buffer_.back();
        }
        return std::nullopt;
    }

    void on_image(const Image::ConstSharedPtr& msg)
    {
        if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) {
            return;
        }
        cv::Mat gray = to_gray(*msg);
        if (gray.empty()) {
            return;
        }
        PendingFrame frame;
        frame.image = std::move(gray);
        frame.stamp = rclcpp::Time(msg->header.stamp);
        frame.stamp_s = frame.stamp.seconds();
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
        double previous_stamp = -1.0;
        std::uint64_t epoch = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            previous_stamp = last_frame_stamp_;
            epoch = reset_epoch_.load();
        }
        if (previous_stamp >= 0.0 && frame.stamp_s <= previous_stamp) {
            return;
        }

        std::vector<ImuSample> imu;
        {
            std::unique_lock<std::mutex> lock(imu_mutex_);
            if (!imu_buffer_.empty() && imu_buffer_.back().timestamp > frame.stamp_s - 0.5) {
                imu_cv_.wait_for(lock, std::chrono::duration<double>(imu_lookahead_ + 0.05),
                    [&] {
                        return !imu_buffer_.empty()
                            && imu_buffer_.back().timestamp >= frame.stamp_s + imu_lookahead_;
                    });
            }
            const double begin = previous_stamp >= 0.0
                ? previous_stamp
                : frame.stamp_s - imu_initial_history_;
            const double end = frame.stamp_s + imu_lookahead_;
            for (const ImuSample& s : imu_buffer_) {
                if (s.timestamp > begin && s.timestamp <= end) {
                    imu.push_back(s);
                }
            }
        }
        if (imu.empty()) {
            return;
        }

        const auto tof_sample = enable_tof_vertical_ ? latest_tof(frame.stamp_s) : std::nullopt;
        TofDepthHint tof_hint;
        if (tof_sample && std::abs(frame.stamp_s - tof_sample->stamp_s) <= 0.15) {
            const auto pre_h = estimation::extract_downward_height(
                tof_sample->frame,
                have_attitude_ ? last_attitude_ : Eigen::Quaterniond::Identity(),
                tof_sample->stamp_s, tof_height_config_);
            if (pre_h.valid) {
                tof_hint.valid = true;
                tof_hint.height_m = pre_h.height_m;
                tof_hint.sigma_m = tof_ekf_sigma_;
                tof_hint.timestamp = pre_h.stamp_s;
            }
        }

        Result result;
        try {
            const ImageView view { frame.image.cols, frame.image.rows,
                static_cast<int>(frame.image.step), frame.image.data };
            std::lock_guard<std::mutex> lock(odometry_mutex_);
            result = odometry_->track(view, frame.stamp_s, imu,
                tof_hint.valid ? &tof_hint : nullptr);
        } catch (const std::exception& error) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                "odometry tracking failed: %s", error.what());
            return;
        }

        if (reset_epoch_.load() != epoch) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_frame_stamp_ = frame.stamp_s;
        }
        state_.store(result.state);
        processed_frames_.fetch_add(1);

        if (!result.pose.valid) {
            return;
        }

        Eigen::Vector3d position = result.pose.position;
        Eigen::Quaterniond orientation = result.pose.orientation.normalized();
        last_attitude_ = orientation;
        have_attitude_ = true;

        Eigen::Vector3d world_vel = result.velocity.world;
        if (enable_tof_vertical_ && vertical_filter_) {
            estimation::TofHeightSample h;
            bool is_new = false;
            if (tof_sample) {
                h = estimation::extract_downward_height(
                    tof_sample->frame, orientation, tof_sample->stamp_s, tof_height_config_);
                if (!have_tof_stamp_ || tof_sample->stamp_s > last_tof_stamp_s_) {
                    is_new = true;
                    have_tof_stamp_ = true;
                    last_tof_stamp_s_ = tof_sample->stamp_s;
                }
            }
            estimation::VerticalKalmanInput vin;
            vin.stamp_s = frame.stamp_s;
            vin.vio_z = position.z();
            vin.vio_valid = result.velocity.valid;
            vin.tof = h;
            vin.new_measurement = is_new;
            const auto vout = vertical_filter_->update(vin);
            if (vout.vertical_valid) {
                position.z() = vout.z;
                world_vel.z() = vout.vz;
            }
        }

        publish_pose(frame.stamp, position, orientation, world_vel, result.velocity.valid);
    }

    void publish_pose(const rclcpp::Time& stamp, const Eigen::Vector3d& pos,
        const Eigen::Quaterniond& q, const Eigen::Vector3d& world_vel, bool vel_valid)
    {
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = world_frame_;
        odom.child_frame_id = body_frame_;
        odom.pose.pose.position.x = pos.x();
        odom.pose.pose.position.y = pos.y();
        odom.pose.pose.position.z = pos.z();
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        if (vel_valid) {
            const Eigen::Vector3d body_vel = q.inverse() * world_vel;
            odom.twist.twist.linear.x = body_vel.x();
            odom.twist.twist.linear.y = body_vel.y();
            odom.twist.twist.linear.z = body_vel.z();

            geometry_msgs::msg::Vector3Stamped vb;
            vb.header = odom.header;
            vb.vector.x = body_vel.x();
            vb.vector.y = body_vel.y();
            vb.vector.z = body_vel.z();
            velocity_body_pub_->publish(vb);
        }
        odom_pub_->publish(odom);

        geometry_msgs::msg::TransformStamped tf;
        tf.header = odom.header;
        tf.child_frame_id = body_frame_;
        tf.transform.translation.x = pos.x();
        tf.transform.translation.y = pos.y();
        tf.transform.translation.z = pos.z();
        tf.transform.rotation = odom.pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf);

        geometry_msgs::msg::PoseStamped ps;
        ps.header = odom.header;
        ps.pose = odom.pose.pose;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            path_.poses.push_back(std::move(ps));
            while (static_cast<int>(path_.poses.size()) > path_max_poses_) {
                path_.poses.erase(path_.poses.begin());
            }
            path_.header = odom.header;
            const double now_s = std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            if (now_s - last_path_publish_ >= path_publish_period_) {
                path_pub_->publish(path_);
                last_path_publish_ = now_s;
            }
        }
    }

    void on_reset(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        reset_epoch_.fetch_add(1);
        {
            std::lock_guard<std::mutex> lock(odometry_mutex_);
            if (odometry_) {
                odometry_->reset();
            }
        }
        if (vertical_filter_) {
            vertical_filter_->reset();
            have_tof_stamp_ = false;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_frame_stamp_ = -1.0;
            path_.poses.clear();
        }
        have_attitude_ = false;
        response->success = true;
        response->message = "odometry reset";
    }

    void publish_status()
    {
        const State st = state_.load();
        diagnostic_msgs::msg::DiagnosticStatus msg;
        msg.name = "flyrat_odometry";
        msg.level = diagnostic_level(st);
        msg.message = state_name(st);
        msg.values.push_back(kv("processed_frames", std::to_string(processed_frames_.load())));
        msg.values.push_back(kv("dropped_frames", std::to_string(dropped_frames_.load())));
        msg.values.push_back(kv("tof_frames", std::to_string(tof_frames_.load())));
        status_pub_->publish(msg);
    }

    std::string camera_config_path_;
    std::string image_topic_;
    std::string imu_topic_;
    std::string world_frame_;
    std::string body_frame_;
    std::string camera_frame_;
    std::string tof_frame_;
    double imu_buffer_seconds_ = 1.0;
    double imu_lookahead_ = 0.015;
    double imu_initial_history_ = 0.1;
    int path_max_poses_ = 1000;
    double path_publish_period_ = 0.2;
    double status_period_ = 1.0;
    std::string trajectory_path_;
    std::string tof_topic_;
    bool enable_tof_vertical_ = true;
    double tof_lever_z_ = -0.02;
    double tof_delay_ms_ = 0.0;
    double vertical_accel_noise_ = 1.5;
    double vertical_tof_sigma_ = 0.02;
    int num_pts_ = 150;
    int max_clones_ = 11;
    int max_slam_ = 25;
    bool use_zupt_ = true;
    double tof_ekf_sigma_ = 0.04;

    Eigen::Isometry3d T_body_camera_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_body_tof_ = Eigen::Isometry3d::Identity();
    bool has_tof_extrinsic_ = false;

    std::mutex odometry_mutex_;
    std::unique_ptr<Odometry> odometry_;
    estimation::TofHeightConfig tof_height_config_;
    std::unique_ptr<estimation::VerticalKalmanFilter> vertical_filter_;
    bool have_tof_stamp_ = false;
    double last_tof_stamp_s_ = 0.0;
    Eigen::Quaterniond last_attitude_ = Eigen::Quaterniond::Identity();
    bool have_attitude_ = false;

    rclcpp::Subscription<Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<flyrat_sensors_interfaces::msg::TofFrame>::SharedPtr tof_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_body_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    std::mutex imu_mutex_;
    std::condition_variable imu_cv_;
    std::deque<ImuSample> imu_buffer_;

    std::mutex tof_mutex_;
    std::deque<TofSample> tof_buffer_;

    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    std::optional<PendingFrame> pending_;
    bool stop_ = false;
    std::thread worker_;

    std::mutex state_mutex_;
    double last_frame_stamp_ = -1.0;
    double last_path_publish_ = 0.0;
    nav_msgs::msg::Path path_;
    std::atomic<std::uint64_t> reset_epoch_ { 0 };
    std::atomic<State> state_ { State::kNotInitialized };
    std::atomic<std::uint64_t> processed_frames_ { 0 };
    std::atomic<std::uint64_t> dropped_frames_ { 0 };
    std::atomic<std::uint64_t> tof_frames_ { 0 };
};

} // namespace flyrat::odometry

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<flyrat::odometry::OdometryNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("odometry_node"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
