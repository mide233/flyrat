// SPDX-License-Identifier: MIT
//
// Host-side bridge for the on-vehicle SLAM runtime.
//
// flyrat_pilot runs SchurVINS on the vehicle and streams body poses over TCP
// (usually through `adb forward tcp:5001 tcp:5001`). This node turns that
// stream into the same ROS 2 interface that the host-side odometry node uses,
// so Foxglove layouts keep working when SLAM moves onto the vehicle.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <flyrat_sensors_interfaces/msg/tof_frame.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "flyrat/sensors/protocol.hpp"

namespace {

using namespace std::chrono_literals;

struct Calibration {
    cv::Matx44d T_body_camera = cv::Matx44d::eye();
    cv::Matx44d T_left_right = cv::Matx44d::eye();
};

cv::Matx44d readMatrix(const cv::FileNode& node, const char* name)
{
    cv::Mat matrix;
    node >> matrix;
    if (matrix.rows != 4 || matrix.cols != 4) {
        throw std::runtime_error(std::string(name) + " must be a 4x4 matrix");
    }
    cv::Matx44d result;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            result(row, col) = matrix.at<double>(row, col);
        }
    }
    return result;
}

Calibration loadCalibration(const std::string& path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("cannot open camera calibration: " + path);
    }
    Calibration calibration;
    calibration.T_body_camera = readMatrix(
        fs["imu"]["T_body_camera"], "imu.T_body_camera");
    calibration.T_left_right = readMatrix(
        fs["camera"]["T_left_right"], "camera.T_left_right");
    return calibration;
}

geometry_msgs::msg::Transform matrixToTransform(const cv::Matx44d& matrix)
{
    tf2::Matrix3x3 rotation(
        matrix(0, 0), matrix(0, 1), matrix(0, 2),
        matrix(1, 0), matrix(1, 1), matrix(1, 2),
        matrix(2, 0), matrix(2, 1), matrix(2, 2));
    tf2::Quaternion quaternion;
    rotation.getRotation(quaternion);
    quaternion.normalize();

    geometry_msgs::msg::Transform transform;
    transform.translation.x = matrix(0, 3);
    transform.translation.y = matrix(1, 3);
    transform.translation.z = matrix(2, 3);
    transform.rotation.x = quaternion.x();
    transform.rotation.y = quaternion.y();
    transform.rotation.z = quaternion.z();
    transform.rotation.w = quaternion.w();
    return transform;
}

std::string stateName(std::uint8_t state)
{
    switch (state) {
    case 0:
        return "not_initialized";
    case 1:
        return "tracking";
    case 2:
        return "recently_lost";
    case 3:
        return "lost";
    default:
        return "unknown";
    }
}

bool recvAll(int fd, std::uint8_t* data, std::size_t size, std::atomic<bool>& stop)
{
    std::size_t offset = 0;
    while (offset < size && !stop) {
        pollfd pfd {};
        pfd.fd = fd;
        pfd.events = POLLIN;
        const int ready = ::poll(&pfd, 1, 500);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (ready == 0) {
            continue;
        }
        if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            return false;
        }
        const ssize_t received = ::recv(fd, data + offset, size - offset, 0);
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (received == 0) {
            return false;
        }
        offset += static_cast<std::size_t>(received);
    }
    return offset == size;
}

} // namespace

namespace flyrat::pilot_bridge {

class PilotBridgeNode : public rclcpp::Node {
public:
    PilotBridgeNode()
        : Node("pilot_bridge_node")
    {
        host_ = declare_parameter<std::string>("host", "127.0.0.1");
        port_ = declare_parameter<int>("port", 5001);
        reconnect_ms_ = declare_parameter<int>("reconnect_ms", 1000);
        world_frame_ = declare_parameter<std::string>("world_frame", "odometry_map");
        body_frame_ = declare_parameter<std::string>("body_frame", "imu_link");
        camera_frame_ = declare_parameter<std::string>(
            "camera_frame", "camera_left_optical_frame");
        right_camera_frame_ = declare_parameter<std::string>(
            "right_camera_frame", "camera_right_optical_frame");
        const std::string camera_config_path = declare_parameter<std::string>(
            "camera_config_path", "");
        path_max_poses_ = declare_parameter<int>("path_max_poses", 2000);
        publish_tf_ = declare_parameter<bool>("publish_tf", true);
        status_period_s_ = declare_parameter<double>("status_period", 1.0);
        stamp_source_ = declare_parameter<std::string>("stamp_source", "device");
        time_offset_s_ = declare_parameter<double>("time_offset", 0.0);
        imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", body_frame_);
        tof_frame_prefix_ = declare_parameter<std::string>("tof_frame_prefix", "tof_");
        acc_lsb_per_g_ = declare_parameter<double>("acc_lsb_per_g", 2048.0);
        gyro_lsb_per_dps_ = declare_parameter<double>("gyro_lsb_per_dps", 16.4);
        if (port_ <= 0 || port_ > 65535 || reconnect_ms_ <= 0
            || path_max_poses_ <= 0) {
            throw std::runtime_error("invalid bridge parameters");
        }
        if (acc_lsb_per_g_ <= 0.0 || gyro_lsb_per_dps_ <= 0.0) {
            throw std::runtime_error("IMU scale parameters must be positive");
        }
        if (stamp_source_ != "device" && stamp_source_ != "host") {
            throw std::runtime_error("stamp_source must be 'device' or 'host'");
        }

        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            "/flyrat/odometry/odometry", 10);
        path_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/flyrat/odometry/path", rclcpp::QoS(1).transient_local());
        velocity_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/flyrat/velocity", 10);
        velocity_body_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/flyrat/velocity_body", 10);
        status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
            "/flyrat/odometry/status", 10);
        // Reliable QoS: ros2 topic hz/echo and the Foxglove bridge subscribe
        // reliable by default, and a best-effort publisher is invisible to
        // them even though the data is flowing.
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
            "/flyrat/sensors/imu", rclcpp::QoS(10));
        for (std::size_t i = 0; i < tof_pubs_.size(); ++i) {
            tof_pubs_[i]
                = create_publisher<flyrat_sensors_interfaces::msg::TofFrame>(
                    "/flyrat/sensors/" + tof_frame_prefix_ + std::to_string(i),
                    rclcpp::QoS(10));
        }

        if (publish_tf_) {
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            static_broadcaster_
                = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
            if (!camera_config_path.empty()) {
                const Calibration calibration = loadCalibration(camera_config_path);
                publishStaticTransforms(calibration);
            } else {
                RCLCPP_WARN(get_logger(),
                    "camera_config_path is empty; camera static TF is not published");
            }
        }

        reader_thread_ = std::thread([this] { readerLoop(); });
        status_timer_ = create_wall_timer(
            std::chrono::duration<double>(status_period_s_), [this] { publishStatus(); });
    }

    ~PilotBridgeNode() override
    {
        stop_ = true;
        if (reader_thread_.joinable()) {
            reader_thread_.join();
        }
    }

private:
    struct PosePacket {
        sensors::PosePayload pose;
        std::int64_t stamp_ns = 0;
        std::uint64_t sequence = 0;
    };

    void publishStaticTransforms(const Calibration& calibration)
    {
        const auto stamp = now();
        std::vector<geometry_msgs::msg::TransformStamped> transforms;

        geometry_msgs::msg::TransformStamped camera;
        camera.header.stamp = stamp;
        camera.header.frame_id = body_frame_;
        camera.child_frame_id = camera_frame_;
        camera.transform = matrixToTransform(calibration.T_body_camera);
        transforms.push_back(camera);

        geometry_msgs::msg::TransformStamped right;
        right.header.stamp = stamp;
        right.header.frame_id = camera_frame_;
        right.child_frame_id = right_camera_frame_;
        right.transform = matrixToTransform(calibration.T_left_right);
        transforms.push_back(right);

        static_broadcaster_->sendTransform(transforms);
    }

    void readerLoop()
    {
        while (!stop_) {
            const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
            if (fd < 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_ms_));
                continue;
            }
            int one = 1;
            (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

            sockaddr_in address {};
            address.sin_family = AF_INET;
            address.sin_port = htons(static_cast<std::uint16_t>(port_));
            if (::inet_pton(AF_INET, host_.c_str(), &address.sin_addr) != 1
                || ::connect(fd, reinterpret_cast<sockaddr*>(&address),
                       sizeof(address)) < 0) {
                ::close(fd);
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                    "waiting for flyrat_pilot pose stream on %s:%d",
                    host_.c_str(), port_);
                std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_ms_));
                continue;
            }
            connected_ = true;
            RCLCPP_INFO(get_logger(), "connected to flyrat_pilot pose stream on %s:%d",
                host_.c_str(), port_);

            bool healthy = true;
            while (!stop_ && healthy) {
                std::uint8_t header_bytes[sensors::kHeaderSize];
                if (!recvAll(fd, header_bytes, sizeof(header_bytes), stop_)) {
                    break;
                }
                sensors::Header header;
                if (!sensors::decode_header(header_bytes, sizeof(header_bytes), header)) {
                    RCLCPP_WARN(get_logger(), "invalid pose stream header");
                    break;
                }
                std::vector<std::uint8_t> payload(header.payload_size);
                if (!payload.empty()
                    && !recvAll(fd, payload.data(), payload.size(), stop_)) {
                    break;
                }
                if (header.type == sensors::MessageType::kPose) {
                    PosePacket packet;
                    if (!sensors::decode_pose(
                            payload.data(), payload.size(), packet.pose)) {
                        RCLCPP_WARN(get_logger(), "malformed pose payload");
                        continue;
                    }
                    packet.stamp_ns = header.device_time_ns;
                    packet.sequence = header.sequence;
                    {
                        std::lock_guard<std::mutex> lock(mutex_);
                        latest_ = packet;
                        ++received_;
                    }
                    publishPose(packet);
                } else if (header.type == sensors::MessageType::kImu) {
                    sensors::ImuPayload imu;
                    if (!sensors::decode_imu(
                            payload.data(), payload.size(), imu)) {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                            "malformed IMU payload");
                        continue;
                    }
                    publishImu(imu, header.device_time_ns);
                } else if (header.type == sensors::MessageType::kTof) {
                    sensors::TofPayload tof;
                    if (!sensors::decode_tof(
                            payload.data(), payload.size(), tof)) {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                            "malformed ToF payload");
                        continue;
                    }
                    publishTof(tof, header.device_time_ns);
                }
            }

            connected_ = false;
            ::close(fd);
            if (!stop_) {
                RCLCPP_WARN(get_logger(), "pose stream disconnected; reconnecting");
                std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_ms_));
            }
        }
    }

    rclcpp::Time sensorStamp(std::int64_t stamp_ns) const
    {
        if (stamp_source_ == "host" || stamp_ns <= 0) {
            return now();
        }
        return rclcpp::Time(stamp_ns + std::llround(time_offset_s_ * 1e9));
    }

    void publishImu(const sensors::ImuPayload& raw, std::int64_t stamp_ns)
    {
        sensor_msgs::msg::Imu msg;
        msg.header.stamp = sensorStamp(stamp_ns);
        msg.header.frame_id = imu_frame_id_;
        constexpr double kGravity = 9.80665;
        const double acc_scale = kGravity / acc_lsb_per_g_;
        const double gyro_scale
            = (3.14159265358979323846 / 180.0) / gyro_lsb_per_dps_;
        msg.linear_acceleration.x = static_cast<double>(raw.acc[0]) * acc_scale;
        msg.linear_acceleration.y = static_cast<double>(raw.acc[1]) * acc_scale;
        msg.linear_acceleration.z = static_cast<double>(raw.acc[2]) * acc_scale;
        msg.angular_velocity.x = static_cast<double>(raw.gyro[0]) * gyro_scale;
        msg.angular_velocity.y = static_cast<double>(raw.gyro[1]) * gyro_scale;
        msg.angular_velocity.z = static_cast<double>(raw.gyro[2]) * gyro_scale;
        msg.orientation_covariance[0] = -1.0;
        imu_pub_->publish(msg);
        ++received_imu_;
    }

    void publishTof(const sensors::TofPayload& wire, std::int64_t stamp_ns)
    {
        if (wire.sensor_id >= tof_pubs_.size()) {
            return;
        }
        flyrat_sensors_interfaces::msg::TofFrame msg;
        msg.header.stamp = sensorStamp(stamp_ns);
        msg.header.frame_id = tof_frame_prefix_ + std::to_string(wire.sensor_id);
        msg.sensor_id = wire.sensor_id;
        msg.resolution = wire.resolution;
        msg.temperature_c = wire.temperature_c;
        const int zones = std::min<int>(wire.resolution, 8);
        for (int i = 0; i < zones * zones; ++i) {
            auto& zone = msg.zones[static_cast<std::size_t>(i)];
            zone.distance_mm = wire.zones[static_cast<std::size_t>(i)].distance_mm;
            zone.target_status
                = wire.zones[static_cast<std::size_t>(i)].target_status;
            zone.nb_target = wire.zones[static_cast<std::size_t>(i)].nb_target;
            zone.valid = zone.target_status == 5 || zone.target_status == 9;
        }
        tof_pubs_[wire.sensor_id]->publish(msg);
        ++received_tof_;
    }

    void publishPose(const PosePacket& packet)
    {
        if (packet.sequence == last_sequence_) {
            return;
        }
        last_sequence_ = packet.sequence;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_pose_time_ = std::chrono::steady_clock::now();
            last_state_ = packet.pose.state;
        }

        if (!packet.pose.valid) {
            return;
        }

        rclcpp::Time stamp;
        if (stamp_source_ == "host") {
            stamp = now();
        } else if (packet.stamp_ns > 0) {
            const std::int64_t offset_ns
                = static_cast<std::int64_t>(std::llround(time_offset_s_ * 1e9));
            stamp = rclcpp::Time(packet.stamp_ns + offset_ns);
        } else {
            stamp = now();
        }

        nav_msgs::msg::Odometry odometry;
        odometry.header.stamp = stamp;
        odometry.header.frame_id = world_frame_;
        odometry.child_frame_id = body_frame_;
        odometry.pose.pose.position.x = packet.pose.position[0];
        odometry.pose.pose.position.y = packet.pose.position[1];
        odometry.pose.pose.position.z = packet.pose.position[2];
        odometry.pose.pose.orientation.x = packet.pose.orientation[0];
        odometry.pose.pose.orientation.y = packet.pose.orientation[1];
        odometry.pose.pose.orientation.z = packet.pose.orientation[2];
        odometry.pose.pose.orientation.w = packet.pose.orientation[3];

        if (packet.pose.velocity_valid) {
            const tf2::Quaternion orientation(packet.pose.orientation[0],
                packet.pose.orientation[1], packet.pose.orientation[2],
                packet.pose.orientation[3]);
            const tf2::Vector3 world_velocity(packet.pose.velocity[0],
                packet.pose.velocity[1], packet.pose.velocity[2]);
            const tf2::Vector3 body_velocity
                = tf2::quatRotate(orientation.inverse(), world_velocity);
            odometry.twist.twist.linear.x = body_velocity.x();
            odometry.twist.twist.linear.y = body_velocity.y();
            odometry.twist.twist.linear.z = body_velocity.z();

            geometry_msgs::msg::Vector3Stamped velocity;
            velocity.header = odometry.header;
            velocity.vector.x = world_velocity.x();
            velocity.vector.y = world_velocity.y();
            velocity.vector.z = world_velocity.z();
            velocity_pub_->publish(velocity);

            geometry_msgs::msg::Vector3Stamped body;
            body.header = odometry.header;
            body.vector.x = body_velocity.x();
            body.vector.y = body_velocity.y();
            body.vector.z = body_velocity.z();
            velocity_body_pub_->publish(body);
        }

        odom_pub_->publish(odometry);

        geometry_msgs::msg::PoseStamped pose;
        pose.header = odometry.header;
        pose.pose = odometry.pose.pose;
        path_.poses.push_back(pose);
        while (static_cast<int>(path_.poses.size()) > path_max_poses_) {
            path_.poses.erase(path_.poses.begin());
        }
        path_.header = odometry.header;
        path_pub_->publish(path_);

        if (publish_tf_ && tf_broadcaster_) {
            geometry_msgs::msg::TransformStamped transform;
            transform.header = odometry.header;
            transform.child_frame_id = body_frame_;
            transform.transform.translation.x = odometry.pose.pose.position.x;
            transform.transform.translation.y = odometry.pose.pose.position.y;
            transform.transform.translation.z = odometry.pose.pose.position.z;
            transform.transform.rotation = odometry.pose.pose.orientation;
            tf_broadcaster_->sendTransform(transform);
        }

        ++published_;
    }

    void publishStatus()
    {
        std::uint8_t last_state = 0;
        std::chrono::steady_clock::time_point last_pose_time;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_state = last_state_;
            last_pose_time = last_pose_time_;
        }

        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name = "flyrat_pilot/slam";
        status.hardware_id = "taishanpi";
        if (!connected_) {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            status.message = "pose stream disconnected";
        } else if (last_state != 1) {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
            status.message = "tracking state: " + stateName(last_state);
        } else {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
            status.message = "tracking";
        }

        diagnostic_msgs::msg::KeyValue state;
        state.key = "state";
        state.value = stateName(last_state);
        status.values.push_back(state);

        diagnostic_msgs::msg::KeyValue connected;
        connected.key = "connected";
        connected.value = connected_ ? "true" : "false";
        status.values.push_back(connected);

        diagnostic_msgs::msg::KeyValue received;
        received.key = "received_poses";
        received.value = std::to_string(received_);
        status.values.push_back(received);

        diagnostic_msgs::msg::KeyValue published;
        published.key = "published_poses";
        published.value = std::to_string(published_);
        status.values.push_back(published);

        diagnostic_msgs::msg::KeyValue imu;
        imu.key = "received_imu";
        imu.value = std::to_string(received_imu_);
        status.values.push_back(imu);

        diagnostic_msgs::msg::KeyValue tof;
        tof.key = "received_tof";
        tof.value = std::to_string(received_tof_);
        status.values.push_back(tof);

        diagnostic_msgs::msg::KeyValue age;
        age.key = "last_pose_age_s";
        if (last_pose_time.time_since_epoch().count() == 0) {
            age.value = "never";
        } else {
            const double seconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - last_pose_time)
                                       .count();
            age.value = std::to_string(seconds);
        }
        status.values.push_back(age);

        status_pub_->publish(status);
    }

    std::string host_;
    int port_ = 5001;
    int reconnect_ms_ = 1000;
    std::string world_frame_;
    std::string body_frame_;
    std::string camera_frame_;
    std::string right_camera_frame_;
    int path_max_poses_ = 2000;
    bool publish_tf_ = true;
    double status_period_s_ = 1.0;
    std::string stamp_source_ = "device";
    double time_offset_s_ = 0.0;
    std::string imu_frame_id_;
    std::string tof_frame_prefix_ = "tof_";
    double acc_lsb_per_g_ = 2048.0;
    double gyro_lsb_per_dps_ = 16.4;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_body_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    std::array<rclcpp::Publisher<flyrat_sensors_interfaces::msg::TofFrame>::SharedPtr, 4>
        tof_pubs_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    std::thread reader_thread_;
    std::atomic<bool> stop_ { false };
    std::atomic<bool> connected_ { false };
    std::atomic<std::uint64_t> received_ { 0 };
    std::atomic<std::uint64_t> published_ { 0 };
    std::atomic<std::uint64_t> received_imu_ { 0 };
    std::atomic<std::uint64_t> received_tof_ { 0 };

    std::mutex mutex_;
    std::optional<PosePacket> latest_;
    std::uint64_t last_sequence_ = 0;
    std::mutex state_mutex_;
    std::uint8_t last_state_ = 0;
    std::chrono::steady_clock::time_point last_pose_time_ {};

    nav_msgs::msg::Path path_;
};

} // namespace flyrat::pilot_bridge

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<flyrat::pilot_bridge::PilotBridgeNode>();
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("pilot_bridge_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
