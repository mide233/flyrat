// SPDX-License-Identifier: MIT
//
// Host-side ROS 2 bridge for the on-vehicle flyrat_pilot SLAM + mapping runtime.
//
// Decodes the TCP telemetry stream (default 127.0.0.1:5001 via adb forward)
// and publishes:
//   - TF: map -> odom (loop-closure transform), odom -> imu_link, and static
//         imu_link -> camera_optical_frame / tof_optical_frame / tof_front_optical_frame
//   - /flyrat/odometry/{odometry,path,status}, /flyrat/velocity{,_body}
//   - /flyrat/sensors/{imu,tof_0,tof_1,tof_down_points,tof_front_points}
//   - /flyrat/map/path       (loop-closed keyframe trajectory in `map` frame)
//   - /flyrat/map/cloud      (PointCloud2 of loop-closed ToF + visual landmarks)
//   - /flyrat/map/elevation  (PointCloud2 2.5D elevation grid, z=mean, I=max)
//   - /flyrat/map/elevation_voxels (Marker CUBE_LIST 2.5D elevation cubes)
//   - /flyrat/map/occupancy  (Marker CUBE_LIST 3D rolling occupancy voxels in `odom`)
//   - /flyrat/map/loop_edges (Marker LINE_LIST showing verified loop closures)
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
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <opencv2/core.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <flyrat_sensors_interfaces/msg/tof_frame.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>

#include "flyrat/sensors/protocol.hpp"

namespace {

struct Calibration {
    cv::Matx44d T_body_camera = cv::Matx44d::eye();
    cv::Matx44d T_body_tof = cv::Matx44d::eye();
    cv::Matx44d T_body_tof_front = cv::Matx44d::eye();
    bool has_tof = false;
    bool has_tof_front = false;
    double tof_fov_deg = 45.0;
    double tof_min_range_m = 0.06;
    double tof_max_range_m = 3.5;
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
    if (!fs["tof"].empty()) {
        const auto tof = fs["tof"];
        if (!tof["T_body_tof"].empty()) {
            calibration.T_body_tof = readMatrix(
                tof["T_body_tof"], "tof.T_body_tof");
            calibration.has_tof = true;
        }
        if (!tof["T_body_tof_front"].empty()) {
            calibration.T_body_tof_front = readMatrix(
                tof["T_body_tof_front"], "tof.T_body_tof_front");
            calibration.has_tof_front = true;
        }
        if (!tof["fov_deg"].empty()) {
            tof["fov_deg"] >> calibration.tof_fov_deg;
        }
        if (!tof["min_range_m"].empty()) {
            tof["min_range_m"] >> calibration.tof_min_range_m;
        }
        if (!tof["max_range_m"].empty()) {
            tof["max_range_m"] >> calibration.tof_max_range_m;
        }
    }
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

sensor_msgs::msg::PointCloud2 makeXyziCloud(const rclcpp::Time& stamp,
    const std::string& frame_id, std::size_t num_points)
{
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.height = 1;
    msg.width = static_cast<std::uint32_t>(num_points);
    msg.is_bigendian = false;
    msg.is_dense = true;
    msg.point_step = 16;
    msg.row_step = msg.point_step * msg.width;
    const char* names[4] = { "x", "y", "z", "intensity" };
    msg.fields.resize(4);
    for (int i = 0; i < 4; ++i) {
        msg.fields[i].name = names[i];
        msg.fields[i].offset = static_cast<std::uint32_t>(i * 4);
        msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
        msg.fields[i].count = 1;
    }
    msg.data.resize(static_cast<std::size_t>(msg.row_step));
    return msg;
}

std_msgs::msg::ColorRGBA heightToColor(float z, float z_min, float z_max, float alpha)
{
    const float span = std::max(0.05f, z_max - z_min);
    const float t = std::clamp((z - z_min) / span, 0.0f, 1.0f);
    std_msgs::msg::ColorRGBA c;
    c.a = alpha;
    // Crisp blue -> cyan -> green -> yellow -> red ramp.
    if (t < 0.25f) {
        const float u = t * 4.0f;
        c.r = 0.0f; c.g = u; c.b = 1.0f;
    } else if (t < 0.5f) {
        const float u = (t - 0.25f) * 4.0f;
        c.r = 0.0f; c.g = 1.0f; c.b = 1.0f - u;
    } else if (t < 0.75f) {
        const float u = (t - 0.5f) * 4.0f;
        c.r = u; c.g = 1.0f; c.b = 0.0f;
    } else {
        const float u = (t - 0.75f) * 4.0f;
        c.r = 1.0f; c.g = 1.0f - u; c.b = 0.0f;
    }
    return c;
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
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        world_frame_ = declare_parameter<std::string>("world_frame", "odom");
        body_frame_ = declare_parameter<std::string>("body_frame", "imu_link");
        camera_frame_ = declare_parameter<std::string>(
            "camera_frame", "camera_optical_frame");
        tof_frame_ = declare_parameter<std::string>("tof_frame", "tof_optical_frame");
        tof_front_frame_ = declare_parameter<std::string>(
            "tof_front_frame", "tof_front_optical_frame");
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

        if (port_ <= 0 || port_ > 65535 || reconnect_ms_ <= 0 || path_max_poses_ <= 0) {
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
        map_path_pub_ = create_publisher<nav_msgs::msg::Path>(
            "/flyrat/map/path", rclcpp::QoS(1).transient_local());
        map_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/flyrat/map/cloud", rclcpp::QoS(1).transient_local());
        elevation_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/flyrat/map/elevation", rclcpp::QoS(1).transient_local());
        elevation_voxels_pub_ = create_publisher<visualization_msgs::msg::Marker>(
            "/flyrat/map/elevation_voxels", rclcpp::QoS(1).transient_local());
        occupancy_pub_ = create_publisher<visualization_msgs::msg::Marker>(
            "/flyrat/map/occupancy", rclcpp::QoS(1).transient_local());
        loop_edges_pub_ = create_publisher<visualization_msgs::msg::Marker>(
            "/flyrat/map/loop_edges", rclcpp::QoS(1).transient_local());
        velocity_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/flyrat/velocity", 10);
        velocity_body_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            "/flyrat/velocity_body", 10);
        status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
            "/flyrat/odometry/status", 10);
        imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
            "/flyrat/sensors/imu", rclcpp::QoS(10));
        tof_pub_ = create_publisher<flyrat_sensors_interfaces::msg::TofFrame>(
            "/flyrat/sensors/" + tof_frame_prefix_ + "0", rclcpp::QoS(10));
        tof_front_pub_ = create_publisher<flyrat_sensors_interfaces::msg::TofFrame>(
            "/flyrat/sensors/" + tof_frame_prefix_ + "1", rclcpp::QoS(10));
        tof_down_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/flyrat/sensors/tof_down_points", rclcpp::QoS(10));
        tof_front_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
            "/flyrat/sensors/tof_front_points", rclcpp::QoS(10));

        if (!camera_config_path.empty()) {
            const Calibration calibration = loadCalibration(camera_config_path);
            tof_fov_deg_ = calibration.tof_fov_deg;
            tof_min_range_m_ = calibration.tof_min_range_m;
            tof_max_range_m_ = calibration.tof_max_range_m;
            if (publish_tf_) {
                tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
                static_broadcaster_
                    = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
                publishStaticTransforms(calibration);
            }
        } else if (publish_tf_) {
            tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
            static_broadcaster_
                = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
            RCLCPP_WARN(get_logger(),
                "camera_config_path is empty; camera static TF is not published");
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

        if (calibration.has_tof && !tof_frame_.empty()) {
            geometry_msgs::msg::TransformStamped tof;
            tof.header.stamp = stamp;
            tof.header.frame_id = body_frame_;
            tof.child_frame_id = tof_frame_;
            tof.transform = matrixToTransform(calibration.T_body_tof);
            transforms.push_back(tof);
        }

        if (calibration.has_tof_front && !tof_front_frame_.empty()) {
            geometry_msgs::msg::TransformStamped tof_front;
            tof_front.header.stamp = stamp;
            tof_front.header.frame_id = body_frame_;
            tof_front.child_frame_id = tof_front_frame_;
            tof_front.transform = matrixToTransform(calibration.T_body_tof_front);
            transforms.push_back(tof_front);
        }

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
                    "waiting for flyrat_pilot stream on %s:%d",
                    host_.c_str(), port_);
                std::this_thread::sleep_for(std::chrono::milliseconds(reconnect_ms_));
                continue;
            }
            connected_ = true;
            RCLCPP_INFO(get_logger(), "connected to flyrat_pilot stream on %s:%d",
                host_.c_str(), port_);

            while (!stop_) {
                std::uint8_t header_bytes[sensors::kHeaderSize];
                if (!recvAll(fd, header_bytes, sizeof(header_bytes), stop_)) {
                    break;
                }
                sensors::Header header;
                if (!sensors::decode_header(header_bytes, sizeof(header_bytes), header)) {
                    RCLCPP_WARN(get_logger(), "invalid stream header");
                    break;
                }
                std::vector<std::uint8_t> payload(header.payload_size);
                if (!payload.empty()
                    && !recvAll(fd, payload.data(), payload.size(), stop_)) {
                    break;
                }

                switch (header.type) {
                case sensors::MessageType::kPose: {
                    PosePacket packet;
                    if (sensors::decode_pose(payload.data(), payload.size(), packet.pose)) {
                        packet.stamp_ns = header.device_time_ns;
                        packet.sequence = header.sequence;
                        ++received_;
                        publishPose(packet);
                    }
                    break;
                }
                case sensors::MessageType::kImu: {
                    sensors::ImuPayload imu;
                    if (sensors::decode_imu(payload.data(), payload.size(), imu)) {
                        publishImu(imu, header.device_time_ns);
                    }
                    break;
                }
                case sensors::MessageType::kTof: {
                    sensors::TofPayload tof;
                    if (sensors::decode_tof(payload.data(), payload.size(), tof)) {
                        publishTof(tof, header.device_time_ns);
                    }
                    break;
                }
                case sensors::MessageType::kMapTransform: {
                    sensors::MapTransformPayload tf;
                    if (sensors::decode_map_transform(payload.data(), payload.size(), tf)) {
                        publishMapTransform(tf, header.device_time_ns);
                    }
                    break;
                }
                case sensors::MessageType::kMapPoints: {
                    std::vector<sensors::MapPointWire> pts;
                    if (sensors::decode_map_points(payload.data(), payload.size(), pts)) {
                        publishMapPoints(pts, header.device_time_ns);
                    }
                    break;
                }
                case sensors::MessageType::kElevationGrid: {
                    sensors::ElevationGridPayload grid;
                    if (sensors::decode_elevation_grid(payload.data(), payload.size(), grid)) {
                        publishElevationGrid(grid, header.device_time_ns);
                    }
                    break;
                }
                case sensors::MessageType::kLoopGraph: {
                    sensors::LoopGraphPayload graph;
                    if (sensors::decode_loop_graph(payload.data(), payload.size(), graph)) {
                        publishLoopGraph(graph, header.device_time_ns);
                    }
                    break;
                }
                case sensors::MessageType::kOccupancyGrid: {
                    sensors::OccupancyGridPayload grid;
                    if (sensors::decode_occupancy_grid(payload.data(), payload.size(), grid)) {
                        publishOccupancyGrid(grid, header.device_time_ns);
                    }
                    break;
                }
                default:
                    break;
                }
            }

            connected_ = false;
            ::close(fd);
            if (!stop_) {
                RCLCPP_WARN(get_logger(), "flyrat_pilot stream disconnected; reconnecting");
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
        if (wire.sensor_id != 0 && wire.sensor_id != 1) {
            return;
        }
        const rclcpp::Time stamp = sensorStamp(stamp_ns);
        const std::string optical_frame
            = (wire.sensor_id == 0) ? tof_frame_ : tof_front_frame_;

        flyrat_sensors_interfaces::msg::TofFrame msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = tof_frame_prefix_ + std::to_string(wire.sensor_id);
        msg.sensor_id = wire.sensor_id;
        msg.resolution = wire.resolution;
        msg.temperature_c = wire.temperature_c;
        const int n = std::min<int>(wire.resolution, 8);
        for (int i = 0; i < n * n; ++i) {
            auto& zone = msg.zones[static_cast<std::size_t>(i)];
            zone.distance_mm = wire.zones[static_cast<std::size_t>(i)].distance_mm;
            zone.target_status
                = wire.zones[static_cast<std::size_t>(i)].target_status;
            zone.nb_target = wire.zones[static_cast<std::size_t>(i)].nb_target;
            zone.valid = zone.target_status == 5 || zone.target_status == 9;
        }
        if (wire.sensor_id == 0) {
            tof_pub_->publish(msg);
        } else {
            tof_front_pub_->publish(msg);
        }

        // Publish live planar Z-depth PointCloud2 in the sensor optical frame.
        if (n == 4 || n == 8) {
            constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
            const double half_tan = std::tan(0.5 * tof_fov_deg_ * kDegToRad);
            std::vector<std::array<float, 4>> pts;
            pts.reserve(static_cast<std::size_t>(n * n));
            for (int r = 0; r < n; ++r) {
                const double ny = ((static_cast<double>(r) + 0.5) / n - 0.5) * 2.0;
                const double ty = ny * half_tan;
                for (int c = 0; c < n; ++c) {
                    const auto& z = wire.zones[static_cast<std::size_t>(r * n + c)];
                    if ((z.target_status != 5 && z.target_status != 9) || z.nb_target == 0) {
                        continue;
                    }
                    const double d = static_cast<double>(z.distance_mm) * 1e-3;
                    if (d < tof_min_range_m_ || d > tof_max_range_m_) {
                        continue;
                    }
                    const double nx = ((static_cast<double>(c) + 0.5) / n - 0.5) * 2.0;
                    const double tx = nx * half_tan;
                    pts.push_back({ static_cast<float>(d * tx),
                        static_cast<float>(d * ty),
                        static_cast<float>(d),
                        static_cast<float>(d) });
                }
            }
            auto cloud = makeXyziCloud(stamp, optical_frame, pts.size());
            for (std::size_t i = 0; i < pts.size(); ++i) {
                std::memcpy(cloud.data.data() + i * 16U, pts[i].data(), 16U);
            }
            if (wire.sensor_id == 0) {
                tof_down_cloud_pub_->publish(cloud);
            } else {
                tof_front_cloud_pub_->publish(cloud);
            }
        }
        ++received_tof_;
    }

    void publishOccupancyGrid(const sensors::OccupancyGridPayload& grid, std::int64_t stamp_ns)
    {
        const rclcpp::Time stamp = sensorStamp(stamp_ns);
        const float res = grid.resolution_m > 0.0f ? grid.resolution_m : 0.10f;
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = stamp;
        marker.header.frame_id = world_frame_;
        marker.ns = "occupancy_voxels";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = res;
        marker.scale.y = res;
        marker.scale.z = res;
        if (grid.voxels.empty()) {
            marker.action = visualization_msgs::msg::Marker::DELETE;
        } else {
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.points.reserve(grid.voxels.size());
            marker.colors.reserve(grid.voxels.size());
            for (const auto& v : grid.voxels) {
                geometry_msgs::msg::Point pt;
                pt.x = (static_cast<double>(v.gx) + 0.5) * res;
                pt.y = (static_cast<double>(v.gy) + 0.5) * res;
                pt.z = (static_cast<double>(v.gz) + 0.5) * res;
                marker.points.push_back(pt);
                marker.colors.push_back(
                    heightToColor(static_cast<float>(pt.z), -0.2f, 2.0f, 0.85f));
            }
        }
        occupancy_pub_->publish(marker);
        occupancy_voxels_count_ = static_cast<std::uint32_t>(grid.voxels.size());
    }

    void publishMapTransform(const sensors::MapTransformPayload& tf, std::int64_t stamp_ns)
    {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            map_tf_ = tf;
            map_keyframes_ = tf.keyframe_count;
            map_loops_ = tf.loop_count;
        }
        if (publish_tf_ && tf_broadcaster_) {
            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = sensorStamp(stamp_ns);
            t.header.frame_id = map_frame_;
            t.child_frame_id = world_frame_;
            t.transform.translation.x = tf.position[0];
            t.transform.translation.y = tf.position[1];
            t.transform.translation.z = tf.position[2];
            t.transform.rotation.x = tf.orientation[0];
            t.transform.rotation.y = tf.orientation[1];
            t.transform.rotation.z = tf.orientation[2];
            t.transform.rotation.w = tf.orientation[3];
            tf_broadcaster_->sendTransform(t);
        }
    }

    void publishMapPoints(const std::vector<sensors::MapPointWire>& pts, std::int64_t stamp_ns)
    {
        const rclcpp::Time stamp = sensorStamp(stamp_ns);
        auto cloud = makeXyziCloud(stamp, map_frame_, pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i) {
            float xyzi[4] = {
                pts[i].x, pts[i].y, pts[i].z,
                pts[i].source == 1 ? 1.0f : 0.0f
            };
            std::memcpy(cloud.data.data() + i * 16U, xyzi, 16U);
        }
        map_cloud_pub_->publish(cloud);
        map_points_count_ = static_cast<std::uint32_t>(pts.size());
    }

    void publishElevationGrid(const sensors::ElevationGridPayload& grid, std::int64_t stamp_ns)
    {
        const rclcpp::Time stamp = sensorStamp(stamp_ns);
        const float res = grid.resolution_m > 0.0f ? grid.resolution_m : 0.10f;
        auto cloud = makeXyziCloud(stamp, map_frame_, grid.cells.size());
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = stamp;
        marker.header.frame_id = map_frame_;
        marker.ns = "elevation_voxels";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = res;
        marker.scale.y = res;
        marker.scale.z = 0.04;
        marker.action = grid.cells.empty()
            ? visualization_msgs::msg::Marker::DELETE
            : visualization_msgs::msg::Marker::ADD;
        marker.points.reserve(grid.cells.size());
        marker.colors.reserve(grid.cells.size());
        for (std::size_t i = 0; i < grid.cells.size(); ++i) {
            const auto& c = grid.cells[i];
            const float cx = (static_cast<float>(c.gx) + 0.5f) * res;
            const float cy = (static_cast<float>(c.gy) + 0.5f) * res;
            float xyzi[4] = { cx, cy, c.z_mean, c.z_max };
            std::memcpy(cloud.data.data() + i * 16U, xyzi, 16U);
            geometry_msgs::msg::Point pt;
            pt.x = cx;
            pt.y = cy;
            pt.z = c.z_mean;
            marker.points.push_back(pt);
            marker.colors.push_back(heightToColor(c.z_mean, -0.5f, 1.5f, 0.75f));
        }
        elevation_pub_->publish(cloud);
        elevation_voxels_pub_->publish(marker);
        elevation_cells_count_ = static_cast<std::uint32_t>(grid.cells.size());
    }

    void publishLoopGraph(const sensors::LoopGraphPayload& graph, std::int64_t stamp_ns)
    {
        const rclcpp::Time stamp = sensorStamp(stamp_ns);

        nav_msgs::msg::Path mpath;
        mpath.header.stamp = stamp;
        mpath.header.frame_id = map_frame_;
        mpath.poses.reserve(graph.keyframes.size());
        std::unordered_map<std::uint32_t, geometry_msgs::msg::Point> id_to_pt;
        id_to_pt.reserve(graph.keyframes.size());
        for (const auto& kf : graph.keyframes) {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = mpath.header;
            ps.pose.position.x = kf.x;
            ps.pose.position.y = kf.y;
            ps.pose.position.z = kf.z;
            ps.pose.orientation.w = 1.0;
            mpath.poses.push_back(ps);
            geometry_msgs::msg::Point pt;
            pt.x = kf.x;
            pt.y = kf.y;
            pt.z = kf.z;
            id_to_pt[kf.id] = pt;
        }
        map_path_pub_->publish(mpath);

        visualization_msgs::msg::Marker marker;
        marker.header.stamp = stamp;
        marker.header.frame_id = map_frame_;
        marker.ns = "loop_closures";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.scale.x = 0.025;
        marker.color.r = 0.1f;
        marker.color.g = 0.95f;
        marker.color.b = 0.2f;
        marker.color.a = 0.9f;
        marker.points.reserve(graph.edges.size() * 2);
        for (const auto& e : graph.edges) {
            const auto it_a = id_to_pt.find(e.from_id);
            const auto it_b = id_to_pt.find(e.to_id);
            if (it_a != id_to_pt.end() && it_b != id_to_pt.end()) {
                marker.points.push_back(it_a->second);
                marker.points.push_back(it_b->second);
            }
        }
        loop_edges_pub_->publish(marker);
    }

    void publishPose(const PosePacket& packet)
    {
        if (packet.sequence == last_sequence_) {
            return;
        }
        last_sequence_ = packet.sequence;
        sensors::MapTransformPayload map_tf_copy;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_pose_time_ = std::chrono::steady_clock::now();
            last_state_ = packet.pose.state;
            map_tf_copy = map_tf_;
        }

        if (!packet.pose.valid) {
            return;
        }

        const rclcpp::Time stamp = sensorStamp(packet.stamp_ns);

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
            std::vector<geometry_msgs::msg::TransformStamped> tfs;
            geometry_msgs::msg::TransformStamped map_to_odom;
            map_to_odom.header.stamp = stamp;
            map_to_odom.header.frame_id = map_frame_;
            map_to_odom.child_frame_id = world_frame_;
            map_to_odom.transform.translation.x = map_tf_copy.position[0];
            map_to_odom.transform.translation.y = map_tf_copy.position[1];
            map_to_odom.transform.translation.z = map_tf_copy.position[2];
            map_to_odom.transform.rotation.x = map_tf_copy.orientation[0];
            map_to_odom.transform.rotation.y = map_tf_copy.orientation[1];
            map_to_odom.transform.rotation.z = map_tf_copy.orientation[2];
            map_to_odom.transform.rotation.w = map_tf_copy.orientation[3];
            tfs.push_back(map_to_odom);

            geometry_msgs::msg::TransformStamped odom_to_body;
            odom_to_body.header = odometry.header;
            odom_to_body.child_frame_id = body_frame_;
            odom_to_body.transform.translation.x = odometry.pose.pose.position.x;
            odom_to_body.transform.translation.y = odometry.pose.pose.position.y;
            odom_to_body.transform.translation.z = odometry.pose.pose.position.z;
            odom_to_body.transform.rotation = odometry.pose.pose.orientation;
            tfs.push_back(odom_to_body);

            tf_broadcaster_->sendTransform(tfs);
        }

        ++published_;
    }

    void publishStatus()
    {
        std::uint8_t last_state = 0;
        std::chrono::steady_clock::time_point last_pose_time;
        std::uint32_t kfs = 0;
        std::uint32_t loops = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_state = last_state_;
            last_pose_time = last_pose_time_;
            kfs = map_keyframes_;
            loops = map_loops_;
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

        auto add = [&](const char* key, const std::string& val) {
            diagnostic_msgs::msg::KeyValue kv;
            kv.key = key;
            kv.value = val;
            status.values.push_back(std::move(kv));
        };
        add("state", stateName(last_state));
        add("connected", connected_ ? "true" : "false");
        add("received_poses", std::to_string(received_.load()));
        add("published_poses", std::to_string(published_.load()));
        add("received_imu", std::to_string(received_imu_.load()));
        add("received_tof", std::to_string(received_tof_.load()));
        add("keyframes", std::to_string(kfs));
        add("loop_closures", std::to_string(loops));
        add("elevation_cells", std::to_string(elevation_cells_count_.load()));
        add("occupancy_voxels", std::to_string(occupancy_voxels_count_.load()));
        add("map_points", std::to_string(map_points_count_.load()));
        if (last_pose_time.time_since_epoch().count() == 0) {
            add("last_pose_age_s", "never");
        } else {
            const double seconds = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - last_pose_time).count();
            add("last_pose_age_s", std::to_string(seconds));
        }

        status_pub_->publish(status);
    }

    std::string host_;
    int port_ = 5001;
    int reconnect_ms_ = 1000;
    std::string map_frame_;
    std::string world_frame_;
    std::string body_frame_;
    std::string camera_frame_;
    std::string tof_frame_;
    std::string tof_front_frame_;
    double tof_fov_deg_ = 45.0;
    double tof_min_range_m_ = 0.06;
    double tof_max_range_m_ = 3.5;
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
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr map_path_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr elevation_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr elevation_voxels_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr occupancy_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr loop_edges_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr velocity_body_pub_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<flyrat_sensors_interfaces::msg::TofFrame>::SharedPtr tof_pub_;
    rclcpp::Publisher<flyrat_sensors_interfaces::msg::TofFrame>::SharedPtr tof_front_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tof_down_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tof_front_cloud_pub_;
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
    std::atomic<std::uint32_t> elevation_cells_count_ { 0 };
    std::atomic<std::uint32_t> occupancy_voxels_count_ { 0 };
    std::atomic<std::uint32_t> map_points_count_ { 0 };

    std::uint64_t last_sequence_ = 0;
    std::mutex state_mutex_;
    std::uint8_t last_state_ = 0;
    std::chrono::steady_clock::time_point last_pose_time_ {};
    sensors::MapTransformPayload map_tf_;
    std::uint32_t map_keyframes_ = 0;
    std::uint32_t map_loops_ = 0;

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
