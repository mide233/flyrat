// SPDX-License-Identifier: MIT
//
// Wire protocol shared by the real-vehicle sensor forwarder and the ROS 2
// receiver. Everything is explicitly little-endian; do not memcpy C++ structs
// onto the socket because padding and endianness would make the two sides
// diverge.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace flyrat::sensors {

constexpr std::uint32_t kMagic = 0x46525331U; // "FRS1"
constexpr std::uint16_t kVersion = 1;
constexpr std::size_t kHeaderSize = 28;
constexpr std::size_t kMaxPayload = 8U * 1024U * 1024U;

enum class MessageType : std::uint16_t {
    kTime = 1,
    kImu = 2,
    kTof = 3,
    kMonoJpeg = 4,
    kStats = 5,
    kPose = 6,
    kMapTransform = 7,
    kMapPoints = 8,
    kElevationGrid = 9,
    kLoopGraph = 10,
    kOccupancyGrid = 11,
};

struct Header {
    std::uint32_t magic = kMagic;
    std::uint16_t version = kVersion;
    MessageType type = MessageType::kTime;
    std::uint32_t payload_size = 0;
    std::uint64_t sequence = 0;
    std::int64_t device_time_ns = 0;
};

struct ImuPayload {
    std::array<std::int16_t, 3> acc {};
    std::array<std::int16_t, 3> gyro {};
    std::array<std::int16_t, 3> mag {};
};

struct TofZoneWire {
    std::int16_t distance_mm = 0;
    std::uint8_t target_status = 0;
    std::uint8_t nb_target = 0;
};

struct TofPayload {
    std::uint8_t sensor_id = 0;
    std::uint8_t resolution = 4;
    std::int8_t temperature_c = 0;
    std::uint8_t reserved = 0;
    std::array<TofZoneWire, 64> zones {};
};

struct MonoJpegView {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    const std::uint8_t* jpeg = nullptr;
    std::size_t size = 0;
};

inline void put_u16(std::vector<std::uint8_t>& out, std::uint16_t value)
{
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}

inline void put_u32(std::vector<std::uint8_t>& out, std::uint32_t value)
{
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 16U) & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 24U) & 0xFFU));
}

inline void put_u64(std::vector<std::uint8_t>& out, std::uint64_t value)
{
    for (int i = 0; i < 8; ++i) {
        out.push_back(static_cast<std::uint8_t>((value >> (i * 8)) & 0xFFU));
    }
}

inline void put_i16(std::vector<std::uint8_t>& out, std::int16_t value)
{
    put_u16(out, static_cast<std::uint16_t>(value));
}

inline void put_i64(std::vector<std::uint8_t>& out, std::int64_t value)
{
    put_u64(out, static_cast<std::uint64_t>(value));
}

inline void put_f32(std::vector<std::uint8_t>& out, float value)
{
    static_assert(sizeof(float) == sizeof(std::uint32_t), "IEEE-754 float required");
    std::uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    put_u32(out, bits);
}

inline void put_f64(std::vector<std::uint8_t>& out, double value)
{
    static_assert(sizeof(double) == sizeof(std::uint64_t), "IEEE-754 double required");
    std::uint64_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    put_u64(out, bits);
}

inline std::uint16_t get_u16(const std::uint8_t* data)
{
    return static_cast<std::uint16_t>(data[0]) |
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[1]) << 8U);
}

inline std::uint32_t get_u32(const std::uint8_t* data)
{
    return static_cast<std::uint32_t>(data[0]) |
        (static_cast<std::uint32_t>(data[1]) << 8U) |
        (static_cast<std::uint32_t>(data[2]) << 16U) |
        (static_cast<std::uint32_t>(data[3]) << 24U);
}

inline std::uint64_t get_u64(const std::uint8_t* data)
{
    std::uint64_t value = 0;
    for (int i = 0; i < 8; ++i) {
        value |= static_cast<std::uint64_t>(data[i]) << (i * 8);
    }
    return value;
}

inline std::int16_t get_i16(const std::uint8_t* data)
{
    return static_cast<std::int16_t>(get_u16(data));
}

inline std::int64_t get_i64(const std::uint8_t* data)
{
    return static_cast<std::int64_t>(get_u64(data));
}

inline float get_f32(const std::uint8_t* data)
{
    const std::uint32_t bits = get_u32(data);
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

inline double get_f64(const std::uint8_t* data)
{
    const std::uint64_t bits = get_u64(data);
    double value = 0.0;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

inline std::vector<std::uint8_t> encode_header(const Header& header)
{
    std::vector<std::uint8_t> out;
    out.reserve(kHeaderSize);
    put_u32(out, header.magic);
    put_u16(out, header.version);
    put_u16(out, static_cast<std::uint16_t>(header.type));
    put_u32(out, header.payload_size);
    put_u64(out, header.sequence);
    put_i64(out, header.device_time_ns);
    return out;
}

inline bool decode_header(const std::uint8_t* data, std::size_t size, Header& header)
{
    if (size < kHeaderSize) {
        return false;
    }
    header.magic = get_u32(data);
    header.version = get_u16(data + 4);
    header.type = static_cast<MessageType>(get_u16(data + 6));
    header.payload_size = get_u32(data + 8);
    header.sequence = get_u64(data + 12);
    header.device_time_ns = get_i64(data + 20);
    return header.magic == kMagic && header.version == kVersion &&
        header.payload_size <= kMaxPayload;
}

inline std::vector<std::uint8_t> encode_frame(MessageType type, std::uint64_t sequence,
    std::int64_t device_time_ns, const std::vector<std::uint8_t>& payload)
{
    Header header;
    header.type = type;
    header.payload_size = static_cast<std::uint32_t>(payload.size());
    header.sequence = sequence;
    header.device_time_ns = device_time_ns;
    std::vector<std::uint8_t> out = encode_header(header);
    out.insert(out.end(), payload.begin(), payload.end());
    return out;
}

inline std::vector<std::uint8_t> encode_imu(const ImuPayload& imu)
{
    std::vector<std::uint8_t> out;
    out.reserve(18);
    for (std::int16_t value : imu.acc) {
        put_i16(out, value);
    }
    for (std::int16_t value : imu.gyro) {
        put_i16(out, value);
    }
    for (std::int16_t value : imu.mag) {
        put_i16(out, value);
    }
    return out;
}

inline bool decode_imu(const std::uint8_t* data, std::size_t size, ImuPayload& imu)
{
    if (size != 18) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        imu.acc[static_cast<std::size_t>(i)] = get_i16(data + i * 2);
    }
    for (int i = 0; i < 3; ++i) {
        imu.gyro[static_cast<std::size_t>(i)] = get_i16(data + 6 + i * 2);
    }
    for (int i = 0; i < 3; ++i) {
        imu.mag[static_cast<std::size_t>(i)] = get_i16(data + 12 + i * 2);
    }
    return true;
}

inline std::vector<std::uint8_t> encode_tof(const TofPayload& tof)
{
    std::vector<std::uint8_t> out;
    out.reserve(4 + 64 * 4);
    out.push_back(tof.sensor_id);
    out.push_back(tof.resolution);
    out.push_back(static_cast<std::uint8_t>(tof.temperature_c));
    out.push_back(tof.reserved);
    for (const TofZoneWire& zone : tof.zones) {
        put_i16(out, zone.distance_mm);
        out.push_back(zone.target_status);
        out.push_back(zone.nb_target);
    }
    return out;
}

inline bool decode_tof(const std::uint8_t* data, std::size_t size, TofPayload& tof)
{
    if (size != 4 + 64 * 4) {
        return false;
    }
    tof.sensor_id = data[0];
    tof.resolution = data[1];
    tof.temperature_c = static_cast<std::int8_t>(data[2]);
    tof.reserved = data[3];
    for (std::size_t i = 0; i < 64; ++i) {
        const std::uint8_t* zone = data + 4 + i * 4;
        tof.zones[i].distance_mm = get_i16(zone);
        tof.zones[i].target_status = zone[2];
        tof.zones[i].nb_target = zone[3];
    }
    return true;
}

inline std::vector<std::uint8_t> encode_mono_jpeg(std::uint32_t width,
    std::uint32_t height, const std::uint8_t* jpeg, std::size_t jpeg_size)
{
    std::vector<std::uint8_t> out;
    out.reserve(8 + jpeg_size);
    put_u32(out, width);
    put_u32(out, height);
    if (jpeg != nullptr && jpeg_size != 0) {
        out.insert(out.end(), jpeg, jpeg + jpeg_size);
    }
    return out;
}

inline bool decode_mono_jpeg(const std::uint8_t* data, std::size_t size,
    MonoJpegView& view)
{
    if (size < 8) {
        return false;
    }
    view.width = get_u32(data);
    view.height = get_u32(data + 4);
    view.jpeg = data + 8;
    view.size = size - 8;
    return view.width != 0 && view.height != 0 && view.size != 0;
}

// Pose of the vehicle body in the SLAM world frame. The pilot runs the
// estimator on the vehicle and sends this message to the host, which publishes
// it as nav_msgs/Odometry. Position is in metres, orientation is a unit
// quaternion in x, y, z, w order.
struct PosePayload {
    std::array<double, 3> position {};
    std::array<double, 4> orientation { 0.0, 0.0, 0.0, 1.0 };
    // World-frame velocity from the estimator (m/s).
    std::array<double, 3> velocity {};
    std::uint8_t valid = 0;
    std::uint8_t state = 0;
    std::uint8_t velocity_valid = 0;
    std::uint8_t vertical_valid = 0;
    std::array<std::uint8_t, 4> reserved {};
};

inline std::vector<std::uint8_t> encode_pose(const PosePayload& pose)
{
    std::vector<std::uint8_t> out;
    out.reserve(88);
    for (double value : pose.position) {
        put_f64(out, value);
    }
    for (double value : pose.orientation) {
        put_f64(out, value);
    }
    for (double value : pose.velocity) {
        put_f64(out, value);
    }
    out.push_back(pose.valid);
    out.push_back(pose.state);
    out.push_back(pose.velocity_valid);
    out.push_back(pose.vertical_valid);
    out.insert(out.end(), pose.reserved.begin(), pose.reserved.end());
    return out;
}

inline bool decode_pose(const std::uint8_t* data, std::size_t size, PosePayload& pose)
{
    // 64-byte poses predate the velocity field. Accept both so an old pilot or
    // an old recording still decodes with zero velocity.
    if (size != 64 && size != 88) {
        return false;
    }
    for (std::size_t i = 0; i < pose.position.size(); ++i) {
        pose.position[i] = get_f64(data + i * 8);
    }
    for (std::size_t i = 0; i < pose.orientation.size(); ++i) {
        pose.orientation[i] = get_f64(data + 24 + i * 8);
    }
    if (size == 88) {
        for (std::size_t i = 0; i < pose.velocity.size(); ++i) {
            pose.velocity[i] = get_f64(data + 56 + i * 8);
        }
        pose.valid = data[80];
        pose.state = data[81];
        pose.velocity_valid = data[82];
        pose.vertical_valid = data[83];
        for (std::size_t i = 0; i < pose.reserved.size(); ++i) {
            pose.reserved[i] = data[84 + i];
        }
    } else {
        pose.velocity = { 0.0, 0.0, 0.0 };
        pose.valid = data[56];
        pose.state = data[57];
        pose.velocity_valid = 0;
        pose.vertical_valid = 0;
        pose.reserved = { 0, 0, 0, 0 };
    }
    return true;
}

// Loop-closed correction transform T_map_odom (position + unit quaternion xyzw).
struct MapTransformPayload {
    std::array<double, 3> position {};
    std::array<double, 4> orientation { 0.0, 0.0, 0.0, 1.0 };
    std::uint32_t loop_count = 0;
    std::uint32_t keyframe_count = 0;
};

inline std::vector<std::uint8_t> encode_map_transform(const MapTransformPayload& tf)
{
    std::vector<std::uint8_t> out;
    out.reserve(64);
    for (double v : tf.position) {
        put_f64(out, v);
    }
    for (double v : tf.orientation) {
        put_f64(out, v);
    }
    put_u32(out, tf.loop_count);
    put_u32(out, tf.keyframe_count);
    return out;
}

inline bool decode_map_transform(const std::uint8_t* data, std::size_t size,
    MapTransformPayload& tf)
{
    if (size != 64) {
        return false;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        tf.position[i] = get_f64(data + i * 8);
    }
    for (std::size_t i = 0; i < 4; ++i) {
        tf.orientation[i] = get_f64(data + 24 + i * 8);
    }
    tf.loop_count = get_u32(data + 56);
    tf.keyframe_count = get_u32(data + 60);
    return true;
}

// Global 3D map point cloud snapshot (sparse visual + ToF points in map frame).
// source: 0 = visual sparse, 1 = ToF.
struct MapPointWire {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    std::uint8_t source = 0;
};

inline std::vector<std::uint8_t> encode_map_points(const std::vector<MapPointWire>& points)
{
    std::vector<std::uint8_t> out;
    out.reserve(4 + points.size() * 13);
    put_u32(out, static_cast<std::uint32_t>(points.size()));
    for (const auto& pt : points) {
        put_f32(out, pt.x);
        put_f32(out, pt.y);
        put_f32(out, pt.z);
        out.push_back(pt.source);
    }
    return out;
}

inline bool decode_map_points(const std::uint8_t* data, std::size_t size,
    std::vector<MapPointWire>& points)
{
    if (size < 4) {
        return false;
    }
    const std::uint32_t count = get_u32(data);
    if (size != 4U + static_cast<std::size_t>(count) * 13U) {
        return false;
    }
    points.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint8_t* p = data + 4 + i * 13;
        points[i].x = get_f32(p);
        points[i].y = get_f32(p + 4);
        points[i].z = get_f32(p + 8);
        points[i].source = p[12];
    }
    return true;
}

// Sparse 2.5D elevation grid cells in the loop-closed map frame.
struct ElevationCellWire {
    std::int32_t gx = 0;
    std::int32_t gy = 0;
    float z_mean = 0.0f;
    float z_max = 0.0f;
    std::uint16_t count = 0;
};

struct ElevationGridPayload {
    float resolution_m = 0.1f;
    std::vector<ElevationCellWire> cells;
};

inline std::vector<std::uint8_t> encode_elevation_grid(const ElevationGridPayload& grid)
{
    std::vector<std::uint8_t> out;
    out.reserve(8 + grid.cells.size() * 18);
    put_f32(out, grid.resolution_m);
    put_u32(out, static_cast<std::uint32_t>(grid.cells.size()));
    for (const auto& c : grid.cells) {
        put_u32(out, static_cast<std::uint32_t>(c.gx));
        put_u32(out, static_cast<std::uint32_t>(c.gy));
        put_f32(out, c.z_mean);
        put_f32(out, c.z_max);
        put_u16(out, c.count);
    }
    return out;
}

inline bool decode_elevation_grid(const std::uint8_t* data, std::size_t size,
    ElevationGridPayload& grid)
{
    if (size < 8) {
        return false;
    }
    grid.resolution_m = get_f32(data);
    const std::uint32_t count = get_u32(data + 4);
    if (size != 8U + static_cast<std::size_t>(count) * 18U) {
        return false;
    }
    grid.cells.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint8_t* p = data + 8 + i * 18;
        grid.cells[i].gx = static_cast<std::int32_t>(get_u32(p));
        grid.cells[i].gy = static_cast<std::int32_t>(get_u32(p + 4));
        grid.cells[i].z_mean = get_f32(p + 8);
        grid.cells[i].z_max = get_f32(p + 12);
        grid.cells[i].count = get_u16(p + 16);
    }
    return true;
}

// Loop-closed keyframe trajectory and loop edges for Foxglove visualization.
struct LoopKeyframeWire {
    std::uint32_t id = 0;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct LoopEdgeWire {
    std::uint32_t from_id = 0;
    std::uint32_t to_id = 0;
};

struct LoopGraphPayload {
    std::vector<LoopKeyframeWire> keyframes;
    std::vector<LoopEdgeWire> edges;
};

inline std::vector<std::uint8_t> encode_loop_graph(const LoopGraphPayload& graph)
{
    std::vector<std::uint8_t> out;
    out.reserve(8 + graph.keyframes.size() * 16 + graph.edges.size() * 8);
    put_u32(out, static_cast<std::uint32_t>(graph.keyframes.size()));
    put_u32(out, static_cast<std::uint32_t>(graph.edges.size()));
    for (const auto& kf : graph.keyframes) {
        put_u32(out, kf.id);
        put_f32(out, kf.x);
        put_f32(out, kf.y);
        put_f32(out, kf.z);
    }
    for (const auto& e : graph.edges) {
        put_u32(out, e.from_id);
        put_u32(out, e.to_id);
    }
    return out;
}

inline bool decode_loop_graph(const std::uint8_t* data, std::size_t size,
    LoopGraphPayload& graph)
{
    if (size < 8) {
        return false;
    }
    const std::uint32_t nk = get_u32(data);
    const std::uint32_t ne = get_u32(data + 4);
    const std::size_t expected = 8U + static_cast<std::size_t>(nk) * 16U
        + static_cast<std::size_t>(ne) * 8U;
    if (size != expected) {
        return false;
    }
    graph.keyframes.resize(nk);
    std::size_t off = 8;
    for (std::size_t i = 0; i < nk; ++i, off += 16) {
        graph.keyframes[i].id = get_u32(data + off);
        graph.keyframes[i].x = get_f32(data + off + 4);
        graph.keyframes[i].y = get_f32(data + off + 8);
        graph.keyframes[i].z = get_f32(data + off + 12);
    }
    graph.edges.resize(ne);
    for (std::size_t i = 0; i < ne; ++i, off += 8) {
        graph.edges[i].from_id = get_u32(data + off);
        graph.edges[i].to_id = get_u32(data + off + 4);
    }
    return true;
}

// Sparse 3D rolling-window occupancy grid occupied voxels in the `odom` frame.
struct OccupancyVoxelWire {
    std::int16_t gx = 0;
    std::int16_t gy = 0;
    std::int16_t gz = 0;
};

struct OccupancyGridPayload {
    float resolution_m = 0.10f;
    std::vector<OccupancyVoxelWire> voxels;
};

inline std::vector<std::uint8_t> encode_occupancy_grid(
    const OccupancyGridPayload& grid)
{
    std::vector<std::uint8_t> out;
    out.reserve(8 + grid.voxels.size() * 6);
    put_f32(out, grid.resolution_m);
    put_u32(out, static_cast<std::uint32_t>(grid.voxels.size()));
    for (const auto& v : grid.voxels) {
        put_i16(out, v.gx);
        put_i16(out, v.gy);
        put_i16(out, v.gz);
    }
    return out;
}

inline bool decode_occupancy_grid(const std::uint8_t* data, std::size_t size,
    OccupancyGridPayload& grid)
{
    if (size < 8) {
        return false;
    }
    grid.resolution_m = get_f32(data);
    const std::uint32_t count = get_u32(data + 4);
    if (size != 8U + static_cast<std::size_t>(count) * 6U) {
        return false;
    }
    grid.voxels.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const std::uint8_t* p = data + 8 + i * 6;
        grid.voxels[i].gx = get_i16(p);
        grid.voxels[i].gy = get_i16(p + 2);
        grid.voxels[i].gz = get_i16(p + 4);
    }
    return true;
}

} // namespace flyrat::sensors
