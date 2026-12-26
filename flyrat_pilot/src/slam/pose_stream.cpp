// SPDX-License-Identifier: MIT
#include "pose_stream.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "flyrat/thread_name.hpp"

namespace flyrat::pilot {
namespace {

bool send_all(int fd, const std::vector<std::uint8_t>& data)
{
    std::size_t offset = 0;
    while (offset < data.size()) {
        const ssize_t sent = ::send(fd, data.data() + offset, data.size() - offset,
            MSG_NOSIGNAL);
        if (sent < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (sent == 0) {
            return false;
        }
        offset += static_cast<std::size_t>(sent);
    }
    return true;
}

} // namespace

struct PoseStream::Impl {
    explicit Impl(PoseStreamConfig cfg)
        : config(std::move(cfg))
    {
    }

    ~Impl()
    {
        stop();
    }

    void start()
    {
        if (running.exchange(true)) {
            return;
        }
        open_server();
        accept_thread = std::thread([this] { accept_loop(); });
        writer_thread = std::thread([this] { writer_loop(); });
    }

    void stop()
    {
        if (!running.exchange(false)) {
            return;
        }
        if (listen_fd >= 0) {
            ::shutdown(listen_fd, SHUT_RDWR);
            ::close(listen_fd);
            listen_fd = -1;
        }
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (client_fd >= 0) {
                ::shutdown(client_fd, SHUT_RDWR);
                ::close(client_fd);
                client_fd = -1;
            }
        }
        cv.notify_all();
        if (accept_thread.joinable()) {
            accept_thread.join();
        }
        if (writer_thread.joinable()) {
            writer_thread.join();
        }
    }

    void open_server()
    {
        listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (listen_fd < 0) {
            throw std::runtime_error("pose stream: socket() failed");
        }
        int one = 1;
        (void)::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

        sockaddr_in address {};
        address.sin_family = AF_INET;
        address.sin_port = htons(static_cast<std::uint16_t>(config.listen_port));
        if (::inet_pton(AF_INET, config.listen_address.c_str(), &address.sin_addr) != 1) {
            ::close(listen_fd);
            listen_fd = -1;
            throw std::runtime_error("pose stream: invalid listen address");
        }
        if (::bind(listen_fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
            const std::string error = std::strerror(errno);
            ::close(listen_fd);
            listen_fd = -1;
            throw std::runtime_error("pose stream: bind failed: " + error);
        }
        if (::listen(listen_fd, 1) < 0) {
            const std::string error = std::strerror(errno);
            ::close(listen_fd);
            listen_fd = -1;
            throw std::runtime_error("pose stream: listen failed: " + error);
        }
    }

    void enqueue(std::vector<std::uint8_t> frame)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            // A stalled host must never grow the queue without bound. Drop the
            // oldest sample: for a live viewer, stale telemetry is worthless.
            if (queue.size() >= kMaxQueued) {
                queue.pop_front();
            }
            queue.push_back(std::move(frame));
        }
        cv.notify_one();
    }

    void publish(const sensors::PosePayload& pose, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kPose, ++sequence,
            device_time_ns, sensors::encode_pose(pose)));
    }

    void publishImu(const sensors::ImuPayload& imu, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kImu, ++sequence,
            device_time_ns, sensors::encode_imu(imu)));
    }

    void publishTof(const sensors::TofPayload& tof, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kTof, ++sequence,
            device_time_ns, sensors::encode_tof(tof)));
    }

    void publishMapTransform(const sensors::MapTransformPayload& tf, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kMapTransform, ++sequence,
            device_time_ns, sensors::encode_map_transform(tf)));
    }

    void publishMapPoints(const std::vector<sensors::MapPointWire>& points, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kMapPoints, ++sequence,
            device_time_ns, sensors::encode_map_points(points)));
    }

    void publishElevationGrid(const sensors::ElevationGridPayload& grid, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kElevationGrid, ++sequence,
            device_time_ns, sensors::encode_elevation_grid(grid)));
    }

    void publishLoopGraph(const sensors::LoopGraphPayload& graph, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kLoopGraph, ++sequence,
            device_time_ns, sensors::encode_loop_graph(graph)));
    }

    void publishOccupancyGrid(const sensors::OccupancyGridPayload& grid, std::int64_t device_time_ns)
    {
        enqueue(sensors::encode_frame(sensors::MessageType::kOccupancyGrid, ++sequence,
            device_time_ns, sensors::encode_occupancy_grid(grid)));
    }

    void writer_loop()
    {
        flyrat::setThreadName("pose-writer");
        while (running) {
            std::vector<std::uint8_t> frame;
            int fd = -1;
            {
                std::unique_lock<std::mutex> lock(mutex);
                cv.wait_for(lock, std::chrono::milliseconds(200), [this] {
                    return !running || !queue.empty();
                });
                if (!running) {
                    break;
                }
                if (queue.empty()) {
                    continue;
                }
                frame = std::move(queue.front());
                queue.pop_front();
                fd = client_fd;
            }
            if (fd < 0) {
                continue;
            }
            if (!send_all(fd, frame)) {
                close_client(fd);
            }
        }
    }

    void accept_loop()
    {
        flyrat::setThreadName("pose-accept");
        while (running) {
            pollfd pfd {};
            pfd.fd = listen_fd;
            pfd.events = POLLIN;
            const int ready = ::poll(&pfd, 1, 500);
            if (ready < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (ready == 0 || (pfd.revents & POLLIN) == 0) {
                continue;
            }
            sockaddr_in remote {};
            socklen_t length = sizeof(remote);
            const int fd = ::accept(listen_fd, reinterpret_cast<sockaddr*>(&remote), &length);
            if (fd < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            int one = 1;
            (void)::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (client_fd >= 0) {
                    ::shutdown(client_fd, SHUT_RDWR);
                    ::close(client_fd);
                }
                client_fd = fd;
                queue.clear();
            }
            std::cerr << "pose stream: host connected\n";
        }
    }

    void close_client(int expected_fd)
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (client_fd >= 0 && client_fd == expected_fd) {
            ::shutdown(client_fd, SHUT_RDWR);
            ::close(client_fd);
            client_fd = -1;
            queue.clear();
            std::cerr << "pose stream: host disconnected\n";
        }
    }

    PoseStreamConfig config;
    int listen_fd = -1;
    int client_fd = -1;
    std::atomic<bool> running { false };
    std::atomic<std::uint64_t> sequence { 0 };

    std::thread accept_thread;
    std::thread writer_thread;

    static constexpr std::size_t kMaxQueued = 512;

    std::mutex mutex;
    std::condition_variable cv;
    std::deque<std::vector<std::uint8_t>> queue;
};

PoseStream::PoseStream(PoseStreamConfig config)
    : impl_(std::make_unique<Impl>(std::move(config)))
{
}

PoseStream::~PoseStream() = default;

void PoseStream::start()
{
    impl_->start();
}

void PoseStream::stop()
{
    impl_->stop();
}

void PoseStream::publish(const sensors::PosePayload& pose, std::int64_t device_time_ns)
{
    impl_->publish(pose, device_time_ns);
}

void PoseStream::publishImu(
    const sensors::ImuPayload& imu, std::int64_t device_time_ns)
{
    impl_->publishImu(imu, device_time_ns);
}

void PoseStream::publishTof(
    const sensors::TofPayload& tof, std::int64_t device_time_ns)
{
    impl_->publishTof(tof, device_time_ns);
}

void PoseStream::publishMapTransform(
    const sensors::MapTransformPayload& tf, std::int64_t device_time_ns)
{
    impl_->publishMapTransform(tf, device_time_ns);
}

void PoseStream::publishMapPoints(
    const std::vector<sensors::MapPointWire>& points, std::int64_t device_time_ns)
{
    impl_->publishMapPoints(points, device_time_ns);
}

void PoseStream::publishElevationGrid(
    const sensors::ElevationGridPayload& grid, std::int64_t device_time_ns)
{
    impl_->publishElevationGrid(grid, device_time_ns);
}

void PoseStream::publishLoopGraph(
    const sensors::LoopGraphPayload& graph, std::int64_t device_time_ns)
{
    impl_->publishLoopGraph(graph, device_time_ns);
}

void PoseStream::publishOccupancyGrid(
    const sensors::OccupancyGridPayload& grid, std::int64_t device_time_ns)
{
    impl_->publishOccupancyGrid(grid, device_time_ns);
}

sensors::TofPayload encodeTofPayload(const flyrat::hardware::TofFrame& frame)
{
    sensors::TofPayload payload;
    payload.sensor_id = static_cast<std::uint8_t>(frame.sensor);
    payload.resolution = static_cast<std::uint8_t>(frame.resolution);
    payload.temperature_c = static_cast<std::int8_t>(frame.silicon_temp_degc);
    const int resolution = frame.resolution > 0 ? frame.resolution : 4;
    const int count = std::min(resolution * resolution,
        static_cast<int>(payload.zones.size()));
    for (int i = 0; i < count; ++i) {
        payload.zones[static_cast<std::size_t>(i)].distance_mm
            = frame.zones[static_cast<std::size_t>(i)].distance_mm;
        payload.zones[static_cast<std::size_t>(i)].target_status
            = frame.zones[static_cast<std::size_t>(i)].target_status;
        payload.zones[static_cast<std::size_t>(i)].nb_target
            = frame.zones[static_cast<std::size_t>(i)].nb_target;
    }
    return payload;
}

} // namespace flyrat::pilot
