// SPDX-License-Identifier: MIT
//
// Raw MJPEG capture for the downward-facing OV9281 USB monochrome camera.
//
// The source captures native MJPEG frames without decoding. On the RK3566,
// flyrat_pilot decodes the Y plane via Rockchip MPP (or OpenCV fallback),
// while flyrat_sensor_forwarder and flyrat_raw_recorder stream/record the
// compressed MJPEG payload directly.
//
// The capture rate is requested at the highest rate the camera reports for
// the configured mode (e.g., 210 fps for 640x400, 120 fps for 1280x800) so
// that exposure time stays bounded; frames above `fps` are dropped before
// copying the JPEG payload.
#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace flyrat::hardware {

struct MonoJpegConfig {
    std::string device = "/dev/flyrat_cam_down";
    int width = 640;
    int height = 400;
    // Delivered frames per second. Captured frames above this rate are
    // dropped before copying the JPEG payload. Must be positive.
    int fps = 30;
    // Requested V4L2 capture rate. 0 selects the highest rate the camera
    // reports for the configured resolution.
    int capture_fps = 0;
    int buffer_count = 4;
};

struct MonoJpegFrame {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> jpeg;
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point stamp;
};

struct MonoJpegStats {
    std::uint64_t frames = 0;
    std::uint64_t dropped = 0;
    std::uint64_t errors = 0;
    // Frames skipped by the delivery-rate throttle (not driver drops).
    std::uint64_t throttled = 0;
    double fps = 0.0;
    // Capture rate negotiated with V4L2 (typically the sensor maximum).
    double capture_fps = 0.0;
    int width = 0;
    int height = 0;
    bool running = false;
};

class MonoJpegError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class MonoJpegSource {
public:
    explicit MonoJpegSource(MonoJpegConfig config);
    ~MonoJpegSource();

    MonoJpegSource(const MonoJpegSource&) = delete;
    MonoJpegSource& operator=(const MonoJpegSource&) = delete;

    void start();
    void stop();

    bool running() const;
    std::optional<MonoJpegFrame> latest() const;
    // Moves the newest frame out without copying the JPEG payload.
    std::optional<MonoJpegFrame> takeLatest();
    MonoJpegStats stats() const;

    // Runs on the capture thread. Must not block or call stop().
    void set_callback(std::function<void(const MonoJpegFrame&)> callback);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::hardware
