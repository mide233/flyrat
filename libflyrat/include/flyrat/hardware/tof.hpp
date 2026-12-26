// SPDX-License-Identifier: MIT
//
// Single downward VL53L5CX (or up to 4 sharing one I2C bus).
//
// Each sensor boots at 0x52. We hold LPn low before probing so any retained
// address is safely recovered and pinned to its fixed slot (0x60 for the
// downward sensor). The reader thread polls data-ready and delivers TofFrame
// snapshots (4x4 @ up to 60 Hz or 8x8 @ up to 15 Hz).
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace flyrat::hardware {

inline constexpr int kTofMaxSensors = 4;
inline constexpr int kTofMaxZones = 64;
// The four sensors are always assigned these 8-bit addresses, in LPn order.
inline constexpr std::array<std::uint16_t, kTofMaxSensors> kTofAddresses {
    0x60, 0x62, 0x64, 0x66
};
// Factory/default address used by every VL53L5CX at power-up.
inline constexpr std::uint16_t kTofDefaultAddress = 0x52;

struct TofZone {
    std::int16_t distance_mm = 0;
    std::uint8_t target_status = 0;
    std::uint8_t nb_target = 0;

    // Betaflight-style validity for VL53L5CX target status: 5 and 9 are the
    // valid ranging codes, everything else is a measurement artefact.
    bool valid() const { return target_status == 5 || target_status == 9; }
};

struct TofFrame {
    int sensor = 0;
    int resolution = 4;
    std::array<TofZone, kTofMaxZones> zones {};
    std::int8_t silicon_temp_degc = 0;
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point stamp;
};

struct TofConfig {
    std::string i2c_device = "/dev/i2c-7";
    // Linux GPIO v2 character device path (e.g. "/dev/gpiochip0").
    // Set empty string to fall back to legacy /sys/class/gpio sysfs.
    std::string gpio_chip = "/dev/gpiochip0";
    int sensor_count = 1;
    // Cubie A7Z wiring: Pin 40 (PB7, line 39) = downward (0x60),
    // Pin 38 (PB8, line 40) = forward (0x62).
    std::array<int, kTofMaxSensors> lpn_gpio { 39, 40, -1, -1 };
    // Optional interrupt lines (Pin 32 PB4 = 36, Pin 36 PB6 = 38).
    // Set use_interrupts=false (default) to poll.
    std::array<int, kTofMaxSensors> int_gpio { 36, 38, -1, -1 };
    int resolution = 4; // 4 or 8
    int ranging_hz = 60; // 4x4 supports 60 Hz; 8x8 is capped at 15 Hz
    int poll_interval_ms = 2;
    bool use_interrupts = false;
};

// 3D point back-projected into the ToF optical frame (x right, y down, z forward
// along the optical axis) from a valid VL53L5CX zone.
struct TofPoint3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Back-projects valid zones of a VL53L5CX frame (4x4 or 8x8) into the ToF
// optical frame using a square rectilinear pinhole FoV (default 45 deg x 45 deg)
// and VL53L5CX's planar Z-depth model: p = (d*tx, d*ty, d).
// Zones outside [min_range_m, max_range_m] or with invalid target_status are
// skipped. Default min_range_m = 0.06 m rejects close chassis/tray occlusions.
std::vector<TofPoint3f> project_tof_points(const TofFrame& frame,
    double fov_deg = 45.0, double min_range_m = 0.06, double max_range_m = 3.5);

struct TofStats {
    std::array<std::uint64_t, kTofMaxSensors> frames {};
    std::array<std::uint64_t, kTofMaxSensors> read_errors {};
    std::array<std::uint32_t, kTofMaxSensors> data_read_size {};
    std::array<std::uint64_t, kTofMaxSensors> read_time_us {};
    std::uint64_t init_errors = 0;
    bool running = false;
};

class TofError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class TofArray {
public:
    explicit TofArray(TofConfig config);
    ~TofArray();

    TofArray(const TofArray&) = delete;
    TofArray& operator=(const TofArray&) = delete;

    // Exports/controls LPn, initialises every sensor, assigns addresses, starts
    // ranging and launches the reader thread. Throws TofError on the first
    // sensor that fails; already-initialised sensors are stopped and all LPn
    // lines are driven low before the exception leaves.
    void start();
    void stop();

    bool running() const;
    std::optional<TofFrame> latest(int sensor) const;
    TofStats stats() const;

    // Runs on the reader thread. It must not block or call stop().
    void set_callback(std::function<void(const TofFrame&)> callback);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace flyrat::hardware
