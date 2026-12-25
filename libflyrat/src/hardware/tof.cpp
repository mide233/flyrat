// SPDX-License-Identifier: MIT
#include "flyrat/hardware/tof.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "flyrat/thread_name.hpp"

extern "C" {
#include "platform.h"
#include "vl53l5cx_api.h"
}

namespace flyrat::hardware {
namespace {

bool write_text(const std::string& path, const std::string& value, std::string& error)
{
    const int fd = ::open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if (fd < 0) {
        error = "open " + path + ": " + std::strerror(errno);
        return false;
    }
    const ssize_t n = ::write(fd, value.data(), value.size());
    ::close(fd);
    if (n != static_cast<ssize_t>(value.size())) {
        error = "write " + path + ": " + std::strerror(errno);
        return false;
    }
    return true;
}

bool ensure_exported(int gpio, std::string& error)
{
    if (gpio < 0) {
        error = "invalid GPIO number";
        return false;
    }
    const std::string base = "/sys/class/gpio/gpio" + std::to_string(gpio);
    if (::access(base.c_str(), F_OK) == 0) {
        return true;
    }
    if (!write_text("/sys/class/gpio/export", std::to_string(gpio), error)) {
        // A concurrent export or a stale sysfs entry is harmless.
        if (::access(base.c_str(), F_OK) != 0) {
            return false;
        }
    }
    for (int i = 0; i < 200; ++i) {
        if (::access(base.c_str(), F_OK) == 0) {
            return true;
        }
        ::usleep(1000);
    }
    error = "GPIO " + std::to_string(gpio) + " did not appear in sysfs";
    return false;
}

void add_address(std::vector<std::uint16_t>& addresses, std::uint16_t address)
{
    if (address < 0x08 || address > 0xEE || (address & 1) != 0) {
        return;
    }
    if (std::find(addresses.begin(), addresses.end(), address) == addresses.end()) {
        addresses.push_back(address);
    }
}

std::uint16_t probe_existing_address(VL53L5CX_Configuration& driver,
    std::uint8_t& last_status, int configured_count)
{
    std::vector<std::uint16_t> candidates;
    add_address(candidates, kTofDefaultAddress);
    for (int i = configured_count; i < kTofMaxSensors; ++i) {
        add_address(candidates, kTofAddresses[i]);
    }

    // A sensor keeps its last address until it is really powered down. Only
    // this sensor's LPn is high here, but the previous sensor can still answer
    // for a short time, so never accept an address that already belongs to one
    // of the configured sensors.
    for (std::uint16_t address = 0x08; address <= 0xEE; address += 2) {
        bool already_configured = false;
        for (int i = 0; i < configured_count; ++i) {
            if (address == kTofAddresses[i]) {
                already_configured = true;
                break;
            }
        }
        if (!already_configured) {
            add_address(candidates, address);
        }
    }

    for (const std::uint16_t address : candidates) {
        driver.platform.address = address;
        std::uint8_t alive = 0;
        last_status = vl53l5cx_is_alive(&driver, &alive);
        if (last_status == 0 && alive != 0) {
            return address;
        }
    }
    return 0;
}

class GpioOutput {
public:
    void reset(std::string chip_path, int number)
    {
        close();
        chip_path_ = std::move(chip_path);
        number_ = number;
    }

    bool init(std::string& error)
    {
        close();
        if (number_ < 0) {
            error = "invalid GPIO number";
            return false;
        }
        if (!chip_path_.empty()) {
            const int chip_fd = ::open(chip_path_.c_str(), O_RDONLY | O_CLOEXEC);
            if (chip_fd < 0) {
                error = "open " + chip_path_ + ": " + std::strerror(errno);
                return false;
            }
            struct gpio_v2_line_request req {};
            req.offsets[0] = static_cast<std::uint32_t>(number_);
            req.num_lines = 1;
            std::strncpy(req.consumer, "flyrat-tof", sizeof(req.consumer) - 1);
            req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
            req.config.num_attrs = 1;
            req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
            req.config.attrs[0].attr.values = 0;
            req.config.attrs[0].mask = 1ULL;
            if (::ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
                error = "GPIO_V2_GET_LINE_IOCTL " + chip_path_ + " line "
                    + std::to_string(number_) + ": " + std::strerror(errno);
                ::close(chip_fd);
                return false;
            }
            ::close(chip_fd);
            fd_ = req.fd;
            return true;
        }
        if (!ensure_exported(number_, error)) {
            return false;
        }
        const std::string base = "/sys/class/gpio/gpio" + std::to_string(number_);
        if (!write_text(base + "/direction", "out", error) || !set(false, error)) {
            return false;
        }
        sysfs_ready_ = true;
        return true;
    }

    bool is_open() const { return fd_ >= 0 || sysfs_ready_; }

    bool set(bool high, std::string& error)
    {
        if (!chip_path_.empty()) {
            if (fd_ < 0) {
                error = "GPIO line " + std::to_string(number_) + " is not open";
                return false;
            }
            struct gpio_v2_line_values vals {};
            vals.mask = 1ULL;
            vals.bits = high ? 1ULL : 0ULL;
            if (::ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals) < 0) {
                error = "GPIO_V2_LINE_SET_VALUES_IOCTL line "
                    + std::to_string(number_) + ": " + std::strerror(errno);
                return false;
            }
            return true;
        }
        const std::string base = "/sys/class/gpio/gpio" + std::to_string(number_);
        return write_text(base + "/value", high ? "1" : "0", error);
    }

    void close()
    {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        sysfs_ready_ = false;
    }

    ~GpioOutput() { close(); }

private:
    std::string chip_path_;
    int number_ = -1;
    int fd_ = -1;
    bool sysfs_ready_ = false;
};

class GpioInput {
public:
    void reset(std::string chip_path, int number)
    {
        close();
        chip_path_ = std::move(chip_path);
        number_ = number;
    }

    bool init(std::string& error)
    {
        close();
        if (number_ < 0) {
            error = "invalid GPIO number";
            return false;
        }
        if (!chip_path_.empty()) {
            const int chip_fd = ::open(chip_path_.c_str(), O_RDONLY | O_CLOEXEC);
            if (chip_fd < 0) {
                error = "open " + chip_path_ + ": " + std::strerror(errno);
                return false;
            }
            struct gpio_v2_line_request req {};
            req.offsets[0] = static_cast<std::uint32_t>(number_);
            req.num_lines = 1;
            std::strncpy(req.consumer, "flyrat-tof-int", sizeof(req.consumer) - 1);
            // A 100 us pulse must not be filtered by debounce.
            req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_FALLING;
            if (::ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0) {
                error = "GPIO_V2_GET_LINE_IOCTL " + chip_path_ + " line "
                    + std::to_string(number_) + ": " + std::strerror(errno);
                ::close(chip_fd);
                return false;
            }
            ::close(chip_fd);
            const int flags = ::fcntl(req.fd, F_GETFL, 0);
            if (flags >= 0) {
                (void)::fcntl(req.fd, F_SETFL, flags | O_NONBLOCK);
            }
            fd_ = req.fd;
            clear();
            return true;
        }
        if (!ensure_exported(number_, error)) {
            return false;
        }
        const std::string base = "/sys/class/gpio/gpio" + std::to_string(number_);
        if (!write_text(base + "/direction", "in", error)) {
            return false;
        }
        // A 100 us pulse must not be filtered by debounce.
        if (!write_text(base + "/edge", "falling", error)) {
            return false;
        }
        fd_ = ::open((base + "/value").c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd_ < 0) {
            error = "open " + base + "/value: " + std::strerror(errno);
            return false;
        }
        clear();
        return true;
    }

    int fd() const { return fd_; }
    short poll_events() const { return chip_path_.empty() ? POLLPRI : POLLIN; }

    void clear()
    {
        if (fd_ < 0) {
            return;
        }
        if (!chip_path_.empty()) {
            struct gpio_v2_line_event event {};
            while (::read(fd_, &event, sizeof(event)) > 0) {
            }
            return;
        }
        (void)::lseek(fd_, 0, SEEK_SET);
        char buffer[8];
        while (::read(fd_, buffer, sizeof(buffer)) > 0) {
        }
    }

    void close()
    {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    ~GpioInput() { close(); }

private:
    std::string chip_path_;
    int number_ = -1;
    int fd_ = -1;
};

const char* status_name(std::uint8_t status)
{
    switch (status) {
    case 0:
        return "ok";
    case 1:
        return "timeout";
    case 2:
        return "corrupted frame";
    case 3:
        return "crc";
    case 4:
        return "xtalk";
    default:
        return "error";
    }
}

} // namespace

struct TofArray::Impl {
    struct Device {
        VL53L5CX_Configuration driver {};
        VL53L5CX_ResultsData results {};
        bool initialized = false;
        bool ranging = false;
        std::uint64_t sequence = 0;
    };

    explicit Impl(TofConfig cfg)
        : config(std::move(cfg))
    {
        for (int i = 0; i < kTofMaxSensors; ++i) {
            lpn[i].reset(config.gpio_chip, config.lpn_gpio[i]);
            interrupt[i].reset(config.gpio_chip, config.int_gpio[i]);
        }
    }

    ~Impl() { stop(); }

    void cleanup()
    {
        for (auto& device : devices) {
            if (device.ranging) {
                (void)vl53l5cx_stop_ranging(&device.driver);
                device.ranging = false;
            }
            if (device.initialized) {
                (void)vl53l5cx_comms_close(&device.driver.platform);
                device.initialized = false;
            }
        }
        for (int i = 0; i < kTofMaxSensors; ++i) {
            if (lpn[i].is_open()) {
                std::string ignored;
                (void)lpn[i].set(false, ignored);
            }
            lpn[i].close();
            interrupt[i].close();
        }
    }

    [[noreturn]] void fail(int sensor, const char* step, std::uint8_t status)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            ++init_errors;
        }
        cleanup();
        throw TofError("ToF sensor " + std::to_string(sensor) + " " + step
            + " failed (" + status_name(status) + ", status "
            + std::to_string(static_cast<unsigned>(status)) + ")");
    }

    void start()
    {
        if (running.load()) {
            return;
        }
        if (config.sensor_count < 1 || config.sensor_count > kTofMaxSensors) {
            throw TofError("sensor_count must be 1..4");
        }
        if (config.resolution != 4 && config.resolution != 8) {
            throw TofError("resolution must be 4 or 8");
        }
        const int max_hz = config.resolution == 4 ? 60 : 15;
        if (config.ranging_hz <= 0 || config.ranging_hz > max_hz) {
            throw TofError("ranging_hz must be 1.." + std::to_string(max_hz));
        }
        std::string error;
        for (int i = 0; i < kTofMaxSensors; ++i) {
            if (i < config.sensor_count) {
                if (!lpn[i].init(error)) {
                    cleanup();
                    throw TofError("LPn GPIO " + std::to_string(config.lpn_gpio[i]) + ": " + error);
                }
            } else if (config.lpn_gpio[i] >= 0) {
                // Hold physically connected unused sensors in LPn low so they
                // cannot collide at the factory 0x52 address during bring-up.
                std::string unused_err;
                if (!lpn[i].init(unused_err)) {
                    std::fprintf(stderr,
                        "ToF warning: could not silence unused LPn GPIO %d: %s\n",
                        config.lpn_gpio[i], unused_err.c_str());
                }
            }
        }
        // All sensors boot at 0x52. Keep every LPn low until it is that
        // sensor's turn, otherwise the bus has multiple devices at one address.
        for (int i = 0; i < kTofMaxSensors; ++i) {
            if (lpn[i].is_open()) {
                std::string ignored;
                (void)lpn[i].set(false, ignored);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        for (int i = 0; i < config.sensor_count; ++i) {
            if (!lpn[i].set(true, error)) {
                cleanup();
                throw TofError("LPn GPIO " + std::to_string(config.lpn_gpio[i]) + ": " + error);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));

            auto& device = devices[i];
            std::memset(&device.driver, 0, sizeof(device.driver));
            device.driver.platform.i2c_bus = config.i2c_device.c_str();

            if (vl53l5cx_comms_init(&device.driver.platform) != 0) {
                fail(i, "I2C open", 255);
            }
            device.initialized = true;

            std::uint8_t last_status = 255;
            const std::uint16_t current_address =
                probe_existing_address(device.driver, last_status, i);
            if (current_address == 0) {
                fail(i, "is_alive", last_status);
            }
            if (current_address != kTofDefaultAddress) {
                std::fprintf(stderr, "ToF sensor %d found at 0x%02X\n",
                    i, current_address);
            }

            std::uint8_t status = vl53l5cx_init(&device.driver);
            if (status != 0) {
                fail(i, "init", status);
            }

            if (kTofAddresses[i] != current_address) {
                status = vl53l5cx_set_i2c_address(&device.driver, kTofAddresses[i]);
                if (status != 0) {
                    fail(i, "set_i2c_address", status);
                }
                std::uint8_t alive = 0;
                status = vl53l5cx_is_alive(&device.driver, &alive);
                if (status != 0 || alive == 0) {
                    fail(i, "is_alive_after_address_change", status);
                }
            }

            status = vl53l5cx_set_resolution(&device.driver,
                config.resolution == 4 ? VL53L5CX_RESOLUTION_4X4 : VL53L5CX_RESOLUTION_8X8);
            if (status != 0) {
                fail(i, "set_resolution", status);
            }

            // A fresh module can come up with a longer integration time (and
            // therefore a lower frame rate). Pin it to 5 ms so 4x4 can reach
            // 60 Hz; 8x8 still runs at its 15 Hz ceiling.
            status = vl53l5cx_set_integration_time_ms(&device.driver, 5);
            if (status != 0) {
                fail(i, "set_integration_time_ms", status);
            }

            status = vl53l5cx_set_ranging_frequency_hz(
                &device.driver, static_cast<std::uint8_t>(config.ranging_hz));
            if (status != 0) {
                fail(i, "set_ranging_frequency_hz", status);
            }

            status = vl53l5cx_start_ranging(&device.driver);
            if (status != 0) {
                fail(i, "start_ranging", status);
            }
            device.ranging = true;

            // Keep only the sensor being configured visible on the bus. This
            // is what makes probing for a retained address safe: otherwise a
            // previously configured sensor at 0x60/0x62/... can answer for the
            // next sensor and get its address changed by mistake.
            if (i + 1 < config.sensor_count) {
                std::string lpn_error;
                if (!lpn[i].set(false, lpn_error)) {
                    fail(i, "LPn low", 255);
                }
                // Give the just-configured sensor time to stop driving the bus
                // before the next LPn is released. Without this, a probe can
                // still see the previous sensor at its new address.
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
        }

        // All sensors have their final address; re-enable I2C on every LPn.
        for (int i = 0; i < config.sensor_count; ++i) {
            if (!lpn[i].set(true, error)) {
                cleanup();
                throw TofError("LPn GPIO " + std::to_string(config.lpn_gpio[i]) +
                    ": " + error);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));

        if (config.use_interrupts) {
            for (int i = 0; i < config.sensor_count; ++i) {
                if (config.int_gpio[i] < 0) {
                    continue;
                }
                if (!interrupt[i].init(error)) {
                    cleanup();
                    throw TofError("INT GPIO " + std::to_string(config.int_gpio[i]) + ": " + error);
                }
            }
        }

        running.store(true);
        reader = std::thread([this]() { reader_loop(); });
    }

    void stop()
    {
        const bool was_running = running.exchange(false);
        if (was_running && reader.joinable()) {
            reader.join();
        } else if (reader.joinable()) {
            reader.join();
        }
        cleanup();
    }

    void reader_loop()
    {
        setThreadName("tof-reader");
        pinThreadForRole(ThreadRole::kSensorIo);
        std::vector<struct pollfd> fds;
        std::vector<int> fds_sensor;
        if (config.use_interrupts) {
            for (int i = 0; i < config.sensor_count; ++i) {
                if (interrupt[i].fd() >= 0) {
                    fds.push_back({ interrupt[i].fd(), interrupt[i].poll_events(), 0 });
                    fds_sensor.push_back(i);
                }
            }
        }

        while (running.load()) {
            if (!fds.empty()) {
                const int rc = ::poll(fds.data(), fds.size(), config.poll_interval_ms);
                if (rc > 0) {
                    for (std::size_t k = 0; k < fds.size(); ++k) {
                        if ((fds[k].revents & (POLLIN | POLLPRI | POLLERR)) != 0) {
                            interrupt[fds_sensor[k]].clear();
                        }
                    }
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(config.poll_interval_ms));
            }

            for (int i = 0; i < config.sensor_count; ++i) {
                read_sensor(i);
            }
        }
    }

    void read_sensor(int index)
    {
        auto& device = devices[index];
        const auto read_start = std::chrono::steady_clock::now();
        std::uint8_t ready = 0;
        std::uint8_t status = vl53l5cx_check_data_ready(&device.driver, &ready);
        if (status != 0) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                ++read_errors[index];
            }
            return;
        }
        if (ready == 0) {
            return;
        }

        status = vl53l5cx_get_ranging_data(&device.driver, &device.results);
        if (status != 0) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                ++read_errors[index];
            }
            return;
        }
        const auto read_done = std::chrono::steady_clock::now();

        TofFrame frame;
        frame.sensor = index;
        frame.resolution = config.resolution;
        frame.silicon_temp_degc = device.results.silicon_temp_degc;
        frame.sequence = ++device.sequence;
        frame.stamp = std::chrono::steady_clock::now();
        const int zone_count = config.resolution * config.resolution;
        for (int zone = 0; zone < zone_count; ++zone) {
            frame.zones[zone].distance_mm = device.results.distance_mm[zone];
            frame.zones[zone].target_status = device.results.target_status[zone];
            frame.zones[zone].nb_target = device.results.nb_target_detected[zone];
        }

        std::function<void(const TofFrame&)> callback;
        {
            std::lock_guard<std::mutex> lock(mutex);
            latest[index] = frame;
            ++frames[index];
            read_time_us[index] += static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(read_done - read_start)
                    .count());
        }
        {
            std::lock_guard<std::mutex> lock(callback_mutex);
            callback = callback_;
        }
        if (callback) {
            callback(frame);
        }
    }

    TofConfig config;
    std::array<Device, kTofMaxSensors> devices;
    std::array<GpioOutput, kTofMaxSensors> lpn;
    std::array<GpioInput, kTofMaxSensors> interrupt;
    std::thread reader;
    std::atomic<bool> running { false };

    mutable std::mutex mutex;
    std::array<std::optional<TofFrame>, kTofMaxSensors> latest;
    std::array<std::uint64_t, kTofMaxSensors> frames {};
    std::array<std::uint64_t, kTofMaxSensors> read_errors {};
    std::array<std::uint64_t, kTofMaxSensors> read_time_us {};
    std::uint64_t init_errors = 0;

    std::mutex callback_mutex;
    std::function<void(const TofFrame&)> callback_;
};

TofArray::TofArray(TofConfig config)
    : impl_(std::make_unique<Impl>(std::move(config)))
{
}

TofArray::~TofArray() = default;

void TofArray::start() { impl_->start(); }
void TofArray::stop() { impl_->stop(); }

bool TofArray::running() const { return impl_->running.load(); }

TofStats TofArray::stats() const
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    TofStats out;
    out.frames = impl_->frames;
    out.read_errors = impl_->read_errors;
    out.read_time_us = impl_->read_time_us;
    for (int i = 0; i < kTofMaxSensors; ++i) {
        out.data_read_size[i] = impl_->devices[i].driver.data_read_size;
    }
    out.init_errors = impl_->init_errors;
    out.running = impl_->running.load();
    return out;
}

std::optional<TofFrame> TofArray::latest(int sensor) const
{
    if (sensor < 0 || sensor >= kTofMaxSensors) {
        return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->latest[sensor];
}

void TofArray::set_callback(std::function<void(const TofFrame&)> callback)
{
    std::lock_guard<std::mutex> lock(impl_->callback_mutex);
    impl_->callback_ = std::move(callback);
}

std::vector<TofPoint3f> project_tof_points(const TofFrame& frame,
    double fov_deg, double min_range_m, double max_range_m)
{
    std::vector<TofPoint3f> points;
    const int n = frame.resolution;
    if ((n != 4 && n != 8) || fov_deg <= 0.0 || fov_deg >= 170.0) {
        return points;
    }
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double half_tan = std::tan(0.5 * fov_deg * kDegToRad);
    points.reserve(static_cast<std::size_t>(n * n));

    for (int row = 0; row < n; ++row) {
        const double ny = ((static_cast<double>(row) + 0.5) / static_cast<double>(n) - 0.5) * 2.0;
        const double ty = ny * half_tan;
        for (int col = 0; col < n; ++col) {
            const int idx = row * n + col;
            const auto& zone = frame.zones[static_cast<std::size_t>(idx)];
            if (!zone.valid() || zone.nb_target == 0) {
                continue;
            }
            const double depth_m = static_cast<double>(zone.distance_mm) * 1e-3;
            if (depth_m < min_range_m || depth_m > max_range_m) {
                continue;
            }
            const double nx = ((static_cast<double>(col) + 0.5) / static_cast<double>(n) - 0.5) * 2.0;
            const double tx = nx * half_tan;
            // VL53L5CX reports radial/planar distance along the zone; project
            // along the unit ray direction so z stays consistent with depth_m
            // near the optical axis and accounts for off-axis angle cleanly.
            const double inv_norm = 1.0 / std::sqrt(1.0 + tx * tx + ty * ty);
            TofPoint3f pt;
            pt.x = static_cast<float>(depth_m * tx * inv_norm);
            pt.y = static_cast<float>(depth_m * ty * inv_norm);
            pt.z = static_cast<float>(depth_m * inv_norm);
            points.push_back(pt);
        }
    }
    return points;
}

} // namespace flyrat::hardware
