// SPDX-License-Identifier: MIT
//
// On-vehicle SLAM runtime.
//
// The pilot decodes the side-by-side MJPEG stream locally, converts the MSP IMU
// stream with the same calibration as the host sensor receiver, runs SchurVINS
// and streams body poses over TCP. The host bridge publishes them as ROS 2
// odometry, path and TF so Foxglove can display the vehicle pose.
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "benchmark_monitor.hpp"
#include "control/velocity_controller.hpp"
#include "flyrat/hardware/mpp_jpeg_decoder.hpp"
#include "flyrat/hardware/serial_transport.hpp"
#include "flyrat/hardware/stereo_jpeg_source.hpp"
#include "flyrat/estimation/tof_height.hpp"
#include "flyrat/estimation/vertical_corrector.hpp"
#include "flyrat/hardware/tof.hpp"
#include "flyrat/msp_interact.hpp"
#include "flyrat/odometry/odometry.hpp"
#include "flyrat/thread_name.hpp"

#include "slam/imu_converter.hpp"
#include "slam/pose_stream.hpp"
#include "sensor_bag.hpp"

namespace {

using Clock = std::chrono::steady_clock;
using flyrat::pilot::BagReader;
using flyrat::pilot::BagRecord;
using flyrat::pilot::BagWriter;

std::atomic<bool> g_stop { false };
std::atomic<bool> g_reset { false };

void handleSignal(int signal)
{
    if (signal == SIGINT || signal == SIGTERM) {
        g_stop = true;
    } else if (signal == SIGUSR1) {
        g_reset = true;
    }
}

struct Options {
    std::string camera_config
        = "/workspaces/flyrat/libflyrat/configs/camera/uvc_640x480.yaml";
    std::string imu_config
        = "/workspaces/flyrat/flyrat_play/ros2_ws/src/flyrat_sensors/config/"
          "imu_intrinsics.yaml";
    std::string msp_device = "/dev/ttyS3";
    int msp_baud = 921600;
    int msp_raw_rc_hz = 50;
    bool tof = false;
    std::string tof_i2c = "/dev/i2c-2";
    int tof_hz = 60;
    double tof_lever_z = 0.0;
    double tof_delay_ms = 0.0;
    double vertical_kz = 0.25;
    double vertical_kv = 0.8;
    std::string camera_device = "/dev/video10";
    int width = 1280;
    int height = 480;
    int fps = 25;
    std::string decode = "cpu";
    std::string pose_address = "127.0.0.1";
    int pose_port = 5001;
    std::string trajectory = "/tmp/flyrat_pilot.tum";
    double imu_lookahead = 0.010;
    double imu_history = 0.1;
    int opencv_threads = 2;
    double warmup_s = 1.0;
    int max_frames = 0;
    std::string trace_dir;
    std::string record_dir;
    std::string replay_dir;
    std::string velocity_log;
    bool control = false;
    bool control_dry_run = false;
    std::string control_stage = "alt";
    double hover_throttle = 0.5;
    double control_max_speed = 1.0;
    double control_max_climb = 0.8;
    double control_max_tilt = 20.0;
    double control_min_height = 0.2;
    double control_pitch_sign = 1.0;
    double control_roll_sign = 1.0;
    std::string control_log;
    int control_rate_hz = 50;
    bool control_ignore_armed = false;
    int benchmark_seconds = 0;
    std::string benchmark_dir;
    double benchmark_interval_s = 1.0;
    bool check_config = false;
};

struct ControlState {
    bool vio_valid = false;
    bool msp_active = false;
    bool msp_valid = false;
    bool armed = false;
    bool fc_attitude_valid = false;
    bool have_body_attitude = false;
    double yaw_rad = 0.0;
    double corrected_vz = 0.0;
    bool vertical_valid = false;
    double fc_roll_rad = 0.0;
    double fc_pitch_rad = 0.0;
    double fc_yaw_rad = 0.0;
    Eigen::Vector3d velocity_world = Eigen::Vector3d::Zero();
    Eigen::Quaterniond body_to_world = Eigen::Quaterniond::Identity();
    std::array<std::uint16_t, 16> raw_rc {};
    double raw_rc_stamp_s = 0.0;
    double status_stamp_s = 0.0;
    double attitude_stamp_s = 0.0;
    double vio_stamp_s = 0.0;
};

struct ControlSnapshot {
    std::mutex mutex;
    ControlState state;
};

void printUsage(const char* program)
{
    std::cout
        << "Usage: " << program << " [options]\n"
        << "  --camera-config PATH   stereo calibration YAML\n"
        << "  --imu-config PATH      IMU scale/misalignment YAML\n"
        << "  --msp-device DEV       flight controller serial device\n"
        << "  --msp-baud BAUD        MSP baud rate (default 921600)\n"
        << "  --msp-raw-rc-hz HZ     pre-override RC poll rate (default 50, 0 off)\n"
        << "  --tof                  record the four VL53L5CX sensors (owns i2c-2;\n"
        << "                         stop flyrat_sensor_forwarder first)\n"
        << "  --tof-i2c DEV          ToF I2C device (default /dev/i2c-2)\n"
        << "  --tof-hz HZ            ToF ranging rate, 4x4 only (default 60)\n"
        << "  --tof-lever-z M        ToF sensor z in body frame, down negative\n"
        << "  --tof-delay-ms MS      ToF timestamp delay (default 0)\n"
        << "  --vertical-kz K        height error to z gain (default 0.25)\n"
        << "  --vertical-kv K        height error to vz gain (default 0.8)\n"
        << "  --velocity-log PATH    write per-frame velocity CSV\n"
        << "  --control              enable VIO/ToF velocity hold (default off)\n"
        << "  --control-dry-run      compute control but do not send MSP RC\n"
        << "  --control-stage MODE   alt, forward, or full (default alt)\n"
        << "  --hover-throttle X     hover throttle 0..1 (default 0.5)\n"
        << "  --max-speed MPS        horizontal speed limit (default 1.0)\n"
        << "  --max-climb MPS        vertical speed limit (default 0.8)\n"
        << "  --max-tilt DEG         tilt limit (default 20)\n"
        << "  --min-height M         minimum ToF height (default 0.2)\n"
        << "  --pitch-sign S         pitch output sign, +1 or -1 (default +1)\n"
        << "  --roll-sign S          roll output sign, +1 or -1 (default +1)\n"
        << "  --control-log PATH     write control CSV to PATH\n"
        << "  --control-rate HZ      control loop rate (default 50)\n"
        << "  --control-ignore-armed bench only: ignore MSP armed flag\n"
        << "  --benchmark-seconds N  stop after N seconds of SLAM (0 disables)\n"
        << "  --benchmark-dir DIR    write benchmark_system/threads CSVs to DIR\n"
        << "  --benchmark-interval S system sample interval (default 1.0 s)\n"
        << "  --camera-device DEV    V4L2 MJPEG device (default /dev/video10)\n"
        << "  --width N              side-by-side width (default 1280)\n"
        << "  --height N             image height (default 480)\n"
        << "  --fps N                delivered camera frame rate (default 25);\n"
        << "                         capture always runs at the sensor maximum\n"
        << "  --decode MODE          MJPEG decoder: cpu (default) or mpp\n"
        << "  --pose-address ADDR    pose stream listen address\n"
        << "  --pose-port PORT       pose stream port (default 5001)\n"
        << "  --trajectory PATH      TUM output, empty disables\n"
        << "  --imu-lookahead SEC    IMU samples after each frame (default 0.010)\n"
        << "  --imu-history SEC      IMU history for the first frame (default 0.1)\n"
        << "  --opencv-threads N     OpenCV worker threads (default 2)\n"
        << "  --warmup SEC           drop camera frames before SLAM starts (default 1.0)\n"
        << "  --max-frames N         stop after N processed frames (testing)\n"
        << "  --trace DIR            write per-frame timing CSVs to DIR\n"
        << "  --record DIR           record camera JPEG + IMU into DIR\n"
        << "  --replay DIR           replay a recorded DIR instead of camera/MSP\n"
        << "  --check-config         validate calibration files and exit\n";
}

Options parseOptions(int argc, char** argv)
{
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](const char* name) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(std::string(name) + " requires a value");
            }
            return argv[++i];
        };
        if (arg == "--camera-config") {
            options.camera_config = value("--camera-config");
        } else if (arg == "--imu-config") {
            options.imu_config = value("--imu-config");
        } else if (arg == "--msp-device") {
            options.msp_device = value("--msp-device");
        } else if (arg == "--msp-baud") {
            options.msp_baud = std::stoi(value("--msp-baud"));
        } else if (arg == "--msp-raw-rc-hz") {
            options.msp_raw_rc_hz = std::stoi(value("--msp-raw-rc-hz"));
        } else if (arg == "--tof") {
            options.tof = true;
        } else if (arg == "--tof-i2c") {
            options.tof_i2c = value("--tof-i2c");
        } else if (arg == "--tof-hz") {
            options.tof_hz = std::stoi(value("--tof-hz"));
        } else if (arg == "--tof-lever-z") {
            options.tof_lever_z = std::stod(value("--tof-lever-z"));
        } else if (arg == "--tof-delay-ms") {
            options.tof_delay_ms = std::stod(value("--tof-delay-ms"));
        } else if (arg == "--vertical-kz") {
            options.vertical_kz = std::stod(value("--vertical-kz"));
        } else if (arg == "--vertical-kv") {
            options.vertical_kv = std::stod(value("--vertical-kv"));
        } else if (arg == "--velocity-log") {
            options.velocity_log = value("--velocity-log");
        } else if (arg == "--control") {
            options.control = true;
        } else if (arg == "--control-dry-run") {
            options.control_dry_run = true;
        } else if (arg == "--control-stage") {
            options.control_stage = value("--control-stage");
        } else if (arg == "--hover-throttle") {
            options.hover_throttle = std::stod(value("--hover-throttle"));
        } else if (arg == "--max-speed") {
            options.control_max_speed = std::stod(value("--max-speed"));
        } else if (arg == "--max-climb") {
            options.control_max_climb = std::stod(value("--max-climb"));
        } else if (arg == "--max-tilt") {
            options.control_max_tilt = std::stod(value("--max-tilt"));
        } else if (arg == "--min-height") {
            options.control_min_height = std::stod(value("--min-height"));
        } else if (arg == "--pitch-sign") {
            options.control_pitch_sign = std::stod(value("--pitch-sign"));
        } else if (arg == "--roll-sign") {
            options.control_roll_sign = std::stod(value("--roll-sign"));
        } else if (arg == "--control-log") {
            options.control_log = value("--control-log");
        } else if (arg == "--control-rate") {
            options.control_rate_hz = std::stoi(value("--control-rate"));
        } else if (arg == "--control-ignore-armed") {
            options.control_ignore_armed = true;
        } else if (arg == "--benchmark-seconds") {
            options.benchmark_seconds = std::stoi(value("--benchmark-seconds"));
        } else if (arg == "--benchmark-dir") {
            options.benchmark_dir = value("--benchmark-dir");
        } else if (arg == "--benchmark-interval") {
            options.benchmark_interval_s = std::stod(value("--benchmark-interval"));
        } else if (arg == "--camera-device") {
            options.camera_device = value("--camera-device");
        } else if (arg == "--width") {
            options.width = std::stoi(value("--width"));
        } else if (arg == "--height") {
            options.height = std::stoi(value("--height"));
        } else if (arg == "--fps") {
            options.fps = std::stoi(value("--fps"));
        } else if (arg == "--decode") {
            options.decode = value("--decode");
        } else if (arg == "--pose-address") {
            options.pose_address = value("--pose-address");
        } else if (arg == "--pose-port") {
            options.pose_port = std::stoi(value("--pose-port"));
        } else if (arg == "--trajectory") {
            options.trajectory = value("--trajectory");
        } else if (arg == "--imu-lookahead") {
            options.imu_lookahead = std::stod(value("--imu-lookahead"));
        } else if (arg == "--imu-history") {
            options.imu_history = std::stod(value("--imu-history"));
        } else if (arg == "--opencv-threads") {
            options.opencv_threads = std::stoi(value("--opencv-threads"));
        } else if (arg == "--warmup") {
            options.warmup_s = std::stod(value("--warmup"));
        } else if (arg == "--max-frames") {
            options.max_frames = std::stoi(value("--max-frames"));
        } else if (arg == "--trace") {
            options.trace_dir = value("--trace");
        } else if (arg == "--record") {
            options.record_dir = value("--record");
        } else if (arg == "--replay") {
            options.replay_dir = value("--replay");
        } else if (arg == "--check-config") {
            options.check_config = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            std::exit(0);
        } else {
            throw std::runtime_error("unknown option: " + arg);
        }
    }
    if (options.width <= 0 || options.height <= 0 || (options.width % 2) != 0) {
        throw std::runtime_error("width must be positive and even");
    }
    if (options.fps <= 0 || options.pose_port <= 0 || options.pose_port > 65535) {
        throw std::runtime_error("invalid fps or pose port");
    }
    if (options.decode != "cpu" && options.decode != "mpp") {
        throw std::runtime_error("decode must be 'cpu' or 'mpp'");
    }
    if (options.msp_raw_rc_hz < 0 || options.msp_raw_rc_hz > 100) {
        throw std::runtime_error("msp raw RC rate must be between 0 and 100 Hz");
    }
    if (options.tof_i2c.empty()) {
        throw std::runtime_error("--tof-i2c requires a device path");
    }
    if (options.tof_hz < 1 || options.tof_hz > 60) {
        throw std::runtime_error("ToF rate must be between 1 and 60 Hz at 4x4");
    }
    if (options.tof_delay_ms < 0.0) {
        throw std::runtime_error("ToF delay must be non-negative");
    }
    if (options.vertical_kz < 0.0 || options.vertical_kv < 0.0) {
        throw std::runtime_error("vertical gains must be non-negative");
    }
    if (options.control_stage != "alt" && options.control_stage != "forward" &&
        options.control_stage != "full") {
        throw std::runtime_error("control stage must be alt, forward, or full");
    }
    if (options.hover_throttle <= 0.0 || options.hover_throttle >= 1.0) {
        throw std::runtime_error("hover throttle must be between 0 and 1");
    }
    if (options.control_max_speed <= 0.0 || options.control_max_climb <= 0.0) {
        throw std::runtime_error("control speed limits must be positive");
    }
    if (options.control_max_tilt <= 0.0 || options.control_max_tilt > 80.0) {
        throw std::runtime_error("control tilt must be between 0 and 80 degrees");
    }
    if (options.control_min_height < 0.0) {
        throw std::runtime_error("minimum height must be non-negative");
    }
    if (options.control_pitch_sign != 1.0 && options.control_pitch_sign != -1.0) {
        throw std::runtime_error("pitch sign must be +1 or -1");
    }
    if (options.control_roll_sign != 1.0 && options.control_roll_sign != -1.0) {
        throw std::runtime_error("roll sign must be +1 or -1");
    }
    if (options.control_rate_hz < 10 || options.control_rate_hz > 100) {
        throw std::runtime_error("control rate must be between 10 and 100 Hz");
    }
    if (options.control && !options.replay_dir.empty()) {
        throw std::runtime_error("control is only supported with live MSP");
    }
    if (options.benchmark_seconds < 0) {
        throw std::runtime_error("benchmark seconds must be non-negative");
    }
    if (!(options.benchmark_interval_s > 0.0)
        || options.benchmark_interval_s > 60.0) {
        throw std::runtime_error("benchmark interval must be in (0, 60]");
    }
    if (!options.record_dir.empty() && !options.replay_dir.empty()) {
        throw std::runtime_error("--record and --replay are mutually exclusive");
    }
    if (options.imu_lookahead < 0.0 || options.imu_lookahead > 0.1
        || options.imu_history <= 0.0) {
        throw std::runtime_error("invalid IMU lookahead/history");
    }
    if (options.opencv_threads < 1 || options.opencv_threads > 8) {
        throw std::runtime_error("opencv threads must be between 1 and 8");
    }
    if (options.warmup_s < 0.0 || options.warmup_s > 5.0) {
        throw std::runtime_error("warmup must be between 0 and 5 seconds");
    }
    return options;
}

double processCpuTimeSeconds()
{
    timespec value {};
    if (::clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &value) != 0) {
        return 0.0;
    }
    return static_cast<double>(value.tv_sec)
        + static_cast<double>(value.tv_nsec) * 1e-9;
}

// Maps CLOCK_MONOTONIC timestamps (MSP and V4L2) to Unix-epoch seconds. The
// offset is sampled once: both clocks come from the same kernel oscillator, so
// drift over a flight is far below the camera/IMU tolerances.
class ClockMapper {
public:
    ClockMapper()
    {
        const auto now = Clock::now().time_since_epoch();
        const auto wall = std::chrono::system_clock::now().time_since_epoch();
        offset_s_ = std::chrono::duration<double>(wall - now).count();
    }

    double toEpoch(Clock::time_point stamp) const
    {
        return std::chrono::duration<double>(stamp.time_since_epoch()).count() + offset_s_;
    }

private:
    double offset_s_ = 0.0;
};

class ImuBuffer {
public:
    void push(const flyrat::odometry::ImuSample& sample)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            samples_.push_back(sample);
            while (!samples_.empty()
                && samples_.front().timestamp < sample.timestamp - 5.0) {
                samples_.pop_front();
            }
        }
        cv_.notify_all();
    }

    bool waitFor(double timestamp, std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, timeout, [&] {
            return !samples_.empty() && samples_.back().timestamp > timestamp;
        });
    }

    std::vector<flyrat::odometry::ImuSample> collect(double begin, double end) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<flyrat::odometry::ImuSample> result;
        for (const auto& sample : samples_) {
            if (sample.timestamp > begin && sample.timestamp <= end) {
                result.push_back(sample);
            }
        }
        return result;
    }

    std::size_t size() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return samples_.size();
    }

    double latest() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return samples_.empty() ? -1.0 : samples_.back().timestamp;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<flyrat::odometry::ImuSample> samples_;
};

struct FramePacket {
    // The MPP decoder owns the NV12/NV16 luma plane, the CPU fallback owns a
    // cv::Mat. left/right are strided views into one of them; keeping the
    // owner alive keeps those views valid in the queue.
    std::shared_ptr<std::vector<std::uint8_t>> storage;
    cv::Mat owner;
    cv::Mat left;
    cv::Mat right;
    double stamp_s = 0.0;
    std::uint64_t sequence = 0;
    Clock::time_point decoded_at {};
    double decode_ms = 0.0;
};

class FrameBuffer {
public:
    void push(FramePacket packet)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ = std::move(packet);
            ++received_;
        }
        cv_.notify_all();
    }

    std::optional<FramePacket> takeLatest()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!latest_) {
            return std::nullopt;
        }
        auto packet = std::move(*latest_);
        latest_.reset();
        return packet;
    }

    std::uint64_t received() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return received_;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::optional<FramePacket> latest_;
    std::uint64_t received_ = 0;
};

// Per-frame latency samples used by --trace. Percentiles are computed at exit
// because the pilot leaves with std::_Exit(0) and never runs destructors.
struct TraceSamples {
    std::vector<double> values;

    void add(double value) { values.push_back(value); }

    double percentile(double fraction) const
    {
        if (values.empty()) {
            return 0.0;
        }
        std::vector<double> sorted = values;
        std::sort(sorted.begin(), sorted.end());
        const double position = fraction * static_cast<double>(sorted.size() - 1);
        const auto lower = static_cast<std::size_t>(position);
        const auto upper = std::min(lower + 1, sorted.size() - 1);
        const double weight = position - static_cast<double>(lower);
        return sorted[lower] * (1.0 - weight) + sorted[upper] * weight;
    }

    double mean() const
    {
        if (values.empty()) {
            return 0.0;
        }
        double sum = 0.0;
        for (double value : values) {
            sum += value;
        }
        return sum / static_cast<double>(values.size());
    }

    double standard_deviation() const
    {
        if (values.size() < 2) {
            return 0.0;
        }
        const double average = mean();
        double sum = 0.0;
        for (double value : values) {
            const double delta = value - average;
            sum += delta * delta;
        }
        return std::sqrt(sum / static_cast<double>(values.size() - 1));
    }

    double maximum() const
    {
        return values.empty() ? 0.0 : *std::max_element(values.begin(), values.end());
    }
};

struct TraceRow {
    std::uint64_t sequence = 0;
    double stamp_s = 0.0;
    double queue_ms = 0.0;
    double decode_ms = 0.0;
    double imu_wait_ms = 0.0;
    double collect_ms = 0.0;
    double track_ms = 0.0;
    double tof_ms = 0.0;
    double vertical_ms = 0.0;
    double pose_ms = 0.0;
    double bag_ms = 0.0;
    double csv_ms = 0.0;
    double publish_ms = 0.0;
    double interval_ms = 0.0;
    double age_ms = 0.0;
    double tof_age_ms = 0.0;
    int tof_valid = 0;
    int vertical_valid = 0;
    int state = 0;
    int valid = 0;
};

class TraceWriter {
public:
    bool open(const std::string& directory)
    {
        if (directory.empty()) {
            return false;
        }
        std::error_code error;
        std::filesystem::create_directories(directory, error);
        if (error) {
            std::cerr << "flyrat_pilot: cannot create trace directory "
                      << directory << ": " << error.message() << "\n";
            return false;
        }
        path_ = directory + "/trace_pilot.csv";
        stream_.open(path_);
        if (!stream_) {
            std::cerr << "flyrat_pilot: cannot open " << path_ << "\n";
            return false;
        }
        stream_ << "seq,stamp_s,queue_ms,decode_ms,imu_wait_ms,collect_ms,"
                   "track_ms,tof_ms,vertical_ms,pose_ms,bag_ms,csv_ms,"
                   "publish_ms,interval_ms,age_ms,tof_age_ms,tof_valid,"
                   "vertical_valid,state,valid\n";
        stream_ << std::fixed;
        return true;
    }

    bool enabled() const { return stream_.is_open(); }

    void row(const TraceRow& row)
    {
        if (!enabled()) {
            return;
        }
        // Flush every row: the process exits through std::_Exit(0), which skips
        // ofstream destruction.
        stream_ << row.sequence << ',' << std::setprecision(6) << row.stamp_s
                << ',' << std::setprecision(3) << row.queue_ms << ','
                << row.decode_ms << ',' << row.imu_wait_ms << ',' << row.collect_ms
                << ',' << row.track_ms << ',' << row.tof_ms << ','
                << row.vertical_ms << ',' << row.pose_ms << ',' << row.bag_ms
                << ',' << row.csv_ms << ',' << row.publish_ms << ','
                << row.interval_ms << ',' << row.age_ms << ',' << row.tof_age_ms
                << ',' << row.tof_valid << ',' << row.vertical_valid << ','
                << row.state << ',' << row.valid << '\n';
        stream_.flush();

        queue_.add(row.queue_ms);
        decode_.add(row.decode_ms);
        imu_wait_.add(row.imu_wait_ms);
        collect_.add(row.collect_ms);
        track_.add(row.track_ms);
        tof_.add(row.tof_ms);
        vertical_.add(row.vertical_ms);
        pose_.add(row.pose_ms);
        bag_.add(row.bag_ms);
        csv_.add(row.csv_ms);
        publish_.add(row.publish_ms);
        interval_.add(row.interval_ms);
        age_.add(row.age_ms);
        if (std::isfinite(row.tof_age_ms) && row.tof_age_ms >= 0.0) {
            tof_age_.add(row.tof_age_ms);
        }
        ++rows_;
        tof_valid_ += row.tof_valid;
        vertical_valid_ += row.vertical_valid;
    }

    void summary() const
    {
        if (!enabled()) {
            return;
        }
        std::cerr << "flyrat_pilot: trace rows=" << rows_ << " file=" << path_
                  << " tof_valid=" << tof_valid_ << "/" << rows_
                  << " vertical_valid=" << vertical_valid_ << "/" << rows_
                  << "\n";
        report("queue_ms", queue_);
        report("decode_ms", decode_);
        report("imu_wait_ms", imu_wait_);
        report("collect_ms", collect_);
        report("track_ms", track_);
        report("tof_ms", tof_);
        report("vertical_ms", vertical_);
        report("pose_ms", pose_);
        report("bag_ms", bag_);
        report("csv_ms", csv_);
        report("publish_ms", publish_);
        report("interval_ms", interval_);
        report("age_ms", age_);
        if (!tof_age_.values.empty()) {
            report("tof_age_ms", tof_age_);
        }
        std::cerr << "flyrat_pilot: trace interval std="
                  << interval_.standard_deviation() << " ms\n";
    }

    void close() { stream_.close(); }

private:
    static void report(const char* name, const TraceSamples& samples)
    {
        std::cerr << "flyrat_pilot: trace " << name
                  << " p50=" << samples.percentile(0.50)
                  << " p95=" << samples.percentile(0.95)
                  << " p99=" << samples.percentile(0.99)
                  << " max=" << samples.maximum() << "\n";
    }

    std::ofstream stream_;
    std::string path_;
    TraceSamples queue_;
    TraceSamples decode_;
    TraceSamples imu_wait_;
    TraceSamples collect_;
    TraceSamples track_;
    TraceSamples tof_;
    TraceSamples vertical_;
    TraceSamples pose_;
    TraceSamples bag_;
    TraceSamples csv_;
    TraceSamples publish_;
    TraceSamples interval_;
    TraceSamples age_;
    TraceSamples tof_age_;
    std::uint64_t rows_ = 0;
    std::uint64_t tof_valid_ = 0;
    std::uint64_t vertical_valid_ = 0;
};

cv::Matx44d loadBodyCamera(const std::string& path)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("cannot open camera calibration: " + path);
    }
    cv::Mat matrix;
    fs["imu"]["T_body_camera"] >> matrix;
    if (matrix.rows != 4 || matrix.cols != 4) {
        throw std::runtime_error("imu.T_body_camera must be a 4x4 matrix");
    }
    cv::Matx44d result;
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            result(row, col) = matrix.at<double>(row, col);
        }
    }
    return result;
}

const char* stateName(flyrat::odometry::State state)
{
    switch (state) {
    case flyrat::odometry::State::kNotInitialized:
        return "not_initialized";
    case flyrat::odometry::State::kTracking:
        return "tracking";
    case flyrat::odometry::State::kRecentlyLost:
        return "recently_lost";
    case flyrat::odometry::State::kLost:
        return "lost";
    }
    return "unknown";
}

std::uint8_t stateCode(flyrat::odometry::State state)
{
    return static_cast<std::uint8_t>(state);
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

bool decode_tof_record(const std::vector<std::uint8_t>& payload,
    flyrat::hardware::TofFrame& frame)
{
    if (payload.size() < 8) {
        return false;
    }
    const int zone_count = payload[3];
    if (zone_count < 0 || zone_count > flyrat::hardware::kTofMaxZones
        || payload.size() != 8U + 4U * static_cast<std::size_t>(zone_count)) {
        return false;
    }
    frame.sensor = payload[0];
    frame.resolution = payload[1];
    frame.silicon_temp_degc = static_cast<std::int8_t>(payload[2]);
    std::uint32_t sequence = 0;
    std::memcpy(&sequence, payload.data() + 4, sizeof(sequence));
    frame.sequence = sequence;
    for (int i = 0; i < zone_count; ++i) {
        const std::size_t offset = 8U + 4U * static_cast<std::size_t>(i);
        std::int16_t distance = 0;
        std::memcpy(&distance, payload.data() + offset, sizeof(distance));
        frame.zones[static_cast<std::size_t>(i)].distance_mm = distance;
        frame.zones[static_cast<std::size_t>(i)].target_status = payload[offset + 2];
        frame.zones[static_cast<std::size_t>(i)].nb_target = payload[offset + 3];
    }
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
    std::signal(SIGUSR1, handleSignal);
    flyrat::setThreadName("pilot-main");

    Options options;
    try {
        options = parseOptions(argc, argv);
    } catch (const std::exception& error) {
        std::cerr << "flyrat_pilot: " << error.what() << "\n";
        printUsage(argv[0]);
        return 2;
    }

    try {
        const ClockMapper clock;
        const auto intrinsics = flyrat::pilot::loadImuIntrinsics(options.imu_config);
        const Eigen::Matrix4d T_body_camera = toEigen(loadBodyCamera(options.camera_config));

        cv::setNumThreads(options.opencv_threads);

        TraceWriter trace;
        const bool trace_enabled = trace.open(options.trace_dir);

        flyrat::odometry::Options odometry_options;
        odometry_options.mode = flyrat::odometry::Mode::kImuStereo;
        odometry_options.camera_config_path = options.camera_config;
        if (trace_enabled) {
            odometry_options.trace_dir = options.trace_dir;
        }
        flyrat::odometry::Odometry odometry(odometry_options);

        if (options.check_config) {
            std::cout << "camera_config=" << options.camera_config << "\n"
                      << "imu_config=" << options.imu_config << "\n"
                      << "imu_intrinsics_enable=" << intrinsics.enable << "\n"
                      << "imu_time_offset=" << intrinsics.time_offset_s << "\n"
                      << "T_body_camera=\n"
                      << T_body_camera << "\n";
            return 0;
        }

        flyrat::pilot::PoseStreamConfig stream_config;
        stream_config.listen_address = options.pose_address;
        stream_config.listen_port = options.pose_port;
        flyrat::pilot::PoseStream pose_stream(stream_config);

        ImuBuffer imu_buffer;
        std::unique_ptr<BagWriter> bag;
        if (!options.record_dir.empty()) {
            bag = std::make_unique<BagWriter>();
            if (!bag->open(options.record_dir, options.width, options.height,
                    options.fps)) {
                throw std::runtime_error(
                    "cannot create sensor bag in " + options.record_dir);
            }
            std::cerr << "flyrat_pilot: recording to " << bag->path() << "\n";
        }
        const bool replaying = !options.replay_dir.empty();

        std::atomic<std::uint64_t> tof_frames { 0 };
        std::mutex tof_state_mutex;
        std::optional<flyrat::hardware::TofFrame> latest_down_tof;
        double latest_down_tof_stamp_s = 0.0;

        flyrat::estimation::TofHeightConfig tof_height_config;
        tof_height_config.lever_arm_z = options.tof_lever_z;
        flyrat::estimation::VerticalCorrectorConfig vertical_config;
        vertical_config.kz = options.vertical_kz;
        vertical_config.kv = options.vertical_kv;
        flyrat::estimation::VerticalCorrector vertical_corrector(vertical_config);
        ControlSnapshot control_snapshot;
        control_snapshot.state.raw_rc.fill(1500);
        std::ofstream velocity_log;
        if (!options.velocity_log.empty()) {
            velocity_log.open(options.velocity_log, std::ios::trunc);
            if (!velocity_log) {
                throw std::runtime_error(
                    "cannot open velocity log " + options.velocity_log);
            }
            velocity_log << std::setprecision(17)
                         << "time,vio_z,vio_vz,tof_h,fused_z,fused_vz,error,"
                            "tof_age,vertical_valid,degraded\n"
                         << std::flush;
        }

        std::unique_ptr<flyrat::hardware::TofArray> tof;
        if (!replaying && options.tof) {
            flyrat::hardware::TofConfig tof_config;
            tof_config.i2c_device = options.tof_i2c;
            tof_config.ranging_hz = options.tof_hz;
            tof = std::make_unique<flyrat::hardware::TofArray>(tof_config);
            tof->set_callback([&](const flyrat::hardware::TofFrame& frame) {
                ++tof_frames;
                const double stamp_s = clock.toEpoch(frame.stamp);
                if (bag) {
                    bag->writeTof(stamp_s, frame);
                }
                if (frame.sensor == 0) {
                    std::lock_guard<std::mutex> lock(tof_state_mutex);
                    latest_down_tof = frame;
                    latest_down_tof_stamp_s = stamp_s;
                }
            });
            const auto tof_start = Clock::now();
            std::cerr << "flyrat_pilot: initialising four ToF sensors on "
                      << options.tof_i2c << " (up to ~10 s)\n";
            tof->start();
            const double tof_init_s = std::chrono::duration<double>(
                Clock::now() - tof_start)
                                          .count();
            std::cerr << "flyrat_pilot: ToF ready in " << tof_init_s << " s\n";
        }

        std::unique_ptr<flyrat::MspInteract> msp;
        if (!replaying) {
            flyrat::MspConfig msp_config;
            msp_config.poll.imu_hz = 200;
            msp_config.poll.attitude_hz = options.control ? 25 : 0;
            msp_config.poll.status_hz = options.control ? 10 : 0;
            msp_config.poll.altitude_hz = 0;
            msp_config.poll.rc_hz = 0;
            msp_config.poll.analog_hz = 0;
            msp_config.poll.motor_hz = 0;
            msp_config.poll.gps_hz = 0;
            msp_config.poll.debug_hz = 0;
            msp_config.poll.raw_rc_hz
                = options.control ? 50 : options.msp_raw_rc_hz;

            msp = std::make_unique<flyrat::MspInteract>(msp_config,
                std::make_unique<flyrat::hardware::SerialTransport>(
                    options.msp_device, options.msp_baud));
            msp->set_imu_callback(
                [&](const flyrat::Sample<flyrat::ImuSample>& sample) {
                    flyrat::sensors::ImuPayload raw;
                    for (std::size_t i = 0; i < 3; ++i) {
                        raw.acc[i] = sample.value.acc[i];
                        raw.gyro[i] = sample.value.gyro[i];
                        raw.mag[i] = sample.value.mag[i];
                    }
                    const double stamp_s = clock.toEpoch(sample.stamp);
                    const auto converted
                        = flyrat::pilot::convertImuSample(intrinsics, raw, stamp_s);
                    imu_buffer.push(converted);
                    if (bag) {
                        bag->writeImu(converted);
                    }
                });
            // MspInteract copies a callback before it posts each event, so
            // mutable state captured here is discarded after every sample.
            // Keep the snapshot update only; main logs raw RC from the
            // control loop at 1 Hz.
            msp->set_raw_rc_callback(
                [&](const flyrat::Sample<flyrat::RawRcFrame>& sample) {
                    std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                    auto& state = control_snapshot.state;
                    state.msp_active = sample.value.active;
                    state.msp_valid = sample.value.valid;
                    state.raw_rc = sample.value.raw;
                    state.raw_rc_stamp_s
                        = std::chrono::duration<double>(
                              Clock::now().time_since_epoch())
                              .count();
                });
            msp->set_status_callback(
                [&](const flyrat::Sample<flyrat::StatusFrame>& sample) {
                    std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                    control_snapshot.state.armed = sample.value.armed;
                    control_snapshot.state.status_stamp_s
                        = std::chrono::duration<double>(
                              Clock::now().time_since_epoch())
                              .count();
                });
            msp->set_attitude_callback(
                [&](const flyrat::Sample<flyrat::Attitude>& sample) {
                    constexpr double kDegToRad
                        = 3.14159265358979323846 / 180.0;
                    std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                    auto& state = control_snapshot.state;
                    state.fc_roll_rad = sample.value.roll_deg * kDegToRad;
                    state.fc_pitch_rad = sample.value.pitch_deg * kDegToRad;
                    state.fc_yaw_rad = sample.value.yaw_deg * kDegToRad;
                    state.fc_attitude_valid = true;
                    state.attitude_stamp_s
                        = std::chrono::duration<double>(
                              Clock::now().time_since_epoch())
                              .count();
                });
            msp->set_link_callback([](bool connected, const std::string& why) {
                std::cerr << "msp: " << (connected ? "connected" : "disconnected")
                          << (why.empty() ? "" : " (" + why + ")") << "\n";
            });
        }

        FrameBuffer frame_buffer;
        std::atomic<std::uint64_t> decode_errors { 0 };
        std::atomic<std::uint64_t> decode_fallbacks { 0 };
        flyrat::hardware::MppJpegDecoder mpp_decoder;
        std::atomic<bool> hardware_decode { false };
        if (options.decode == "mpp") {
            hardware_decode = mpp_decoder.start();
            if (hardware_decode) {
                std::cerr << "flyrat_pilot: MPP JPEG decode enabled\n";
            } else {
                std::cerr << "flyrat_pilot: MPP JPEG decode unavailable ("
                          << mpp_decoder.lastError()
                          << "), falling back to cv::imdecode\n";
            }
        }
        flyrat::hardware::StereoJpegConfig camera_config;
        camera_config.device = options.camera_device;
        camera_config.width = options.width;
        camera_config.height = options.height;
        camera_config.fps = options.fps;
        flyrat::hardware::StereoJpegSource camera(camera_config);

        std::thread camera_thread;
        std::thread replay_thread;
        std::atomic<std::uint64_t> replay_frames { 0 };
        std::atomic<bool> replay_finished { false };
        int consecutive_failures = 0;

        auto decode_and_push = [&](const std::vector<std::uint8_t>& jpeg,
                                   std::uint64_t sequence, double stamp_s) {
            const auto decode_start = Clock::now();
            if (hardware_decode) {
                flyrat::hardware::DecodedJpeg decoded;
                if (mpp_decoder.decode(jpeg.data(), jpeg.size(), decoded)
                    && decoded.width == options.width
                    && decoded.height == options.height
                    && decoded.stride >= decoded.width
                    && decoded.luma.size()
                        >= static_cast<std::size_t>(decoded.stride)
                            * static_cast<std::size_t>(decoded.height)) {
                    FramePacket packet;
                    const int half = decoded.width / 2;
                    packet.storage = std::make_shared<std::vector<std::uint8_t>>(
                        std::move(decoded.luma));
                    packet.left = cv::Mat(decoded.height, half, CV_8UC1,
                        packet.storage->data(), decoded.stride);
                    packet.right = cv::Mat(decoded.height, half, CV_8UC1,
                        packet.storage->data() + half, decoded.stride);
                    packet.stamp_s = stamp_s;
                    packet.sequence = sequence;
                    packet.decoded_at = Clock::now();
                    packet.decode_ms = std::chrono::duration<double, std::milli>(
                        packet.decoded_at - decode_start)
                                           .count();
                    frame_buffer.push(std::move(packet));
                    consecutive_failures = 0;
                    return;
                }

                ++decode_fallbacks;
                ++consecutive_failures;
                if (consecutive_failures >= 10) {
                    hardware_decode = false;
                    std::cerr << "flyrat_pilot: MPP decode failed "
                              << consecutive_failures
                              << " frames in a row, using cv::imdecode\n";
                }
            }

            cv::Mat encoded(1, static_cast<int>(jpeg.size()), CV_8UC1,
                const_cast<std::uint8_t*>(jpeg.data()));
            cv::Mat image = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
            if (image.empty() || image.cols != options.width
                || image.rows != options.height) {
                ++decode_errors;
                return;
            }

            FramePacket packet;
            const int half = image.cols / 2;
            packet.owner = image;
            packet.left = image.colRange(0, half);
            packet.right = image.colRange(half, image.cols);
            packet.stamp_s = stamp_s;
            packet.sequence = sequence;
            packet.decoded_at = Clock::now();
            packet.decode_ms = std::chrono::duration<double, std::milli>(
                packet.decoded_at - decode_start)
                                   .count();
            frame_buffer.push(std::move(packet));
        };

        auto camera_loop = [&] {
            flyrat::setThreadName("pilot-decode");
            const auto warmup_end = Clock::now()
                + std::chrono::duration_cast<Clock::duration>(
                      std::chrono::duration<double>(options.warmup_s));
            double last_stamp = -1.0;
            while (!g_stop) {
                auto frame = camera.takeLatest();
                if (!frame) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                if (Clock::now() < warmup_end) {
                    continue;
                }
                const double stamp_s = clock.toEpoch(frame->stamp);
                if (stamp_s <= last_stamp + 1e-6) {
                    continue;
                }
                last_stamp = stamp_s;
                if (bag) {
                    bag->writeFrame(frame->sequence, stamp_s,
                        frame->jpeg.data(), frame->jpeg.size());
                }
                decode_and_push(frame->jpeg, frame->sequence, stamp_s);
            }
        };

        auto replay_loop = [&] {
            flyrat::setThreadName("pilot-replay");
            BagReader reader;
            if (!reader.open(options.replay_dir)) {
                std::cerr << "flyrat_pilot: " << reader.lastError() << "\n";
                g_stop = true;
                return;
            }
            const auto& info = reader.info();
            std::cerr << "flyrat_pilot: replaying " << reader.path() << ": "
                      << info.frames << " frames, " << info.imu_samples
                      << " IMU samples, " << info.duration_s << " s, "
                      << info.width << "x" << info.height << "@" << info.fps
                      << " fps\n";
            if (info.width != static_cast<std::uint32_t>(options.width)
                || info.height != static_cast<std::uint32_t>(options.height)) {
                std::cerr << "flyrat_pilot: warning: bag is " << info.width
                          << "x" << info.height << ", expected " << options.width
                          << "x" << options.height << "\n";
            }

            // Replay sensor time on the wall clock so the SLAM stale-frame
            // check, IMU lookahead and age metrics keep their usual meaning.
            const auto wall_start = Clock::now() + std::chrono::seconds(1);
            const double base_stamp = info.first_stamp_s;
            const double base_epoch
                = std::chrono::duration<double>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count()
                + 1.0;

            BagRecord record;
            while (!g_stop && reader.next(record)) {
                const double stamp_s = base_epoch + (record.stamp_s - base_stamp);
                const auto target = wall_start
                    + std::chrono::duration_cast<Clock::duration>(
                        std::chrono::duration<double>(record.stamp_s - base_stamp));
                while (!g_stop && Clock::now() < target) {
                    const auto left = target - Clock::now();
                    std::this_thread::sleep_for(std::min<Clock::duration>(left,
                        std::chrono::milliseconds(20)));
                }
                if (g_stop) {
                    break;
                }
                // Stop after the last image frame (plus a small margin): the
                // tail of a live bag may contain IMU-only records written while
                // the process was shutting down.
                if (reader.info().last_frame_stamp_s > 0.0
                    && record.stamp_s > reader.info().last_frame_stamp_s + 0.5) {
                    break;
                }
                if (record.type
                    == static_cast<std::uint32_t>(BagReader::Type::kFrame)) {
                    ++replay_frames;
                    decode_and_push(record.payload, record.sequence, stamp_s);
                } else if (record.type
                    == static_cast<std::uint32_t>(BagReader::Type::kImu)) {
                    if (record.payload.size() != 6 * sizeof(double)) {
                        continue;
                    }
                    double values[6];
                    std::memcpy(values, record.payload.data(), sizeof(values));
                    flyrat::odometry::ImuSample sample;
                    sample.timestamp = stamp_s;
                    sample.accel = Eigen::Vector3d(values[0], values[1], values[2]);
                    sample.gyro = Eigen::Vector3d(values[3], values[4], values[5]);
                    imu_buffer.push(sample);
                } else if (record.type
                    == static_cast<std::uint32_t>(BagReader::Type::kTof)) {
                    flyrat::hardware::TofFrame tof_frame;
                    if (!decode_tof_record(record.payload, tof_frame)) {
                        continue;
                    }
                    ++tof_frames;
                    if (tof_frame.sensor == 0) {
                        std::lock_guard<std::mutex> lock(tof_state_mutex);
                        latest_down_tof = tof_frame;
                        latest_down_tof_stamp_s = stamp_s;
                    }
                }
            }
            // Let the SLAM loop consume the last decoded frame.
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            replay_finished = true;
        };

        if (!replaying) {
            msp->start();
            camera.start();
        }
        pose_stream.start();
        std::atomic<bool> control_stop { false };
        std::thread control_thread;
        // Ensure an exception anywhere below cannot unwind while the camera,
        // replay or control threads are still joinable. std::thread's
        // destructor calls std::terminate in that case and hides the original
        // error. The normal exit path calls std::_Exit(0) before this runs.
        struct ThreadGuard {
            std::atomic<bool>& control_stop;
            flyrat::hardware::StereoJpegSource& camera;
            std::thread& camera_thread;
            std::thread& replay_thread;
            std::thread& control_thread;
            ~ThreadGuard()
            {
                g_stop = true;
                control_stop = true;
                camera.stop();
                if (camera_thread.joinable()) {
                    camera_thread.join();
                }
                if (replay_thread.joinable()) {
                    replay_thread.join();
                }
                if (control_thread.joinable()) {
                    control_thread.join();
                }
            }
        } thread_guard {
            control_stop, camera, camera_thread, replay_thread, control_thread
        };
        std::ofstream control_log;
        std::unique_ptr<flyrat::pilot::VelocityController> controller;
        if (options.control) {
            flyrat::pilot::VelocityControllerConfig control_config;
            if (options.control_stage == "forward") {
                control_config.stage = flyrat::pilot::ControlStage::kForward;
            } else if (options.control_stage == "full") {
                control_config.stage = flyrat::pilot::ControlStage::kFull;
            } else {
                control_config.stage = flyrat::pilot::ControlStage::kAlt;
            }
            control_config.max_speed_mps = options.control_max_speed;
            control_config.max_climb_mps = options.control_max_climb;
            control_config.max_tilt_deg = options.control_max_tilt;
            control_config.min_height_m = options.control_min_height;
            control_config.hover_throttle = options.hover_throttle;
            control_config.invert_pitch = options.control_pitch_sign < 0.0;
            control_config.invert_roll = options.control_roll_sign < 0.0;
            control_config.ignore_armed = options.control_ignore_armed;
            controller
                = std::make_unique<flyrat::pilot::VelocityController>(control_config);

            if (!options.control_log.empty()) {
                control_log.open(options.control_log, std::ios::trunc);
                if (!control_log) {
                    throw std::runtime_error(
                        "cannot open control log " + options.control_log);
                }
                control_log << std::setprecision(17)
                            << "time,mode,latched,msp_active,msp_valid,armed,"
                               "vio_valid,yaw,vx_world,vy_world,vx_heading,"
                               "vy_heading,vx_desired,vy_desired,vz_desired,"
                               "vz_measured,ax,ay,pitch_deg,roll_deg,throttle,"
                               "yaw_pulse,tof_valid,tof_height,hold_height\n"
                            << std::flush;
            }

            control_thread = std::thread([&]() {
                try {
                flyrat::setThreadName("pilot-control");
                const auto period = std::chrono::microseconds(
                    static_cast<std::int64_t>(
                        1.0e6 / static_cast<double>(options.control_rate_hz)));
                auto next = Clock::now();
                double last_s = 0.0;
                std::uint64_t log_counter = 0;
                bool aux_clear_since_start = false;
                bool aux_high_reported = false;
                double last_raw_log_s = 0.0;
                while (!g_stop && !control_stop) {
                    const auto cycle_start = Clock::now();
                    const double now_s = std::chrono::duration<double>(
                        cycle_start.time_since_epoch())
                                             .count();
                    ControlState snap;
                    {
                        std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                        snap = control_snapshot.state;
                    }
                    double dt = last_s > 0.0 ? now_s - last_s
                                             : 1.0 / options.control_rate_hz;
                    last_s = now_s;
                    if (dt <= 0.0 || dt > 0.25) {
                        dt = 1.0 / options.control_rate_hz;
                    }

                    const bool raw_fresh = snap.raw_rc_stamp_s > 0.0
                        && now_s - snap.raw_rc_stamp_s <= 0.1;
                    const bool status_fresh = snap.status_stamp_s > 0.0
                        && now_s - snap.status_stamp_s <= 0.5;
                    const bool attitude_fresh = snap.attitude_stamp_s > 0.0
                        && now_s - snap.attitude_stamp_s <= 0.5;
                    const bool vio_fresh = snap.vio_stamp_s > 0.0
                        && now_s - snap.vio_stamp_s <= 0.3;
                    std::optional<flyrat::hardware::TofFrame> tof_frame;
                    double tof_stamp_s = 0.0;
                    {
                        std::lock_guard<std::mutex> lock(tof_state_mutex);
                        tof_frame = latest_down_tof;
                        tof_stamp_s = latest_down_tof_stamp_s;
                    }
                    bool tof_valid = false;
                    double tof_height = 0.0;
                    if (tof_frame) {
                        Eigen::Quaterniond attitude;
                        bool have_attitude = false;
                        if (snap.vio_valid && vio_fresh && snap.have_body_attitude) {
                            attitude = snap.body_to_world;
                            have_attitude = true;
                        } else if (snap.fc_attitude_valid && attitude_fresh) {
                            attitude
                                = Eigen::AngleAxisd(snap.fc_yaw_rad,
                                      Eigen::Vector3d::UnitZ())
                                * Eigen::AngleAxisd(snap.fc_pitch_rad,
                                      Eigen::Vector3d::UnitY())
                                * Eigen::AngleAxisd(snap.fc_roll_rad,
                                      Eigen::Vector3d::UnitX());
                            have_attitude = true;
                        } else if (snap.have_body_attitude) {
                            attitude = snap.body_to_world;
                            have_attitude = true;
                        }
                        const double system_now_s
                            = std::chrono::duration<double>(
                                  std::chrono::system_clock::now()
                                      .time_since_epoch())
                                  .count();
                        const double tof_age_s = system_now_s - tof_stamp_s;
                        if (have_attitude && tof_age_s >= 0.0
                            && tof_age_s < 0.2) {
                            const auto height
                                = flyrat::estimation::extract_downward_height(
                                    *tof_frame, attitude,
                                    tof_stamp_s - options.tof_delay_ms / 1000.0,
                                    tof_height_config);
                            tof_valid = height.valid;
                            tof_height = height.height_m;
                        }
                    }

                    // Autostart hazard: if the pilot comes up with AUX4 already
                    // high (switch left on), the velocity hold would grab control
                    // right after arming, while the aircraft is still on the
                    // ground. Require one sample with AUX4 low first. Note the
                    // FC reports 243 as invalid while AUX4 is low, so presence
                    // of a sample is tracked by its timestamp, not by valid.
                    const bool raw_seen = snap.raw_rc_stamp_s > 0.0;
                    if (raw_seen && !snap.msp_active) {
                        if (!aux_clear_since_start) {
                            std::cout << "flyrat_pilot: AUX4 seen low; velocity hold"
                                         " will engage when AUX4 goes high"
                                      << std::endl;
                        }
                        aux_clear_since_start = true;
                    }
                    if (raw_seen && snap.msp_active && !aux_clear_since_start
                        && !aux_high_reported) {
                        aux_high_reported = true;
                        std::cout << "flyrat_pilot: AUX4 high at startup; velocity hold"
                                     " stays off until AUX4 is lowered once"
                                  << std::endl;
                    }
                    if (now_s - last_raw_log_s >= 1.0) {
                        last_raw_log_s = now_s;
                        std::cerr << "control: aux4=" << (snap.msp_active ? 1 : 0)
                                  << " raw_valid=" << (snap.msp_valid && raw_fresh ? 1 : 0);
                        if (snap.raw_rc.size() >= 4) {
                            std::cerr << " raw=" << snap.raw_rc[0] << "/"
                                      << snap.raw_rc[1] << "/" << snap.raw_rc[2]
                                      << "/" << snap.raw_rc[3];
                        }
                        std::cerr << std::endl;
                    }

                    flyrat::pilot::VelocityControllerInput input;
                    input.now_s = now_s;
                    input.dt_s = dt;
                    input.msp_active = snap.msp_active && aux_clear_since_start;
                    input.msp_valid = snap.msp_valid && raw_fresh;
                    input.armed = snap.armed && status_fresh;
                    input.vio_valid = snap.vio_valid && vio_fresh;
                    input.yaw_rad = snap.yaw_rad;
                    input.velocity_world = snap.velocity_world;
                    input.tof_valid = tof_valid;
                    input.tof_height_m = tof_height;
                    input.corrected_vz = snap.corrected_vz;
                    input.vertical_valid = snap.vertical_valid;
                    input.raw_rc = snap.raw_rc;

                    const auto output = controller->update(input);
                    if (!options.control_dry_run && output.send_rc) {
                        msp->send_rc(std::vector<std::uint16_t>(
                            output.channels.begin(), output.channels.end()));
                    }
                    if (control_log) {
                        control_log << now_s << ','
                                    << flyrat::pilot::controlModeName(output.mode)
                                    << ',' << (controller->latched() ? 1 : 0)
                                    << ',' << (input.msp_active ? 1 : 0) << ','
                                    << (input.msp_valid ? 1 : 0) << ','
                                    << (input.armed ? 1 : 0) << ','
                                    << (input.vio_valid ? 1 : 0) << ','
                                    << output.yaw_rad << ',' << output.vx_world
                                    << ',' << output.vy_world << ','
                                    << output.vx_heading << ','
                                    << output.vy_heading << ','
                                    << output.vx_desired << ','
                                    << output.vy_desired << ','
                                    << output.vz_desired << ','
                                    << output.vz_measured << ',' << output.ax
                                    << ',' << output.ay << ','
                                    << output.pitch_deg << ','
                                    << output.roll_deg << ',' << output.throttle
                                    << ',' << output.yaw_pulse << ','
                                    << (tof_valid ? 1 : 0) << ',' << tof_height
                                    << ',' << output.hold_height << '\n';
                        if (++log_counter % 10 == 0) {
                            control_log.flush();
                        }
                    }

                    next += period;
                    const auto after = Clock::now();
                    if (next < after - period) {
                        next = after;
                    }
                    std::this_thread::sleep_until(next);
                }
                } catch (const std::exception& error) {
                    std::cerr << "flyrat_pilot: control thread failed: "
                              << error.what() << "\n";
                    g_stop = true;
                } catch (...) {
                    std::cerr << "flyrat_pilot: control thread failed: "
                                 "unknown exception\n";
                    g_stop = true;
                }
                control_stop = true;
            });
        }
        if (replaying) {
            replay_thread = std::thread([&]() {
                try {
                    replay_loop();
                } catch (const std::exception& error) {
                    std::cerr << "flyrat_pilot: replay thread failed: "
                              << error.what() << "\n";
                } catch (...) {
                    std::cerr << "flyrat_pilot: replay thread failed: "
                                 "unknown exception\n";
                }
                g_stop = true;
            });
        } else {
            camera_thread = std::thread([&]() {
                try {
                    camera_loop();
                } catch (const std::exception& error) {
                    std::cerr << "flyrat_pilot: camera thread failed: "
                              << error.what() << "\n";
                } catch (...) {
                    std::cerr << "flyrat_pilot: camera thread failed: "
                                 "unknown exception\n";
                }
                g_stop = true;
            });
        }

        std::cerr << "flyrat_pilot: SLAM started; pose stream on "
                  << options.pose_address << ":" << options.pose_port
                  << ", " << (replaying ? "replay " + options.replay_dir
                                        : "camera " + options.camera_device)
                  << " " << options.width << "x" << options.height
                  << "@" << options.fps << " fps";
        if (!replaying) {
            std::cerr << " (capture " << camera.stats().capture_fps << " fps)";
        }
        std::cerr << ", decode " << (hardware_decode ? "mpp" : "cpu")
                  << (bag ? ", record " + bag->path() : "")
                  << (trace.enabled() ? ", trace " + options.trace_dir : "")
                  << "\n";

        double last_frame_s = -1.0;
        double last_pose_s = -1.0;
        std::uint64_t processed = 0;
        std::uint64_t published = 0;
        std::uint64_t invalid = 0;
        std::uint64_t skipped = 0;
        auto last_report = Clock::now();
        std::uint64_t last_report_processed = 0;
        std::uint64_t last_report_received = frame_buffer.received();
        double track_ms_sum = 0.0;
        double track_ms_max = 0.0;
        double age_ms_sum = 0.0;
        double age_ms_max = 0.0;
        std::uint64_t report_frames = 0;
        double last_cpu_s = processCpuTimeSeconds();

        std::unique_ptr<flyrat::pilot::BenchmarkMonitor> benchmark;
        if (!options.benchmark_dir.empty()) {
            benchmark = std::make_unique<flyrat::pilot::BenchmarkMonitor>();
            flyrat::pilot::BenchmarkConfig benchmark_config;
            benchmark_config.directory = options.benchmark_dir;
            benchmark_config.interval_s = options.benchmark_interval_s;
            if (!benchmark->start(benchmark_config)) {
                benchmark.reset();
            } else {
                std::cerr << "flyrat_pilot: benchmark sampling to "
                          << options.benchmark_dir << " every "
                          << options.benchmark_interval_s << " s\n";
            }
        }
        const auto benchmark_start = Clock::now();
        double last_processed_wall_s = -1.0;

        while (!g_stop) {
            if (g_reset.exchange(false)) {
                odometry.reset();
                vertical_corrector.reset();
                last_frame_s = -1.0;
                last_pose_s = -1.0;
                std::cerr << "flyrat_pilot: odometry reset\n";
            }

            auto frame = frame_buffer.takeLatest();
            if (!frame) {
                if (replaying && replay_finished) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            const auto dequeued_at = Clock::now();
            const double queue_ms
                = std::chrono::duration<double, std::milli>(
                      dequeued_at - frame->decoded_at)
                      .count();
            if (frame->stamp_s <= last_frame_s + 1e-6) {
                continue;
            }
            const double now_s = std::chrono::duration<double>(
                std::chrono::system_clock::now().time_since_epoch())
                                     .count();
            if (now_s - frame->stamp_s > 0.5) {
                ++skipped;
                continue;
            }

            const double end_s = frame->stamp_s + options.imu_lookahead;
            const auto wait_start = Clock::now();
            if (!imu_buffer.waitFor(end_s, std::chrono::milliseconds(100))) {
                ++skipped;
                last_frame_s = frame->stamp_s;
                continue;
            }
            const double imu_wait_ms = std::chrono::duration<double, std::milli>(
                Clock::now() - wait_start)
                                           .count();
            const double begin_s = last_frame_s >= 0.0
                ? last_frame_s
                : frame->stamp_s - options.imu_history;
            const auto collect_start = Clock::now();
            auto imu = imu_buffer.collect(begin_s, end_s);
            const double collect_ms = std::chrono::duration<double, std::milli>(
                Clock::now() - collect_start)
                                          .count();
            if (imu.empty()) {
                ++skipped;
                last_frame_s = frame->stamp_s;
                continue;
            }
            const auto track_start = Clock::now();
            const double track_age_ms
                = (std::chrono::duration<double>(
                       std::chrono::system_clock::now().time_since_epoch())
                          .count()
                      - frame->stamp_s)
                * 1000.0;
            const auto result = odometry.track(
                flyrat::odometry::ImageView { frame->left.cols, frame->left.rows,
                    static_cast<int>(frame->left.step),
                    frame->left.ptr<std::uint8_t>() },
                flyrat::odometry::ImageView { frame->right.cols, frame->right.rows,
                    static_cast<int>(frame->right.step),
                    frame->right.ptr<std::uint8_t>() },
                frame->stamp_s, imu);
            const double track_ms
                = std::chrono::duration<double, std::milli>(
                      Clock::now() - track_start)
                      .count();
            track_ms_sum += track_ms;
            track_ms_max = std::max(track_ms_max, track_ms);
            age_ms_sum += track_age_ms;
            age_ms_max = std::max(age_ms_max, track_age_ms);
            ++report_frames;
            last_frame_s = frame->stamp_s;
            ++processed;

            flyrat::sensors::PosePayload payload;
            const auto publish_start = Clock::now();
            payload.state = stateCode(result.state);
            double report_vz = 0.0;
            double report_tof_h = 0.0;
            double report_tof_age = 0.0;
            bool report_tof_valid = false;
            bool report_vertical_valid = false;
            double tof_ms = 0.0;
            double vertical_ms = 0.0;
            double bag_ms = 0.0;
            double csv_ms = 0.0;
            if (result.pose.valid) {
                Eigen::Matrix4d T_world_camera = Eigen::Matrix4d::Identity();
                T_world_camera.block<3, 3>(0, 0)
                    = result.pose.orientation.toRotationMatrix();
                T_world_camera.block<3, 1>(0, 3) = result.pose.position;
                const Eigen::Matrix4d T_world_body
                    = T_world_camera * T_body_camera.inverse();
                Eigen::Quaterniond orientation(T_world_body.block<3, 3>(0, 0));
                orientation.normalize();

                const double raw_z = T_world_body(2, 3);
                Eigen::Vector3d world_velocity = result.velocity.world;
                double corrected_z = raw_z;
                double corrected_vz = world_velocity.z();
                double tof_height = 0.0;
                double vertical_error = 0.0;
                double tof_age = 0.0;
                bool vertical_valid = false;
                bool vertical_degraded = true;

                const auto tof_start = Clock::now();
                std::optional<flyrat::hardware::TofFrame> tof_frame;
                double tof_stamp_s = 0.0;
                {
                    std::lock_guard<std::mutex> lock(tof_state_mutex);
                    tof_frame = latest_down_tof;
                    tof_stamp_s = latest_down_tof_stamp_s;
                }
                flyrat::estimation::TofHeightSample height;
                if (tof_frame) {
                    height = flyrat::estimation::extract_downward_height(*tof_frame,
                        orientation, tof_stamp_s - options.tof_delay_ms / 1000.0,
                        tof_height_config);
                    tof_height = height.height_m;
                }
                tof_ms = std::chrono::duration<double, std::milli>(
                    Clock::now() - tof_start)
                             .count();

                flyrat::estimation::VerticalInput vertical_input;
                vertical_input.stamp_s = result.timestamp;
                vertical_input.z = raw_z;
                vertical_input.vz = world_velocity.z();
                vertical_input.vio_valid = result.velocity.valid;
                vertical_input.tof = height;
                const auto vertical_start = Clock::now();
                const auto vertical_output
                    = vertical_corrector.update(vertical_input);
                vertical_ms = std::chrono::duration<double, std::milli>(
                    Clock::now() - vertical_start)
                                  .count();
                corrected_z = vertical_output.z;
                corrected_vz = vertical_output.vz;
                vertical_valid = vertical_output.vertical_valid;
                vertical_degraded = vertical_output.degraded;
                vertical_error = vertical_output.error_m;
                tof_age = vertical_output.tof_age_s;
                report_vz = corrected_vz;
                report_tof_h = tof_height;
                report_tof_age = std::isfinite(tof_age) ? tof_age : -1.0;
                report_tof_valid = height.valid;
                report_vertical_valid = vertical_valid;

                {
                    std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                    auto& state = control_snapshot.state;
                    state.vio_valid = result.velocity.valid
                        && result.state == flyrat::odometry::State::kTracking;
                    state.yaw_rad = std::atan2(
                        T_world_body(1, 0), T_world_body(0, 0));
                    state.velocity_world = world_velocity;
                    state.body_to_world = orientation;
                    state.have_body_attitude = true;
                    state.corrected_vz = corrected_vz;
                    state.vertical_valid = vertical_valid;
                    state.vio_stamp_s
                        = std::chrono::duration<double>(
                              Clock::now().time_since_epoch())
                              .count();
                }

                payload.position = { T_world_body(0, 3), T_world_body(1, 3),
                    corrected_z };
                payload.orientation = { orientation.x(), orientation.y(),
                    orientation.z(), orientation.w() };
                if (result.velocity.valid) {
                    payload.velocity = { world_velocity.x(), world_velocity.y(),
                        corrected_vz };
                    payload.velocity_valid = 1;
                }
                payload.vertical_valid = vertical_valid ? 1 : 0;
                payload.valid = 1;
                last_pose_s = result.timestamp;
                ++published;
                if (bag) {
                    // Keep the raw VIO pose in the bag; the corrected output can
                    // be reproduced offline with the recorded ToF stream.
                    const auto bag_start = Clock::now();
                    bag->writePose(result.timestamp, T_world_body.block<3, 1>(0, 3),
                        orientation, true, stateCode(result.state));
                    bag_ms = std::chrono::duration<double, std::milli>(
                        Clock::now() - bag_start)
                                 .count();
                }
                if (velocity_log) {
                    const auto csv_start = Clock::now();
                    velocity_log << result.timestamp << "," << raw_z << ","
                                 << world_velocity.z() << "," << tof_height << ","
                                 << corrected_z << "," << corrected_vz << ","
                                 << vertical_error << "," << tof_age << ","
                                 << (vertical_valid ? 1 : 0) << ","
                                 << (vertical_degraded ? 1 : 0) << "\n"
                                 << std::flush;
                    csv_ms = std::chrono::duration<double, std::milli>(
                        Clock::now() - csv_start)
                                 .count();
                }
            } else {
                ++invalid;
                std::lock_guard<std::mutex> lock(control_snapshot.mutex);
                auto& state = control_snapshot.state;
                state.vio_valid = false;
                state.vertical_valid = false;
                state.corrected_vz = 0.0;
            }

            const auto pose_start = Clock::now();
            pose_stream.publish(payload,
                static_cast<std::int64_t>(std::llround(
                    (result.pose.valid ? result.timestamp : frame->stamp_s) * 1e9)));
            const double pose_ms = std::chrono::duration<double, std::milli>(
                Clock::now() - pose_start)
                                       .count();
            const double publish_ms = std::chrono::duration<double, std::milli>(
                Clock::now() - publish_start)
                                          .count();

            const auto processed_at = Clock::now();
            const double processed_wall_s
                = std::chrono::duration<double>(processed_at.time_since_epoch())
                      .count();
            const double interval_ms = last_processed_wall_s >= 0.0
                ? (processed_wall_s - last_processed_wall_s) * 1000.0
                : 0.0;
            last_processed_wall_s = processed_wall_s;

            TraceRow trace_row;
            trace_row.sequence = frame->sequence;
            trace_row.stamp_s = frame->stamp_s;
            trace_row.queue_ms = queue_ms;
            trace_row.decode_ms = frame->decode_ms;
            trace_row.imu_wait_ms = imu_wait_ms;
            trace_row.collect_ms = collect_ms;
            trace_row.track_ms = track_ms;
            trace_row.tof_ms = tof_ms;
            trace_row.vertical_ms = vertical_ms;
            trace_row.pose_ms = pose_ms;
            trace_row.bag_ms = bag_ms;
            trace_row.csv_ms = csv_ms;
            trace_row.publish_ms = publish_ms;
            trace_row.interval_ms = interval_ms;
            trace_row.age_ms = track_age_ms;
            trace_row.tof_age_ms = report_tof_age;
            trace_row.tof_valid = report_tof_valid ? 1 : 0;
            trace_row.vertical_valid = report_vertical_valid ? 1 : 0;
            trace_row.state = stateCode(result.state);
            trace_row.valid = result.pose.valid ? 1 : 0;
            trace.row(trace_row);

            const auto now = Clock::now();
            if (now - last_report >= std::chrono::seconds(2)) {
                const double wall_s
                    = std::chrono::duration<double>(now - last_report).count();
                const double cpu_s = processCpuTimeSeconds();
                const double cpu_pct = (cpu_s - last_cpu_s) / wall_s * 100.0;
                struct rusage usage {
                };
                getrusage(RUSAGE_SELF, &usage);
                const auto received = frame_buffer.received();
                const auto camera_stats = camera.stats();
                const std::uint64_t source_frames
                    = replaying ? replay_frames.load() : camera_stats.frames;
                const int source_running = replaying ? 1 : camera_stats.running;
                const int source_errors = replaying ? 0 : camera_stats.errors;
                const std::uint64_t source_throttled
                    = replaying ? 0 : camera_stats.throttled;
                const double camera_fps
                    = (received - last_report_received) / wall_s;
                const double slam_fps
                    = (processed - last_report_processed) / wall_s;
                const double track_avg
                    = report_frames > 0 ? track_ms_sum / report_frames : 0.0;
                const double age_avg
                    = report_frames > 0 ? age_ms_sum / report_frames : 0.0;
                std::cerr << "flyrat_pilot: state=" << stateName(result.state)
                          << " frames=" << processed
                          << " poses=" << published
                          << " invalid=" << invalid
                          << " skipped=" << skipped
                          << " imu=" << imu_buffer.size()
                          << " tof=" << tof_frames.load()
                          << " vz=" << report_vz
                          << " tof_h=" << report_tof_h
                          << " tof_age=" << report_tof_age
                          << " vflag=" << (report_vertical_valid ? 1 : 0)
                          << " camera_drops=" << decode_errors.load()
                          << " decode_fallbacks=" << decode_fallbacks.load()
                          << " cam_frames=" << source_frames
                          << " cam_running=" << source_running
                          << " cam_errors=" << source_errors
                          << " cam_throttled=" << source_throttled
                          << " camera_fps=" << camera_fps
                          << " slam_fps=" << slam_fps
                          << " track_ms=" << track_avg << "/" << track_ms_max
                          << " age_ms=" << age_avg << "/" << age_ms_max
                          << " cpu=" << cpu_pct
                          << "% rss_mb=" << usage.ru_maxrss / 1024.0
                          << " t=" << last_pose_s << "\n";
                last_report = now;
                last_report_processed = processed;
                last_report_received = received;
                last_cpu_s = cpu_s;
                track_ms_sum = 0.0;
                track_ms_max = 0.0;
                age_ms_sum = 0.0;
                age_ms_max = 0.0;
                report_frames = 0;
            }

            if (options.max_frames > 0
                && processed >= static_cast<std::uint64_t>(options.max_frames)) {
                break;
            }
            if (options.benchmark_seconds > 0) {
                const double elapsed_s
                    = std::chrono::duration<double>(Clock::now() - benchmark_start)
                          .count();
                if (elapsed_s >= options.benchmark_seconds) {
                    break;
                }
            }
        }

        // The main loop can end on --max-frames or an internal error, not only
        // on SIGINT. Tell the camera thread to leave before joining it.
        g_stop = true;

        const double benchmark_duration_s
            = std::chrono::duration<double>(Clock::now() - benchmark_start).count();
        std::string benchmark_text;
        if (benchmark) {
            benchmark->stop();
            benchmark_text = benchmark->summary();
            std::cerr << benchmark_text;
        }
        if (!options.benchmark_dir.empty()) {
            std::ofstream summary_file(
                options.benchmark_dir + "/benchmark_summary.txt", std::ios::trunc);
            if (summary_file) {
                summary_file << "duration_s=" << std::fixed
                             << std::setprecision(3) << benchmark_duration_s
                             << "\nframes=" << processed
                             << "\nposes=" << published
                             << "\ninvalid=" << invalid
                             << "\nskipped=" << skipped
                             << "\ntof_frames=" << tof_frames.load()
                             << "\ndecode_errors=" << decode_errors.load()
                             << "\ndecode_fallbacks=" << decode_fallbacks.load()
                             << "\n";
                summary_file << benchmark_text;
            }
        }
        std::cerr << "flyrat_pilot: benchmark duration=" << benchmark_duration_s
                  << "s frames=" << processed << " fps="
                  << (benchmark_duration_s > 0.0
                         ? static_cast<double>(processed) / benchmark_duration_s
                         : 0.0)
                  << "\n";

        // Stop recording before the camera/MPP teardown: the IMU callback keeps
        // running until MSP stops, and a slow teardown would otherwise append
        // tens of seconds of IMU-only data to a bag that already covered the
        // final image frame.
        if (tof) {
            tof->stop();
        }
        if (bag) {
            const auto stats = bag->close();
            std::cerr << "flyrat_pilot: bag " << bag->path()
                      << " frames=" << stats.frames
                      << " imu=" << stats.imu_samples
                      << " tof=" << stats.tof_frames
                      << " poses=" << stats.poses
                      << " dropped=" << stats.dropped
                      << " bytes=" << stats.bytes << "\n";
        }
        camera.stop();
        if (camera_thread.joinable()) {
            camera_thread.join();
        }
        if (replay_thread.joinable()) {
            replay_thread.join();
        }
        mpp_decoder.stop();
        control_stop = true;
        if (control_thread.joinable()) {
            control_thread.join();
        }
        if (control_log) {
            control_log.close();
        }
        if (msp) {
            msp->stop();
        }
        pose_stream.stop();
        if (!options.trajectory.empty()) {
            odometry.saveTrajectory(options.trajectory);
            std::cerr << "flyrat_pilot: saved trajectory to " << options.trajectory
                      << "\n";
        }
        std::cerr << "flyrat_pilot: stopped after " << processed << " frames\n";
        trace.summary();
        trace.close();
        // The vendored SVO and the Rockchip MPP decoder both own worker threads
        // whose teardown can block on this kernel. All application state has
        // been saved above, so leave without running those global destructors.
        std::_Exit(0);
    } catch (const std::exception& error) {
        std::cerr << "flyrat_pilot: " << error.what() << "\n";
        return 1;
    }
}
