// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace flyrat::pilot {

struct BenchmarkConfig {
    std::string directory;
    double interval_s = 1.0;
};

// Samples whole-process and per-thread CPU, memory, thermal and cpufreq data
// while the pilot runs. The monitor writes two long-format CSVs so the run can
// be inspected after the pilot exits through std::_Exit().
class BenchmarkMonitor {
public:
    BenchmarkMonitor() = default;
    ~BenchmarkMonitor();

    BenchmarkMonitor(const BenchmarkMonitor&) = delete;
    BenchmarkMonitor& operator=(const BenchmarkMonitor&) = delete;

    bool start(const BenchmarkConfig& config);
    void stop();

    bool enabled() const { return enabled_.load(); }

    // Human-readable aggregate values for benchmark_summary.txt.
    std::string summary() const;

private:
    struct Sample {
        double t_s = 0.0;
        double proc_cpu_pct = 0.0;
        double rss_kb = 0.0;
        double peak_rss_kb = 0.0;
        int threads = 0;
        double soc_temp_c = -1.0;
        double gpu_temp_c = -1.0;
        std::array<double, 4> cpu_mhz { { -1.0, -1.0, -1.0, -1.0 } };
        double load1 = -1.0;
        std::map<std::string, double> thread_cpu_pct;
    };

    struct ThreadStats {
        double sum = 0.0;
        double maximum = 0.0;
        std::size_t samples = 0;
    };

    void loop();
    Sample sample();
    void writeSample(const Sample& sample);
    static std::string readFile(const std::string& path);
    static double readDouble(const std::string& path, double fallback = -1.0);
    static double processCpuSeconds();
    static double wallSeconds();
    static double readRssKb(double& peak_kb);
    static std::string readThreadComm(const std::string& task_path);
    static bool readThreadTicks(const std::string& task_path, std::uint64_t& ticks);
    static double readCpuMhz(int cpu);
    static double readThermal(const std::string& type);

    BenchmarkConfig config_;
    std::atomic<bool> enabled_ { false };
    std::thread thread_;
    mutable std::mutex mutex_;
    std::vector<Sample> samples_;
    std::map<std::string, ThreadStats> thread_stats_;
    std::map<std::string, std::uint64_t> previous_thread_ticks_;
    std::string system_path_;
    std::string thread_path_;
    std::ofstream system_stream_;
    std::ofstream thread_stream_;
    double start_wall_s_ = 0.0;
    double last_wall_s_ = 0.0;
    double last_process_cpu_s_ = 0.0;
};

} // namespace flyrat::pilot
