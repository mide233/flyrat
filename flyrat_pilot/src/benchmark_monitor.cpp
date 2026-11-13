// SPDX-License-Identifier: MIT
#include "benchmark_monitor.hpp"

#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <utility>

namespace flyrat::pilot {
namespace {

std::string trim(std::string value)
{
    while (!value.empty()
        && (value.back() == '\n' || value.back() == '\r' || value.back() == ' ')) {
        value.pop_back();
    }
    const auto first = value.find_first_not_of(" \t");
    if (first == std::string::npos) {
        return {};
    }
    return value.substr(first);
}

double mean(const std::vector<double>& values)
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

double maximum(const std::vector<double>& values)
{
    return values.empty() ? 0.0 : *std::max_element(values.begin(), values.end());
}

double minimum(const std::vector<double>& values)
{
    return values.empty() ? 0.0 : *std::min_element(values.begin(), values.end());
}


} // namespace

BenchmarkMonitor::~BenchmarkMonitor()
{
    stop();
}

bool BenchmarkMonitor::start(const BenchmarkConfig& config)
{
    if (enabled_) {
        return true;
    }
    if (config.directory.empty()) {
        return false;
    }
    if (!(config.interval_s > 0.0) || config.interval_s > 60.0) {
        std::cerr << "flyrat_pilot: benchmark interval must be in (0, 60]\n";
        return false;
    }

    std::error_code error;
    std::filesystem::create_directories(config.directory, error);
    if (error) {
        std::cerr << "flyrat_pilot: cannot create benchmark directory "
                  << config.directory << ": " << error.message() << "\n";
        return false;
    }

    config_ = config;
    system_path_ = config.directory + "/benchmark_system.csv";
    thread_path_ = config.directory + "/benchmark_threads.csv";
    system_stream_.open(system_path_, std::ios::trunc);
    thread_stream_.open(thread_path_, std::ios::trunc);
    if (!system_stream_ || !thread_stream_) {
        std::cerr << "flyrat_pilot: cannot open benchmark CSVs in "
                  << config.directory << "\n";
        system_stream_.close();
        thread_stream_.close();
        return false;
    }

    system_stream_
        << "t_s,proc_cpu_pct,rss_kb,peak_rss_kb,threads,soc_temp_c,gpu_temp_c,"
           "cpu0_mhz,cpu1_mhz,cpu2_mhz,cpu3_mhz,load1\n";
    thread_stream_ << "t_s,comm,cpu_pct\n";
    system_stream_ << std::flush;
    thread_stream_ << std::flush;

    start_wall_s_ = wallSeconds();
    last_wall_s_ = start_wall_s_;
    last_process_cpu_s_ = processCpuSeconds();
    previous_thread_ticks_.clear();
    samples_.clear();
    thread_stats_.clear();
    enabled_ = true;
    thread_ = std::thread([this] { loop(); });
    return true;
}

void BenchmarkMonitor::stop()
{
    if (!enabled_) {
        return;
    }
    enabled_ = false;
    if (thread_.joinable()) {
        thread_.join();
    }
    system_stream_.flush();
    thread_stream_.flush();
    system_stream_.close();
    thread_stream_.close();
}

void BenchmarkMonitor::loop()
{
    const auto interval = std::chrono::duration<double>(config_.interval_s);
    auto next = std::chrono::steady_clock::now() + interval;
    while (enabled_) {
        std::this_thread::sleep_until(next);
        if (!enabled_) {
            break;
        }
        writeSample(sample());
        next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            interval);
    }
}

BenchmarkMonitor::Sample BenchmarkMonitor::sample()
{
    Sample value;
    const double now = wallSeconds();
    const double dt = std::max(now - last_wall_s_, 1e-6);
    value.t_s = now - start_wall_s_;

    const double cpu_s = processCpuSeconds();
    value.proc_cpu_pct = std::max(0.0, (cpu_s - last_process_cpu_s_) / dt * 100.0);
    last_process_cpu_s_ = cpu_s;
    last_wall_s_ = now;

    double peak_kb = -1.0;
    value.rss_kb = readRssKb(peak_kb);
    value.peak_rss_kb = peak_kb;
    value.load1 = readDouble("/proc/loadavg");
    value.soc_temp_c = readThermal("soc-thermal");
    value.gpu_temp_c = readThermal("gpu-thermal");
    for (int cpu = 0; cpu < 4; ++cpu) {
        value.cpu_mhz[cpu] = readCpuMhz(cpu);
    }

    std::map<std::string, std::uint64_t> current_ticks;
    std::error_code error;
    const long ticks_per_second = ::sysconf(_SC_CLK_TCK);
    namespace fs = std::filesystem;
    for (const auto& entry : fs::directory_iterator("/proc/self/task", error)) {
        if (error) {
            break;
        }
        const std::string task_path = entry.path().string();
        const std::string tid = entry.path().filename().string();
        std::uint64_t ticks = 0;
        if (!readThreadTicks(task_path, ticks)) {
            continue;
        }
        const std::string comm = readThreadComm(task_path);
        const auto previous = previous_thread_ticks_.find(tid);
        if (previous != previous_thread_ticks_.end() && ticks >= previous->second) {
            const double delta_s = static_cast<double>(ticks - previous->second)
                / static_cast<double>(ticks_per_second);
            value.thread_cpu_pct[comm] += delta_s / dt * 100.0;
        }
        current_ticks[tid] = ticks;
        ++value.threads;
    }
    previous_thread_ticks_ = std::move(current_ticks);

    {
        std::lock_guard<std::mutex> lock(mutex_);
        samples_.push_back(value);
        for (const auto& [name, cpu] : value.thread_cpu_pct) {
            auto& stats = thread_stats_[name];
            stats.sum += cpu;
            stats.maximum = std::max(stats.maximum, cpu);
            ++stats.samples;
        }
    }
    return value;
}

void BenchmarkMonitor::writeSample(const Sample& sample)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!system_stream_) {
        return;
    }
    system_stream_ << std::fixed << std::setprecision(3) << sample.t_s << ','
                   << sample.proc_cpu_pct << ',' << sample.rss_kb << ','
                   << sample.peak_rss_kb << ',' << sample.threads << ','
                   << sample.soc_temp_c << ',' << sample.gpu_temp_c;
    for (double mhz : sample.cpu_mhz) {
        system_stream_ << ',' << mhz;
    }
    system_stream_ << ',' << sample.load1 << '\n';
    system_stream_.flush();

    for (const auto& [name, cpu] : sample.thread_cpu_pct) {
        thread_stream_ << std::fixed << std::setprecision(3) << sample.t_s << ','
                       << name << ',' << cpu << '\n';
    }
    thread_stream_.flush();
}

std::string BenchmarkMonitor::summary() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty()) {
        return "benchmark: no samples\n";
    }

    std::vector<double> proc_cpu;
    std::vector<double> rss;
    std::vector<double> peak_rss;
    std::vector<double> soc_temp;
    std::vector<double> gpu_temp;
    std::vector<double> load;
    std::array<std::vector<double>, 4> cpu_mhz;
    int max_threads = 0;
    for (const auto& sample : samples_) {
        proc_cpu.push_back(sample.proc_cpu_pct);
        rss.push_back(sample.rss_kb);
        peak_rss.push_back(sample.peak_rss_kb);
        load.push_back(sample.load1);
        if (sample.soc_temp_c >= 0.0) {
            soc_temp.push_back(sample.soc_temp_c);
        }
        if (sample.gpu_temp_c >= 0.0) {
            gpu_temp.push_back(sample.gpu_temp_c);
        }
        max_threads = std::max(max_threads, sample.threads);
        for (std::size_t cpu = 0; cpu < cpu_mhz.size(); ++cpu) {
            if (sample.cpu_mhz[cpu] >= 0.0) {
                cpu_mhz[cpu].push_back(sample.cpu_mhz[cpu]);
            }
        }
    }

    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    out << "benchmark: duration=" << samples_.back().t_s
        << "s samples=" << samples_.size() << "\n";
    out << "benchmark: proc_cpu avg=" << mean(proc_cpu)
        << " max=" << maximum(proc_cpu) << " %\n";
    out << "benchmark: rss avg=" << mean(rss) / 1024.0
        << " max=" << maximum(rss) / 1024.0
        << " peak=" << maximum(peak_rss) / 1024.0
        << " MB threads_max=" << max_threads << "\n";
    if (!soc_temp.empty()) {
        out << "benchmark: soc_temp avg=" << mean(soc_temp)
            << " max=" << maximum(soc_temp) << " C\n";
    }
    if (!gpu_temp.empty()) {
        out << "benchmark: gpu_temp avg=" << mean(gpu_temp)
            << " max=" << maximum(gpu_temp) << " C\n";
    }
    for (std::size_t cpu = 0; cpu < cpu_mhz.size(); ++cpu) {
        if (!cpu_mhz[cpu].empty()) {
            out << "benchmark: cpu" << cpu << "_freq avg=" << mean(cpu_mhz[cpu])
                << " min=" << minimum(cpu_mhz[cpu]) << " MHz\n";
        }
    }
    if (!load.empty()) {
        out << "benchmark: load1 avg=" << mean(load)
            << " max=" << maximum(load) << "\n";
    }

    std::vector<std::pair<double, std::string>> ranked;
    ranked.reserve(thread_stats_.size());
    for (const auto& [name, stats] : thread_stats_) {
        ranked.emplace_back(stats.sum / static_cast<double>(stats.samples), name);
    }
    std::sort(ranked.begin(), ranked.end(),
        [](const auto& left, const auto& right) {
            return left.first > right.first;
        });
    const std::size_t shown = std::min<std::size_t>(ranked.size(), 10);
    for (std::size_t index = 0; index < shown; ++index) {
        const auto& [avg, name] = ranked[index];
        out << "benchmark: thread " << std::left << std::setw(16) << name
            << std::right << " avg=" << avg
            << " max=" << thread_stats_.at(name).maximum << " %\n";
    }
    return out.str();
}

std::string BenchmarkMonitor::readFile(const std::string& path)
{
    std::ifstream stream(path);
    if (!stream) {
        return {};
    }
    std::string value;
    std::getline(stream, value);
    return trim(value);
}

double BenchmarkMonitor::readDouble(const std::string& path, double fallback)
{
    try {
        const std::string value = readFile(path);
        if (value.empty()) {
            return fallback;
        }
        if (path == "/proc/loadavg") {
            std::istringstream stream(value);
            double load = fallback;
            stream >> load;
            return stream ? load : fallback;
        }
        return std::stod(value);
    } catch (const std::exception&) {
        return fallback;
    }
}

double BenchmarkMonitor::processCpuSeconds()
{
    timespec value {};
    if (::clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &value) != 0) {
        return 0.0;
    }
    return static_cast<double>(value.tv_sec) + static_cast<double>(value.tv_nsec) * 1e-9;
}

double BenchmarkMonitor::wallSeconds()
{
    timespec value {};
    if (::clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
        return 0.0;
    }
    return static_cast<double>(value.tv_sec) + static_cast<double>(value.tv_nsec) * 1e-9;
}

double BenchmarkMonitor::readRssKb(double& peak_kb)
{
    peak_kb = -1.0;
    std::ifstream stream("/proc/self/status");
    if (!stream) {
        return -1.0;
    }
    double rss = -1.0;
    std::string line;
    while (std::getline(stream, line)) {
        if (line.rfind("VmRSS:", 0) == 0) {
            std::istringstream values(line.substr(6));
            values >> rss;
        } else if (line.rfind("VmHWM:", 0) == 0) {
            std::istringstream values(line.substr(6));
            values >> peak_kb;
        }
    }
    return rss;
}

std::string BenchmarkMonitor::readThreadComm(const std::string& task_path)
{
    return readFile(task_path + "/comm");
}

bool BenchmarkMonitor::readThreadTicks(
    const std::string& task_path, std::uint64_t& ticks)
{
    std::ifstream stream(task_path + "/stat");
    if (!stream) {
        return false;
    }
    std::string line;
    std::getline(stream, line);
    const auto close = line.rfind(')');
    if (close == std::string::npos || close + 2 >= line.size()) {
        return false;
    }
    std::istringstream fields(line.substr(close + 2));
    std::string token;
    std::uint64_t utime = 0;
    std::uint64_t stime = 0;
    // After the command name, field 3 (state) is token 0 and fields 14/15
    // (utime/stime) are tokens 11/12.
    for (int index = 0; index <= 12 && (fields >> token); ++index) {
        if (index == 11) {
            utime = std::strtoull(token.c_str(), nullptr, 10);
        } else if (index == 12) {
            stime = std::strtoull(token.c_str(), nullptr, 10);
        }
    }
    ticks = utime + stime;
    return true;
}

double BenchmarkMonitor::readCpuMhz(int cpu)
{
    return readDouble("/sys/devices/system/cpu/cpu" + std::to_string(cpu)
        + "/cpufreq/scaling_cur_freq", -1000.0)
        / 1000.0;
}

double BenchmarkMonitor::readThermal(const std::string& type)
{
    namespace fs = std::filesystem;
    std::error_code error;
    for (const auto& entry : fs::directory_iterator("/sys/class/thermal", error)) {
        if (error) {
            break;
        }
        if (readFile(entry.path().string() + "/type") != type) {
            continue;
        }
        return readDouble(entry.path().string() + "/temp") / 1000.0;
    }
    return -1.0;
}

} // namespace flyrat::pilot
