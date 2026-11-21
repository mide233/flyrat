// SPDX-License-Identifier: MIT
//
// Per-frame timing trace writer. See trace_writer.hpp for the contract.
#include "diagnostics/trace_writer.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <system_error>

namespace flyrat::pilot {

double TraceSamples::percentile(double fraction) const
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

double TraceSamples::mean() const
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

double TraceSamples::standard_deviation() const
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

double TraceSamples::maximum() const
{
    return values.empty() ? 0.0
                          : *std::max_element(values.begin(), values.end());
}

bool TraceWriter::open(const std::string& directory)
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

void TraceWriter::row(const TraceRow& row)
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

void TraceWriter::summary() const
{
    if (!enabled()) {
        return;
    }
    std::cerr << "flyrat_pilot: trace rows=" << rows_ << " file=" << path_
              << " tof_valid=" << tof_valid_ << "/" << rows_
              << " vertical_valid=" << vertical_valid_ << "/" << rows_ << "\n";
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

void TraceWriter::report(const char* name, const TraceSamples& samples)
{
    std::cerr << "flyrat_pilot: trace " << name
              << " p50=" << samples.percentile(0.50)
              << " p95=" << samples.percentile(0.95)
              << " p99=" << samples.percentile(0.99)
              << " max=" << samples.maximum() << "\n";
}

} // namespace flyrat::pilot
