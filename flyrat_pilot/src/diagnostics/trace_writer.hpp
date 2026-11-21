// SPDX-License-Identifier: MIT
//
// Per-frame timing trace for the pilot.
//
// --trace DIR writes one CSV row per processed frame plus a percentile summary
// at exit. The writer is deliberately self-contained: it only records what the
// main loop hands it, so timing analysis can be read (and changed) without
// touching the SLAM pipeline.
#pragma once

#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace flyrat::pilot {

// Latency samples used by --trace. Percentiles are computed at exit because the
// pilot leaves with std::_Exit(0) and never runs destructors.
struct TraceSamples {
    std::vector<double> values;

    void add(double value) { values.push_back(value); }

    double percentile(double fraction) const;
    double mean() const;
    double standard_deviation() const;
    double maximum() const;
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
    bool open(const std::string& directory);
    bool enabled() const { return stream_.is_open(); }
    void row(const TraceRow& row);
    void summary() const;
    void close() { stream_.close(); }

private:
    static void report(const char* name, const TraceSamples& samples);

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

} // namespace flyrat::pilot
