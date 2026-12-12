// SPDX-License-Identifier: MIT
//
// Velocity-hold control thread. See control_thread.hpp.
#include "control/control_thread.hpp"

#include <chrono>
#include <iostream>
#include <thread>

#include "flyrat/thread_name.hpp"

namespace flyrat::pilot {

namespace {
using Clock = std::chrono::steady_clock;
}

void run_control_thread(const ControlThreadContext& ctx)
{
    try {
    flyrat::setThreadName("pilot-control");
    flyrat::pinThreadToCores({ 0 });
    flyrat::setThreadRealtimePriority(25);
    const auto period = std::chrono::microseconds(
        static_cast<std::int64_t>(
            1.0e6 / static_cast<double>(ctx.options->control_rate_hz)));
    auto next = Clock::now();
    double last_s = 0.0;
    std::uint64_t log_counter = 0;
    bool aux_clear_since_start = false;
    bool aux_high_reported = false;
    double last_raw_log_s = 0.0;
    while (!(*ctx.stop) && !(*ctx.control_stop)) {
        const auto cycle_start = Clock::now();
        const double now_s = std::chrono::duration<double>(
            cycle_start.time_since_epoch())
                                 .count();
        ControlState snap;
        {
            std::lock_guard<std::mutex> lock(ctx.snapshot->mutex);
            snap = ctx.snapshot->state;
        }
        double dt = last_s > 0.0 ? now_s - last_s
                                 : 1.0 / ctx.options->control_rate_hz;
        last_s = now_s;
        if (dt <= 0.0 || dt > 0.25) {
            dt = 1.0 / ctx.options->control_rate_hz;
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
            std::lock_guard<std::mutex> lock((*ctx.tof_mutex));
            tof_frame = (*ctx.latest_down_tof);
            tof_stamp_s = (*ctx.latest_down_tof_stamp_s);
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
                // Betaflight MSP_ATTITUDE yaw is CW-positive (NED); negate to
                // match ROS FLU (+z CCW) for downward ToF ray tilt projection.
                attitude
                    = Eigen::AngleAxisd(-snap.fc_yaw_rad,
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
            const double epoch_now_s = ctx.clock
                ? ctx.clock->toEpoch(Clock::now())
                : std::chrono::duration<double>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count();
            const double tof_age_s = epoch_now_s - tof_stamp_s;
            if (have_attitude && tof_age_s >= 0.0
                && tof_age_s < 0.2) {
                const auto height
                    = flyrat::estimation::extract_downward_height(
                        *tof_frame, attitude,
                        tof_stamp_s - ctx.options->tof_delay_ms / 1000.0,
                        (*ctx.tof_height_config));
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
        input.vio_stamp_s = snap.vio_stamp_s;
        input.yaw_rad = snap.yaw_rad;
        input.position_z = snap.position_z;
        input.velocity_world = snap.velocity_world;
        input.tof_valid = tof_valid;
        input.tof_stamp_s = tof_stamp_s;
        input.tof_height_m = tof_height;
        input.corrected_vz = snap.corrected_vz;
        input.vertical_valid = snap.vertical_valid;
        input.raw_rc = snap.raw_rc;

        const auto output = ctx.controller->update(input);
        if (!ctx.options->control_dry_run && output.send_rc) {
            ctx.msp->send_rc(std::vector<std::uint16_t>(
                output.channels.begin(), output.channels.end()));
        }
        if ((*ctx.control_log)) {
            (*ctx.control_log) << now_s << ','
                        << flyrat::pilot::controlModeName(output.mode)
                        << ',' << (ctx.controller->latched() ? 1 : 0)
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
                        << ',' << output.hold_height << ','
                        << output.channels[0] << ','
                        << output.channels[1] << ','
                        << output.channels[2] << ','
                        << output.position_z << ','
                        << output.hold_z << '\n';
            if (++log_counter % 10 == 0) {
                (*ctx.control_log).flush();
            }
        }

        next += period;
        const auto after = Clock::now();
        if (next < after - period) {
            next = after;
        }
        std::this_thread::sleep_until(next);
    }    } catch (const std::exception& error) {
        std::cerr << "flyrat_pilot: control thread failed: " << error.what()
                  << "\n";
        *ctx.stop = true;
    } catch (...) {
        std::cerr << "flyrat_pilot: control thread failed: unknown exception\n";
        *ctx.stop = true;
    }
    *ctx.control_stop = true;
}

} // namespace flyrat::pilot
