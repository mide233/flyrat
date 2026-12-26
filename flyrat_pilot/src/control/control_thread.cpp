// SPDX-License-Identifier: MIT
//
// Velocity-hold control thread. See control_thread.hpp.
#include "control/control_thread.hpp"

#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

#include "flyrat/estimation/imu_predictor.hpp"
#include "flyrat/thread_name.hpp"

namespace flyrat::pilot {

namespace {
using Clock = std::chrono::steady_clock;
}

void run_control_thread(const ControlThreadContext& ctx)
{
    try {
    flyrat::setThreadName("pilot-control");
    flyrat::pinThreadForRole(ctx.acro_controller != nullptr
        ? flyrat::ThreadRole::kControlMpc
        : flyrat::ThreadRole::kRealtimeIo);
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
    double last_block_log_s = 0.0;
    bool prev_takeoff_aborted = false;
    bool prev_land_touched_down = false;
    bool prev_thr_unlocked = true;
    flyrat::pilot::ControlMode prev_acro_mode = flyrat::pilot::ControlMode::kManual;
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
        const double epoch_now_s = ctx.clock
            ? ctx.clock->toEpoch(cycle_start)
            : std::chrono::duration<double>(
                  std::chrono::system_clock::now().time_since_epoch())
                  .count();

        // 200 Hz IMU forward state prediction from the latest 25 Hz VIO anchor
        // to compensate ~40-70 ms camera/OpenVINS + sample-and-hold latency.
        double pred_z = snap.position_z;
        Eigen::Vector3d pred_pos = snap.position_world;
        Eigen::Vector3d pred_vel = snap.velocity_world;
        Eigen::Vector3d pred_accel = Eigen::Vector3d::Zero();
        bool pred_accel_valid = false;
        double pred_body_accel_z = 0.0;
        bool pred_body_accel_z_valid = false;
        double pred_yaw = snap.yaw_rad;
        Eigen::Quaterniond pred_att = snap.body_to_world;
        Eigen::Vector3d pred_body_rates = Eigen::Vector3d::Zero();
        double pred_vio_stamp_s
            = snap.vio_epoch_s > 0.0 ? snap.vio_epoch_s : snap.vio_stamp_s;
        double pred_horizon_ms = 0.0;
        double pred_horizon_s = 0.0;
        double pred_dvz_imu = 0.0;
        double pred_dz_imu = 0.0;
        bool pred_used = false;
        if (ctx.options->imu_prediction && snap.vio_valid && vio_fresh
            && ctx.imu_buffer && snap.vio_epoch_s > 0.0) {
            flyrat::estimation::ImuAnchorState anchor;
            anchor.timestamp = snap.vio_epoch_s + snap.vio_time_offset_s;
            anchor.position = snap.position_world;
            anchor.velocity = snap.velocity_world;
            anchor.orientation = snap.body_to_world;
            anchor.bias_accel = snap.bias_valid
                ? snap.bias_accel
                : Eigen::Vector3d::Zero();
            anchor.bias_gyro = snap.bias_valid
                ? snap.bias_gyro
                : Eigen::Vector3d::Zero();
            anchor.valid = true;

            const auto raw_imu = ctx.imu_buffer->collect(
                anchor.timestamp - 0.010, epoch_now_s + 0.005);
            if (!raw_imu.empty()) {
                std::vector<flyrat::estimation::ImuPredictorSample> samples;
                samples.reserve(raw_imu.size());
                for (const auto& s : raw_imu) {
                    samples.push_back(flyrat::estimation::ImuPredictorSample {
                        s.timestamp, s.accel, s.gyro });
                }
                const auto pred
                    = flyrat::estimation::predict_state_from_imu(anchor, samples);
                if (pred.valid && pred.samples_used > 0) {
                    pred_pos = pred.position;
                    pred_z = pred.position.z();
                    pred_vel = pred.velocity;
                    pred_accel = pred.world_accel;
                    pred_accel_valid = pred.world_accel.allFinite();
                    pred_body_accel_z = pred.body_accel_z;
                    pred_body_accel_z_valid = pred.body_accel_z_valid;
                    pred_yaw = pred.yaw_rad;
                    pred_att = pred.orientation;
                    pred_body_rates = pred.body_rate;
                    pred_vio_stamp_s = pred.timestamp;
                    pred_horizon_s = pred.horizon_s;
                    pred_horizon_ms = pred.horizon_s * 1000.0;
                    pred_dvz_imu = pred.velocity.z() - anchor.velocity.z();
                    pred_dz_imu = pred.position.z()
                        - (anchor.position.z()
                            + anchor.velocity.z() * pred.horizon_s);
                    pred_used = true;
                }
            }
        }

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
                attitude = pred_att;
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
        input.vio_stamp_s = pred_vio_stamp_s;
        input.yaw_rad = pred_yaw;
        input.position_z = pred_z;
        input.velocity_world = pred_vel;
        input.accel_valid = pred_accel_valid;
        input.accel_world = pred_accel;
        input.tof_valid = tof_valid;
        input.tof_stamp_s = tof_stamp_s;
        input.tof_height_m = tof_height;
        input.corrected_vz = pred_vel.z();
        input.vertical_valid = snap.vertical_valid;
        if (snap.vertical_kalman_valid) {
            // Propagate the smooth IMU-aided VerticalKalman anchor forward
            // with damped/clamped 200 Hz IMU vertical delta so variable camera
            // latency cannot inject 2-3 Hz throttle buzz.
            const double v_hor = std::clamp(pred_horizon_s, 0.0, 0.05);
            input.position_z = snap.vertical_kalman_z
                + (pred_used
                        ? (snap.vertical_kalman_vz * v_hor
                            + std::clamp(pred_dz_imu, -0.02, 0.02))
                        : 0.0);
            input.velocity_world.z() = snap.vertical_kalman_vz
                + (pred_used ? std::clamp(0.4 * pred_dvz_imu, -0.08, 0.08) : 0.0);
            input.corrected_vz = input.velocity_world.z();
            input.use_vertical_kalman = true;
        }
        const bool vbat_fresh = snap.vbat_stamp_s > 0.0
            && (now_s - snap.vbat_stamp_s) <= 2.0;
        const bool rc_fresh = snap.rc_valid && snap.rc_stamp_s > 0.0
            && (now_s - snap.rc_stamp_s) <= 0.25;

        if (ctx.acro_controller != nullptr) {
            flyrat::pilot::AcroControllerInput ain;
            ain.now_s = now_s;
            ain.dt_s = dt;
            ain.msp_active = snap.msp_active && aux_clear_since_start;
            ain.msp_valid = snap.msp_valid && raw_fresh;
            ain.armed = snap.armed && status_fresh;
            ain.vio_valid = snap.vio_valid && vio_fresh;
            ain.position_world = pred_pos;
            ain.velocity_world = pred_vel;
            if (input.use_vertical_kalman) {
                ain.position_world.z() = input.position_z;
                ain.velocity_world.z() = input.velocity_world.z();
            }
            ain.use_vertical_kalman = input.use_vertical_kalman;
            ain.attitude_world_body = pred_att;
            ain.body_rates_flu = pred_body_rates;
            ain.body_accel_z = pred_body_accel_z;
            ain.body_accel_z_valid = pred_body_accel_z_valid;
            ain.rc_throttle_pulse = snap.rc_throttle_pulse;
            ain.rc_throttle_valid = rc_fresh;
            ain.fc_attitude_valid = snap.fc_attitude_valid && attitude_fresh;
            ain.fc_attitude_world_body
                = Eigen::AngleAxisd(-snap.fc_yaw_rad, Eigen::Vector3d::UnitZ())
                * Eigen::AngleAxisd(snap.fc_pitch_rad, Eigen::Vector3d::UnitY())
                * Eigen::AngleAxisd(snap.fc_roll_rad, Eigen::Vector3d::UnitX());
            ain.tof_valid = tof_valid;
            ain.tof_stamp_s = tof_stamp_s;
            ain.tof_height_m = tof_height;
            ain.front_tof_min_m = snap.front_tof_min_m;
            ain.vbat_valid = snap.vbat_valid && vbat_fresh;
            ain.vbat_v = snap.vbat_v;
            ain.raw_rc = snap.raw_rc;

            flyrat::pilot::AcroControllerOutput aout;
            if (ctx.occ_mutex && ctx.occ_grid) {
                std::lock_guard<std::mutex> lock(*ctx.occ_mutex);
                ain.occ_grid = ctx.occ_grid;
                aout = ctx.acro_controller->update(ain);
            } else {
                aout = ctx.acro_controller->update(ain);
            }
            if (aout.engage_blocked_vio && ain.msp_active && ain.armed
                && (now_s - last_block_log_s >= 1.0)) {
                last_block_log_s = now_s;
                std::cerr << "control: ACRO engage blocked by VIO health interlock"
                          << " (z=" << ain.position_world.z()
                          << " tof=" << ain.tof_height_m
                          << " |v|=" << ain.velocity_world.norm()
                          << " vio_valid=" << (ain.vio_valid ? 1 : 0) << ")\n";
            }
            if (aout.mode != prev_acro_mode) {
                std::cerr << "control: ACRO mode "
                          << flyrat::pilot::controlModeName(prev_acro_mode)
                          << " -> " << flyrat::pilot::controlModeName(aout.mode)
                          << " (z=" << ain.position_world.z()
                          << " tof=" << ain.tof_height_m
                          << " thr_unlocked=" << (aout.throttle_stick_unlocked ? 1 : 0)
                          << ")\n";
                prev_acro_mode = aout.mode;
            }
            if (aout.takeoff_aborted && !prev_takeoff_aborted) {
                std::cerr << "control: ACRO ground takeoff ABORTED (latched until AUX4 low or disarm)"
                          << " (z=" << ain.position_world.z()
                          << " tof=" << ain.tof_height_m << ")\n";
            }
            prev_takeoff_aborted = aout.takeoff_aborted;
            if (aout.land_touched_down && !prev_land_touched_down) {
                std::cerr << "control: ACRO auto-land TOUCHDOWN (idle latched until AUX4 low or disarm)\n";
            }
            prev_land_touched_down = aout.land_touched_down;
            if (aout.throttle_stick_unlocked && !prev_thr_unlocked
                && aout.mode == flyrat::pilot::ControlMode::kVelocity) {
                std::cerr << "control: ACRO throttle stick unlocked in hover band"
                          << " (raw_thr=" << ain.raw_rc[2] << " us)\n";
            }
            prev_thr_unlocked = aout.throttle_stick_unlocked;
            if (!ctx.options->control_dry_run && aout.send_rc) {
                ctx.msp->send_rc(std::vector<std::uint16_t>(
                    aout.channels.begin(), aout.channels.end()));
            }
            if ((*ctx.control_log)) {
                (*ctx.control_log) << now_s << ','
                    << flyrat::pilot::controlModeName(aout.mode) << ','
                    << (ctx.acro_controller->latched() ? 1 : 0) << ','
                    << (ain.msp_active ? 1 : 0) << ','
                    << (ain.msp_valid ? 1 : 0) << ','
                    << (ain.armed ? 1 : 0) << ','
                    << (ain.vio_valid ? 1 : 0) << ','
                    << pred_yaw << ','
                    << pred_vel.x() << ',' << pred_vel.y() << ','
                    << aout.vel_ref.x() << ',' << aout.vel_ref.y() << ','
                    << aout.pos_ref.x() << ',' << aout.pos_ref.y() << ','
                    << aout.pos_ref.z() << ',' << ain.velocity_world.z() << ','
                    << aout.body_rates_cmd.x() << ',' << aout.body_rates_cmd.y() << ','
                    << aout.body_rates_cmd.z() << ',' << aout.thrust_accel << ','
                    << aout.throttle << ',' << aout.channels[3] << ','
                    << (tof_valid ? 1 : 0) << ',' << tof_height << ','
                    << (aout.shield_braking ? 1 : 0) << ','
                    << aout.channels[0] << ',' << aout.channels[1] << ','
                    << aout.channels[2] << ',' << ain.position_world.z() << ','
                    << aout.esdf_dist_m << ',' << aout.solve_time_ms << ','
                    << aout.vbat_v << ',' << aout.vbat_scale << ','
                    << aout.thrust_to_accel << ',' << ain.rc_throttle_pulse << ','
                    << (aout.throttle_stick_unlocked ? 1 : 0) << '\n';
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
            continue;
        }

        input.vbat_valid = snap.vbat_valid && vbat_fresh;
        input.vbat_v = snap.vbat_v;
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
                        << output.hold_z << ','
                        << pred_horizon_ms << ','
                        << output.vbat_v << ','
                        << output.vbat_scale << '\n';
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
