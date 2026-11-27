#ifndef DRIVETRAIN_H
#define DRIVETRAIN_H

#include <algorithm> // std::max
#include <cmath>     // std::fabs, std::isfinite
#include "ladrc2.h"  // Ladrc2 active-brake position hold
#include "quintic.h" // QuinticCurve joystick shaper
#include "tuning.h"  // RobotTuning driver gains, slew limits, voltage limits

#ifdef VexV5
#include "vex.h"     // VEX Robotics V5 API (vex::brakeType, vex::coast, etc.)
#endif

// ============================================================================
// Tank Drivetrain Output Layer & Pure-C++11 Driver Ergonomics Helpers
// ============================================================================
// The ONLY place that commands the four chassis motors. Driver control and
// every autonomous motion (drive, turn, bdrive, sdrive) route through here so
// the left and right sides are always driven by the same code path.
//
// Sign convention (both sides):
//   +volts = wheel drives the robot forward
//   left > right  = robot turns right (clockwise)
// Motor direction reversal is handled once in robot.cpp, never here.
// ============================================================================

// Pure-C++11 clamping helper (C++11 compatible, no std::clamp dependency)
inline double ClampDriverDouble(double value, double lo, double hi)
{
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

// Output packet from ComputeArcadeDriverVoltages()
struct DriverArcadeOutput
{
    double left_volts;   // Slew-limited left side voltage command (Volts)
    double right_volts;  // Slew-limited right side voltage command (Volts)
    double max_volts;    // Effective height-scaled speed ceiling (Volts)
    double slew_v_per_s; // Effective height-scaled slew rate (Volts/sec)
    bool in_deadband;    // True when sticks request zero motion

    DriverArcadeOutput()
        : left_volts(0.0),
          right_volts(0.0),
          max_volts(0.0),
          slew_v_per_s(0.0),
          in_deadband(true)
    {
    }
};

// Stateful per-side voltage slew-rate limiter for anti-tip acceleration control
struct DriverSlewLimiter
{
    double prev_left_v;
    double prev_right_v;

    DriverSlewLimiter()
        : prev_left_v(0.0),
          prev_right_v(0.0)
    {
    }

    // Resets both side voltage memories to 0.0 V
    void Reset()
    {
        prev_left_v = 0.0;
        prev_right_v = 0.0;
    }

    // Synchronizes internal slew memory to externally applied voltages
    void SetState(double left_v, double right_v)
    {
        prev_left_v = std::isfinite(left_v) ? left_v : 0.0;
        prev_right_v = std::isfinite(right_v) ? right_v : 0.0;
    }

    // Applies per-side slew limiting: |v − v_prev| ≤ slew_rate_v_per_s · dt_s.
    // A non-positive slew_rate_v_per_s bypasses slew limiting (pass-through).
    void Limit(double target_left_v, double target_right_v,
               double slew_rate_v_per_s, double dt_s,
               double& out_left_v, double& out_right_v)
    {
        if (!std::isfinite(target_left_v) || !std::isfinite(target_right_v)) {
            Reset();
            out_left_v = 0.0;
            out_right_v = 0.0;
            return;
        }

        if (!std::isfinite(slew_rate_v_per_s) || slew_rate_v_per_s <= 0.0) {
            prev_left_v = target_left_v;
            prev_right_v = target_right_v;
            out_left_v = prev_left_v;
            out_right_v = prev_right_v;
            return;
        }

        const double dt = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : 0.0;
        const double max_delta = slew_rate_v_per_s * dt;

        const double dl = ClampDriverDouble(target_left_v - prev_left_v, -max_delta, max_delta);
        const double dr = ClampDriverDouble(target_right_v - prev_right_v, -max_delta, max_delta);

        prev_left_v += dl;
        prev_right_v += dr;
        out_left_v = prev_left_v;
        out_right_v = prev_right_v;
    }
};

// Optional LADRC active-brake helper (resists coast drift & pushing via ZOH ESO
// without harsh firmware hold heating when sticks are inside deadband)
struct DriverActiveBrake
{
    bool latched;
    double latch_left_in;
    double latch_right_in;
    Ladrc2 left_ladrc;
    Ladrc2 right_ladrc;

    DriverActiveBrake()
        : latched(false),
          latch_left_in(0.0),
          latch_right_in(0.0),
          left_ladrc(tuning.drive_wc(), tuning.drive_b0, tuning.drive_wo(), tuning.drive_max_disturb),
          right_ladrc(tuning.drive_wc(), tuning.drive_b0, tuning.drive_wo(), tuning.drive_max_disturb)
    {
    }

    // Clears latched hold reference and resets observers when leaving deadband
    void Release()
    {
        latched = false;
        latch_left_in = 0.0;
        latch_right_in = 0.0;
        left_ladrc.Reset(0.0, 0.0);
        right_ladrc.Reset(0.0, 0.0);
    }

    // Latches left/right wheel positions on the first deadband cycle, then runs
    // independent per-side LADRC position holds clamped to ±max_brake_v (default 3.0 V).
    void Update(double dt_s,
                double left_pos_in, double right_pos_in,
                double& out_left_v, double& out_right_v,
                double max_brake_v = 3.0,
                const RobotTuning& cfg = tuning)
    {
        if (!std::isfinite(dt_s) || dt_s <= 0.0 || dt_s > 1.0 ||
            !std::isfinite(left_pos_in) || !std::isfinite(right_pos_in) ||
            !std::isfinite(max_brake_v) || max_brake_v <= 0.0 ||
            !std::isfinite(cfg.drive_b0) || cfg.drive_b0 <= 1e-6 ||
            !std::isfinite(cfg.drive_settle_time) || cfg.drive_settle_time <= 1e-4) {
            out_left_v = 0.0;
            out_right_v = 0.0;
            return;
        }

        if (!latched) {
            latch_left_in = left_pos_in;
            latch_right_in = right_pos_in;
            left_ladrc = Ladrc2(cfg.drive_wc(), cfg.drive_b0, cfg.drive_wo(), cfg.drive_max_disturb);
            right_ladrc = Ladrc2(cfg.drive_wc(), cfg.drive_b0, cfg.drive_wo(), cfg.drive_max_disturb);
            left_ladrc.Reset(left_pos_in, 0.0);
            right_ladrc.Reset(right_pos_in, 0.0);
            latched = true;
            out_left_v = 0.0;
            out_right_v = 0.0;
            return;
        }

        const double raw_l = left_ladrc.Update(dt_s, left_pos_in, latch_left_in, 0.0, 0.0);
        const double raw_r = right_ladrc.Update(dt_s, right_pos_in, latch_right_in, 0.0, 0.0);
        out_left_v = ClampDriverDouble(raw_l, -max_brake_v, max_brake_v);
        out_right_v = ClampDriverDouble(raw_r, -max_brake_v, max_brake_v);
        left_ladrc.SetAppliedInput(out_left_v);
        right_ladrc.SetAppliedInput(out_right_v);
    }
};

// Snapshot of hardware installation and thermal/current diagnostics across the robot
struct HardwareHealthSummary
{
    int drive_motors_installed;      // Installed 6:1 drive motors (0..4)
    int cascade_motors_installed;    // Installed 18:1 cascade lift motors (0..2)
    bool chainbar_motor_installed;   // True if 18:1 chainbar motor is detected
    bool imu_installed;              // True if V5 Inertial sensor is detected
    bool cascade_rotation_installed; // True if cascade rotation sensor is detected
    bool chainbar_rotation_installed;// True if chainbar rotation sensor is detected
    double max_drive_temp_c;         // Peak temperature across installed drive motors (°C)
    double max_drive_current_a;      // Peak current magnitude across installed drive motors (Amps)
    double max_all_temp_c;           // Peak temperature across all 7 installed motors (°C)
    bool drive_overheating;          // True if max_drive_temp_c ≥ 55.0 °C (V5 motor throttle threshold)
    bool all_required_ok;            // True if all 7 motors & 3 smart-port sensors are installed

    HardwareHealthSummary()
        : drive_motors_installed(0),
          cascade_motors_installed(0),
          chainbar_motor_installed(false),
          imu_installed(false),
          cascade_rotation_installed(false),
          chainbar_rotation_installed(false),
          max_drive_temp_c(0.0),
          max_drive_current_a(0.0),
          max_all_temp_c(0.0),
          drive_overheating(false),
          all_required_ok(false)
    {
    }
};

// Pure-C++11 arcade / curvature driver voltage computation with height-scaled
// anti-tip slew rate limiting, height-scaled speed ceiling, and proportional
// voltage desaturation.
inline DriverArcadeOutput ComputeArcadeDriverVoltages(
    double throttle_pct,
    double turn_pct,
    double dt_s,
    double lift_height_norm,
    const QuinticCurve& throttle_curve,
    const QuinticCurve& turn_curve,
    DriverSlewLimiter& slew_limiter,
    bool curvature_mode,
    const RobotTuning& cfg = tuning)
{
    DriverArcadeOutput out;

    const double thr_clamped = std::isfinite(throttle_pct)
                                   ? ClampDriverDouble(throttle_pct, -100.0, 100.0)
                                   : 0.0;
    const double trn_clamped = std::isfinite(turn_pct)
                                   ? ClampDriverDouble(turn_pct, -100.0, 100.0)
                                   : 0.0;
    const double lift_h = std::isfinite(lift_height_norm)
                              ? ClampDriverDouble(lift_height_norm, 0.0, 1.0)
                              : 0.0;

    // Height-scaled anti-tip slew rate and speed ceiling
    const double slew_raised_scale = std::isfinite(cfg.driver_slew_raised_scale)
                                         ? ClampDriverDouble(cfg.driver_slew_raised_scale, 0.0, 1.0)
                                         : 1.0;
    const double base_slew = (std::isfinite(cfg.driver_slew_v_per_s) && cfg.driver_slew_v_per_s > 0.0)
                                 ? cfg.driver_slew_v_per_s
                                 : 0.0;
    const double slew_rate = base_slew * (1.0 - lift_h * (1.0 - slew_raised_scale));

    const double speed_raised_scale = std::isfinite(cfg.driver_speed_raised_scale)
                                          ? ClampDriverDouble(cfg.driver_speed_raised_scale, 0.0, 1.0)
                                          : 1.0;
    const double base_max_v = (std::isfinite(cfg.max_voltage) && cfg.max_voltage > 0.0)
                                  ? cfg.max_voltage
                                  : 0.0;
    const double max_v = base_max_v * (1.0 - lift_h * (1.0 - speed_raised_scale));

    out.max_volts = max_v;
    out.slew_v_per_s = slew_rate;

    // Quintic joystick shaping
    const double fwd_shaped = throttle_curve.Calculate(thr_clamped);
    double turn_shaped = turn_curve.Calculate(trn_clamped);

    // Optional Curvature ("Cheesy") Drive:
    //   |fwd_norm| ≥ 0.15 → scale turn by |fwd_norm| for constant-curvature arcs
    //   |fwd_norm| < 0.15 → quick-turn (unscaled) so point turns stay crisp
    if (curvature_mode) {
        const double fwd_norm = fwd_shaped / 100.0;
        if (std::fabs(fwd_norm) >= 0.15) {
            turn_shaped *= std::fabs(fwd_norm);
        }
    }

    out.in_deadband = (fwd_shaped == 0.0 && turn_shaped == 0.0);

    // Map shaped inputs to voltages using non-saturating gains (0.12 / 0.11 V/%)
    const double accel_gain = (std::isfinite(cfg.driver_accel_gain) && cfg.driver_accel_gain > 0.0)
                                  ? cfg.driver_accel_gain
                                  : 0.0;
    const double turn_gain = (std::isfinite(cfg.driver_turn_gain) && cfg.driver_turn_gain > 0.0)
                                 ? cfg.driver_turn_gain
                                 : 0.0;

    const double v_fwd = fwd_shaped * accel_gain;
    const double v_turn = turn_shaped * turn_gain;

    double target_left = v_fwd + v_turn;
    double target_right = v_fwd - v_turn;

    // Proportional voltage desaturation against height-scaled ceiling max_v
    const double peak = std::max(std::fabs(target_left), std::fabs(target_right));
    if (peak > max_v && peak > 1e-9) {
        const double scale = max_v / peak;
        target_left *= scale;
        target_right *= scale;
    }

    // Per-side voltage slew-rate limiting
    slew_limiter.Limit(target_left, target_right, slew_rate, dt_s,
                       out.left_volts, out.right_volts);

    return out;
}

// Convenience overload using standard 5% deadband quintic throttle/turn curves
inline DriverArcadeOutput ComputeArcadeDriverVoltages(
    double throttle_pct,
    double turn_pct,
    double dt_s,
    double lift_height_norm,
    DriverSlewLimiter& slew_limiter,
    bool curvature_mode = false,
    const RobotTuning& cfg = tuning)
{
    const QuinticCurve default_throttle_curve(5.0, 0.25, 0.75);
    const QuinticCurve default_turn_curve(5.0, 0.35, 0.65);
    return ComputeArcadeDriverVoltages(throttle_pct,
                                       turn_pct,
                                       dt_s,
                                       lift_height_norm,
                                       default_throttle_curve,
                                       default_turn_curve,
                                       slew_limiter,
                                       curvature_mode,
                                       cfg);
}

#ifdef VexV5

class Drivetrain
{
public:
    // Constructor setting joystick deadband for the quintic driver curves
    explicit Drivetrain(double deadband_pct = 5.0);

    // Commands left and right side voltages, scaling both proportionally if either exceeds max_voltage
    void SetVoltage(double left_volts, double right_volts);

    // Stops all four drive motors with the given brake mode (default: coast to avoid overheating)
    void Stop(vex::brakeType mode = vex::coast);

    // Backward-compatible quintic arcade driver control (dt_s = 0.02s, lift stowed)
    void Arcade(double fwd_pct, double turn_pct);

    // Full anti-tip arcade/curvature driver control with height-scaled slew/speed ceiling
    void Arcade(double fwd_pct,
                double turn_pct,
                double dt_s,
                double lift_height_norm = 0.0);

    // Resets slew-rate limiter memory and releases any latched active-brake hold reference
    void ResetSlew();

    // Enables/disables defense/climbing hold mode (vex::hold when sticks are neutral)
    void SetHoldMode(bool hold);
    bool IsHoldMode() const { return hold_mode_; }

    // Enables/disables Curvature ("Cheesy") Drive (overrides tuning.driver_use_curvature)
    void SetCurvatureDrive(bool enabled);
    bool IsCurvatureDrive() const;

    // Checks all four drive motors are plugged in; prints any missing motor to the Brain screen
    bool CheckMotors();

    // Checks all robot motors & sensors; optionally prints missing/overheating alerts to Brain screen
    bool CheckAllHardware(bool print_to_brain = true);

    // Returns structured installation, temperature, and current summary across robot hardware
    HardwareHealthSummary GetHardwareSummary() const;

    // Peak temperature (°C) across the 4 installed drive motors (0.0 if none installed)
    double GetMaxMotorTempC() const;

    // Peak electrical current magnitude (Amps) across the 4 installed drive motors (0.0 if none)
    double GetMaxMotorCurrentA() const;

    // Last voltage commanded to the left side (Volts)
    double left_volts() const { return left_volts_; }

    // Last voltage commanded to the right side (Volts)
    double right_volts() const { return right_volts_; }

    // Last effective height-scaled voltage ceiling and slew rate computed by Arcade()
    double last_max_voltage() const { return last_max_volts_; }
    double last_slew_rate() const { return last_slew_rate_; }

private:
    QuinticCurve throttle_curve_;    // Forward/reverse joystick shaper (Axis 3)
    QuinticCurve turn_curve_;        // Steering joystick shaper (Axis 1)
    DriverSlewLimiter slew_limiter_; // Per-side anti-tip voltage slew limiter
    DriverActiveBrake active_brake_; // Optional LADRC active-brake hold when idle
    double left_volts_;              // Last commanded left side voltage
    double right_volts_;             // Last commanded right side voltage
    double last_max_volts_;          // Effective height-scaled speed ceiling
    double last_slew_rate_;          // Effective height-scaled slew rate
    bool hold_mode_;                 // true = vex::hold when idle, false = vex::coast / active brake
    bool curvature_overridden_;      // true once SetCurvatureDrive() is explicitly called
    bool curvature_mode_;            // Runtime override for curvature drive
};

// Global drivetrain instance shared by driver control and autonomous
extern Drivetrain chassis;

#endif // VexV5

#endif // DRIVETRAIN_H
