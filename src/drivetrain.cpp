#include "drivetrain.h" // Include Drivetrain & pure-C++ driver ergonomics declarations
#include <algorithm>    // Include std::max
#include <cmath>        // Include std::fabs, std::isfinite

#ifdef VexV5
#include "robot.h"      // Include chassis motors, manipulator motors, and sensors

namespace
{
    const double kDriveOverheatTempC = 55.0;
    const double kDefaultDriverDtS = 0.02;

    double ReadMotorTempC(vex::motor& m)
    {
        if (!m.installed()) {
            return 0.0;
        }
        const double temp_c = m.temperature(vex::temperatureUnits::celsius);
        return (std::isfinite(temp_c) && temp_c > 0.0) ? temp_c : 0.0;
    }

    double ReadMotorCurrentA(vex::motor& m)
    {
        if (!m.installed()) {
            return 0.0;
        }
        const double curr_a = std::fabs(m.current(vex::currentUnits::amp));
        return std::isfinite(curr_a) ? curr_a : 0.0;
    }
} // namespace

// Global drivetrain instance with a 5% joystick deadband
Drivetrain chassis(5.0);

// Constructor: throttle curve 25% linear / 75% quintic, turn curve 35% linear / 65% quintic
Drivetrain::Drivetrain(double deadband_pct)
    : throttle_curve_(deadband_pct, 0.25, 0.75), // Throttle shaper
      turn_curve_(deadband_pct, 0.35, 0.65),     // Steering shaper
      slew_limiter_(),                           // Anti-tip voltage slew limiter
      active_brake_(),                           // Optional soft active-brake latch
      left_volts_(0.0),                          // No left command yet
      right_volts_(0.0),                         // No right command yet
      last_max_volts_(0.0),                      // Updated on each Arcade() call
      last_slew_rate_(0.0),                      // Updated on each Arcade() call
      hold_mode_(false),                         // Default idle stop mode is vex::coast
      curvature_overridden_(false),              // Follow tuning.driver_use_curvature until overridden
      curvature_mode_(false)                     // Runtime override value
{
}

// Commands both sides, preserving the left:right ratio when saturated
void Drivetrain::SetVoltage(double left_volts, double right_volts)
{
    if (!std::isfinite(left_volts) || !std::isfinite(right_volts)) { // Never send NaN/Inf to the motors
        Stop(vex::brake);                                            // Fail safe: brake the chassis
        return;
    }

    const double limit = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                             ? tuning.max_voltage
                             : 0.0;
    if (limit <= 0.0) {
        Stop(vex::coast);
        return;
    }

    const double peak = std::max(std::fabs(left_volts), std::fabs(right_volts)); // Largest requested magnitude
    if (peak > limit) {                                                          // Either side exceeds the limit
        const double scale = limit / peak;                                       // Common scale keeps turn arc unchanged
        left_volts *= scale;                                                     // Scale left side
        right_volts *= scale;                                                    // Scale right side
    }

    left_front.spin(vex::forward, left_volts, vex::volt);   // Front-left
    left_rear.spin(vex::forward, left_volts, vex::volt);    // Rear-left
    right_front.spin(vex::forward, right_volts, vex::volt); // Front-right
    right_rear.spin(vex::forward, right_volts, vex::volt);  // Rear-right

    left_volts_ = left_volts;   // Record left command
    right_volts_ = right_volts; // Record right command
}

// Stops all four drive motors and clears slew / active-brake state
void Drivetrain::Stop(vex::brakeType mode)
{
    left_front.stop(mode);  // Front-left
    left_rear.stop(mode);   // Rear-left
    right_front.stop(mode); // Front-right
    right_rear.stop(mode);  // Rear-right
    left_volts_ = 0.0;      // Clear left command
    right_volts_ = 0.0;     // Clear right command
    slew_limiter_.Reset();  // Ramp cleanly from 0 V on next drive command
    active_brake_.Release();
}

// Resets slew-rate limiter memory and releases any latched active-brake reference
void Drivetrain::ResetSlew()
{
    slew_limiter_.Reset();
    active_brake_.Release();
}

// Enables/disables defense/climbing hold mode when sticks are in deadband
void Drivetrain::SetHoldMode(bool hold)
{
    hold_mode_ = hold;
    if (hold_mode_) {
        active_brake_.Release();
    }
}

// Enables/disables Curvature ("Cheesy") Drive at runtime
void Drivetrain::SetCurvatureDrive(bool enabled)
{
    curvature_overridden_ = true;
    curvature_mode_ = enabled;
}

bool Drivetrain::IsCurvatureDrive() const
{
    return curvature_overridden_ ? curvature_mode_ : tuning.driver_use_curvature;
}

// Backward-compatible 2-argument quintic arcade overload
void Drivetrain::Arcade(double fwd_pct, double turn_pct)
{
    Arcade(fwd_pct, turn_pct, kDefaultDriverDtS, 0.0);
}

// Full anti-tip arcade/curvature driver control with height-scaled slew/speed ceiling
// and coast / hold / active-brake idle ergonomics
void Drivetrain::Arcade(double fwd_pct,
                        double turn_pct,
                        double dt_s,
                        double lift_height_norm)
{
    const DriverArcadeOutput out = ComputeArcadeDriverVoltages(
        fwd_pct,
        turn_pct,
        dt_s,
        lift_height_norm,
        throttle_curve_,
        turn_curve_,
        slew_limiter_,
        IsCurvatureDrive(),
        tuning);

    last_max_volts_ = out.max_volts;
    last_slew_rate_ = out.slew_v_per_s;

    if (out.in_deadband) {
        if (hold_mode_) {
            // Defense / climbing hold mode
            Stop(vex::hold);
        } else if (std::isfinite(tuning.driver_active_brake_max_v) &&
                   tuning.driver_active_brake_max_v > 0.0) {
            // Clamped LADRC active brake resists coast drift and external pushing
            // without triggering high-current firmware hold heating
            double brake_left_v = 0.0;
            double brake_right_v = 0.0;
            const double dt_safe = (std::isfinite(dt_s) && dt_s > 0.0) ? dt_s : kDefaultDriverDtS;
            active_brake_.Update(dt_safe,
                                 average_left_inches(),
                                 average_right_inches(),
                                 brake_left_v,
                                 brake_right_v,
                                 tuning.driver_active_brake_max_v,
                                 tuning);
            SetVoltage(brake_left_v, brake_right_v);
            slew_limiter_.SetState(left_volts_, right_volts_);
        } else {
            // Default idle stop mode: coast prevents drive motor overheating and tipping
            Stop(vex::coast);
        }
        return;
    }

    active_brake_.Release();
    SetVoltage(out.left_volts, out.right_volts);
    slew_limiter_.SetState(left_volts_, right_volts_);
}

// Verifies every drive motor is detected on its smart port
bool Drivetrain::CheckMotors()
{
    struct Entry { vex::motor& motor; const char* name; };
    Entry entries[] = {
        {left_front, "Left Front"},
        {left_rear, "Left Rear"},
        {right_front, "Right Front"},
        {right_rear, "Right Rear"},
    };

    bool all_ok = true;
    int32_t row = 20;
    for (Entry& e : entries) {
        if (!e.motor.installed()) {
            if (all_ok) {
                Brain.Screen.setPenColor(vex::color(255, 100, 100));
            }
            Brain.Screen.printAt(20, row, true, "DRIVE MOTOR MISSING: %s (port %d)",
                                 e.name, static_cast<int>(e.motor.index()) + 1);
            row += 20;
            all_ok = false;
        }
    }
    if (!all_ok) {
        Controller.rumble("---");
    }
    return all_ok;
}

// Returns peak temperature (°C) across the 4 installed drive motors
double Drivetrain::GetMaxMotorTempC() const
{
    vex::motor* drive_motors[4] = { &left_front, &left_rear, &right_front, &right_rear };
    double max_temp = 0.0;
    for (int i = 0; i < 4; ++i) {
        max_temp = std::max(max_temp, ReadMotorTempC(*drive_motors[i]));
    }
    return max_temp;
}

// Returns peak current magnitude (Amps) across the 4 installed drive motors
double Drivetrain::GetMaxMotorCurrentA() const
{
    vex::motor* drive_motors[4] = { &left_front, &left_rear, &right_front, &right_rear };
    double max_curr = 0.0;
    for (int i = 0; i < 4; ++i) {
        max_curr = std::max(max_curr, ReadMotorCurrentA(*drive_motors[i]));
    }
    return max_curr;
}

// Gathers structured installation, temperature, and current diagnostics across robot hardware
HardwareHealthSummary Drivetrain::GetHardwareSummary() const
{
    HardwareHealthSummary s;

    vex::motor* drive_motors[4] = { &left_front, &left_rear, &right_front, &right_rear };
    for (int i = 0; i < 4; ++i) {
        if (drive_motors[i]->installed()) {
            ++s.drive_motors_installed;
            const double t = ReadMotorTempC(*drive_motors[i]);
            const double c = ReadMotorCurrentA(*drive_motors[i]);
            s.max_drive_temp_c = std::max(s.max_drive_temp_c, t);
            s.max_drive_current_a = std::max(s.max_drive_current_a, c);
            s.max_all_temp_c = std::max(s.max_all_temp_c, t);
        }
    }

    vex::motor* cascade_motors[2] = { &lift_left, &lift_right };
    for (int i = 0; i < 2; ++i) {
        if (cascade_motors[i]->installed()) {
            ++s.cascade_motors_installed;
            s.max_all_temp_c = std::max(s.max_all_temp_c, ReadMotorTempC(*cascade_motors[i]));
        }
    }

    if (chainbar.installed()) {
        s.chainbar_motor_installed = true;
        s.max_all_temp_c = std::max(s.max_all_temp_c, ReadMotorTempC(chainbar));
    }

    s.imu_installed = imu.installed();
    s.cascade_rotation_installed = cascade_rotation.installed();
    s.chainbar_rotation_installed = chainbar_rotation.installed();
    s.drive_overheating = (s.max_drive_temp_c >= kDriveOverheatTempC);

    s.all_required_ok = (s.drive_motors_installed == 4) &&
                        (s.cascade_motors_installed == 2) &&
                        s.chainbar_motor_installed &&
                        s.imu_installed &&
                        s.cascade_rotation_installed &&
                        s.chainbar_rotation_installed;
    return s;
}

// Verifies all robot motors and sensors; optionally reports issues on Brain screen
bool Drivetrain::CheckAllHardware(bool print_to_brain)
{
    const HardwareHealthSummary summary = GetHardwareSummary();

    if (print_to_brain) {
        struct DeviceCheck {
            vex::device* dev;
            const char* name;
        };
        DeviceCheck checks[] = {
            { &left_front,        "Drive LF" },
            { &left_rear,         "Drive LR" },
            { &right_front,       "Drive RF" },
            { &right_rear,        "Drive RR" },
            { &lift_left,         "Cascade L" },
            { &lift_right,        "Cascade R" },
            { &chainbar,          "Chainbar" },
            { &imu,               "IMU" },
            { &cascade_rotation,  "Cascade Rot" },
            { &chainbar_rotation, "Chainbar Rot" }
        };

        int32_t row = 20;
        const int32_t max_row = 220;
        for (const DeviceCheck& c : checks) {
            if (!c.dev->installed() && row <= max_row) {
                Brain.Screen.setPenColor(vex::color(255, 100, 100));
                Brain.Screen.printAt(20, row, true, "MISSING: %s (port %d)",
                                     c.name, static_cast<int>(c.dev->index()) + 1);
                row += 20;
            }
        }

        if (summary.drive_overheating && row <= max_row) {
            Brain.Screen.setPenColor(vex::color(255, 160, 60));
            Brain.Screen.printAt(20, row, true, "DRIVE HOT: %.0f C", summary.max_drive_temp_c);
        }
    }

    if (!summary.all_required_ok) {
        Controller.rumble("---");
    }
    return summary.all_required_ok;
}

#endif // VexV5
