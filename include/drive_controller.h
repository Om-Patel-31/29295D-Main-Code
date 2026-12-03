#ifndef DRIVE_CONTROLLER_H
#define DRIVE_CONTROLLER_H

// ============================================================================
// Pure C++11 Drivetrain Trajectory & Path Tracking Controllers
// ============================================================================
// Strictly hardware-independent (ZERO vex.h / robot.h includes) so both V5
// firmware and desktop host unit tests link against the exact same code.
//
// Provides:
//   - DriveVoltages / DriveControlOutput, DriveMode, MotionExitReason
//   - WrapToNear, MeasurePathDistance, MixAngularPriority
//   - MotionExitParams & MotionExitMonitor (dual-tier settle, early exit, stall)
//   - DriveController (dual-LADRC with angular-priority desaturation,
//     curvature velocity profiling, chaining v_start/v_end, and angular
//     acceleration feedforward r₃ = a·κ + v²·dκ/ds)
//   - RamseteController (nonlinear time-varying trajectory tracker in SI meters)
// ============================================================================

#include "bezier.h"
#include "ladrc2.h"
#include "odometry.h"
#include "quintic.h"

// Structure holding left and right drivetrain motor voltages in Volts
struct DriveVoltages
{
    double left;  // Motor voltage delivered to left drive train (Volts)
    double right; // Motor voltage delivered to right drive train (Volts)
};

// Alias for callers referencing DriveControlOutput
typedef DriveVoltages DriveControlOutput;

// Active autonomous motion mode
enum class DriveMode
{
    Idle,
    Straight,
    BezierPath,
    TurnInPlace,
    Ramsete
};

// Reason a motion terminated
enum class MotionExitReason
{
    None,
    SettledSmall,
    SettledLarge,
    EarlyExit,
    Stalled,
    Faulted
};

// Wraps an angle (rad) to the nearest equivalent representation around reference (rad)
double WrapToNear(double angle, double reference);

// Measures continuous arc distance along a BezierPath with tangential extrapolation
double MeasurePathDistance(const BezierPath& path, const Point2& point);

// Angular-priority voltage desaturation mixer:
// Clamps u_turn to [−voltage_limit, +voltage_limit], then clamps u_long to
// [−(voltage_limit − |u_turn|), +(voltage_limit − |u_turn|)] so heading authority
// is preserved during saturation.
DriveVoltages MixAngularPriority(double u_long, double u_turn, double voltage_limit);

// Battery-aware trajectory headroom scale in [min_scale, 1.0]:
// scales velocity/acceleration ceilings proportionally to available supply voltage
// so LADRC & RAMSETE profiles remain unsaturated and accurate on low battery.
double BatteryHeadroomScale(double supply_voltage, double nominal_voltage,
                            double min_scale = 0.45);

// Configurable exit criteria: dual-tier settle, early exit chaining, and velocity-stall exit
struct MotionExitParams
{
    // Tier 1: tight accuracy settle
    double small_pos_tol_mm;
    double small_heading_tol_rad;
    double small_hold_time_s;

    // Tier 2: fallback wider settle (prevents waiting until timeout on sticky carpet)
    double large_pos_tol_mm;
    double large_heading_tol_rad;
    double large_hold_time_s;

    // Motion chaining early exit thresholds (≤ 0 disables)
    double early_exit_mm;
    double early_exit_rad;

    // Velocity-stall early exit (unsticks robot pressed against wall/goal)
    bool enable_stall_exit;
    double stall_vel_mm_s;
    double stall_min_voltage;
    double stall_time_s;

    // Optional settle speed ceilings (negative = disabled)
    double settle_speed_mm_s;
    double settle_turn_rate_rad_s;

    MotionExitParams();

    // Populates all thresholds from global `tuning` (including stall exit enabled)
    static MotionExitParams FromTuning();
};

// Stateful exit evaluator usable by DriveController, turns, and boomerang loops
class MotionExitMonitor
{
public:
    MotionExitMonitor();

    void Reset(const MotionExitParams& params);

    // Evaluates one control tick. Returns MotionExitReason::None while motion should continue.
    // `measured_speed_mm_s` is the unbiased physical velocity used for stall detection
    // (defaults to `speed_mm_s` when omitted).
    MotionExitReason Update(double dt,
                            bool profile_done,
                            double remaining_pos_mm,
                            double pos_error_mm,
                            double heading_error_rad,
                            double speed_mm_s,
                            double turn_rate_rad_s,
                            double applied_effort_v,
                            double measured_speed_mm_s = -1.0);

    MotionExitReason reason() const { return reason_; }
    double small_hold_time() const { return small_hold_time_; }
    double large_hold_time() const { return large_hold_time_; }
    double stall_time() const { return stall_time_; }

private:
    MotionExitParams params_;
    double small_hold_time_;
    double large_hold_time_;
    double stall_time_;
    MotionExitReason reason_;
};

// Main drivetrain path-following controller class (dual ZOH LADRC)
class DriveController
{
public:
    // Default constructor: initializes longitudinal and heading controllers using global tuning
    DriveController();

    // Custom constructor: initializes longitudinal and heading controllers with explicit gains
    DriveController(double longitudinal_wc, double longitudinal_b0,
                    double heading_wc, double heading_b0);

    // Configures trajectory along a Bezier path (curvature-limited velocity profile
    // by default, supporting non-zero v_start/v_end motion chaining) and resets observers.
    bool StartPath(const BezierPath& path, const Pose2& measured,
                   double vmax, double amax,
                   double v_start = 0.0, double v_end = 0.0,
                   bool use_curvature_profile = true,
                   double a_dec = -1.0,
                   double supply_voltage = 0.0);

    // Executes one discrete control cycle, computing angular-priority left/right voltages
    DriveVoltages Update(double dt, const Pose2& measured, double supply_voltage);

    // Resets controller and observer states to idle
    void Reset(const Pose2& measured);

    // Reloads LADRC gains and resets exit/state members in-place from global `tuning`
    void SyncFromTuning();

    // Overrides longitudinal LADRC gains in-place (call after SyncFromTuning(), before StartPath())
    void SetLongitudinalGains(double wc, double b0, double wo, double max_disturb);

    // Configures optional linear and rotational velocity settling thresholds
    void SetSettleSpeeds(double speed, double turn_rate);

    // Configures full dual-tier settle, early-exit, and velocity-stall exit criteria
    void SetExitParams(const MotionExitParams& params);

    // Convenience setters for chaining early exit and stall detection
    void SetEarlyExit(double early_exit_mm, double early_exit_rad = 0.0);
    void SetStallExit(bool enable);

    // Samples the active trajectory reference state (curvature profile or quintic) at time t
    QuinticState SampleReference(double time) const;

    // Total planned trajectory duration of the active profile in seconds
    double planned_duration() const;

    bool active() const { return active_; }
    bool faulted() const { return faulted_; }
    double elapsed() const { return elapsed_; }
    DriveMode mode() const { return mode_; }
    MotionExitReason exit_reason() const { return exit_reason_; }

    double longitudinal_velocity_estimate() const { return longitudinal_.velocity_estimate(); }
    double longitudinal_disturbance_estimate() const { return longitudinal_.disturbance(); }
    double longitudinal_output() const { return longitudinal_.output(); }

    double heading_velocity_estimate() const { return heading_.velocity_estimate(); }
    double heading_disturbance_estimate() const { return heading_.disturbance(); }
    double heading_output() const { return heading_.output(); }

    // Provides read access to the underlying quintic motion profile
    const QuinticProfile& profile() const { return profile_; }
    const BezierPath& path() const { return path_; }

private:
    BezierPath path_;
    QuinticProfile profile_;
    Ladrc2 longitudinal_;
    Ladrc2 heading_;
    MotionExitParams exit_params_;
    MotionExitMonitor exit_monitor_;
    DriveMode mode_;
    MotionExitReason exit_reason_;
    double elapsed_;
    double prev_measured_s_;
    double measured_vel_filtered_;
    bool has_prev_measured_s_;
    bool use_curvature_profile_;
    bool active_;
    bool faulted_;
};

// Output packet from RAMSETE nonlinear trajectory controller
struct RamseteOutput
{
    double v_mm_s;       // Commanded chassis linear velocity (mm/s)
    double omega_rad_s;  // Commanded chassis angular velocity (rad/s, CW positive)
    double left_mm_s;    // Left wheel target velocity (mm/s)
    double right_mm_s;   // Right wheel target velocity (mm/s)
    DriveVoltages volts; // Angular-priority desaturated voltage command (Volts)
};

// Pure-C++ RAMSETE nonlinear time-varying feedback controller for unicycle/differential drive.
// Gains b (rad²/m², default 2.0) and ζ (dimensionless, default 0.7) operate in SI meters;
// mm/inches conversions are handled automatically.
class RamseteController
{
public:
    RamseteController(double b = 2.0, double zeta = 0.7);

    // Constructs a RamseteController from global `tuning.ramsete_b` / `tuning.ramsete_zeta`
    static RamseteController FromTuning();

    void SetGains(double b, double zeta);
    double b() const { return b_; }
    double zeta() const { return zeta_; }

    // Calculates RAMSETE velocities and voltages from mm / rad inputs
    RamseteOutput Calculate(const Pose2& current_mm,
                            const Pose2& desired_mm,
                            double desired_v_mm_s,
                            double desired_omega_rad_s,
                            double track_width_mm,
                            double max_speed_mm_s,
                            double voltage_limit) const;

    // Convenience overload accepting inches and in/s (converted via 0.0254 m/in)
    RamseteOutput CalculateInches(double cur_x_in, double cur_y_in, double cur_heading_rad,
                                  double ref_x_in, double ref_y_in, double ref_heading_rad,
                                  double ref_v_in_s, double ref_omega_rad_s,
                                  double track_width_in,
                                  double max_speed_in_s,
                                  double voltage_limit) const;

private:
    double b_;    // Convergence gain in rad²/m² (must be > 0)
    double zeta_; // Damping ratio ζ ∈ (0, 1)
};

#endif // DRIVE_CONTROLLER_H
