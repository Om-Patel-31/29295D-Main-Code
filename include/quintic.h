#ifndef QUINTIC_H
#define QUINTIC_H

#include <cmath> // Include math library for fabs and sqrt

// ============================================================================
// Motion Profiles (Quintic & Trapezoidal) & Driver Input Shaper
// ============================================================================
// Unifies smooth motion profiling and joystick shaping:
// 1. QuinticProfile: C² continuous minimum-jerk profile for autonomous motion.
// 2. TrapezoidalProfile (MotionProfile1D): Time-optimal accel/cruise/decel
//    profile supporting non-zero v_start and v_end for faster long moves and
//    motion chaining.
// 3. QuinticCurve: 5th-order polynomial joystick shaper (used by Drivetrain).
// ============================================================================

// State packet produced by sampling a 1D trajectory profile
struct QuinticState
{
    double position;     // Reference position r₁ (displacement in mm or angle in rad)
    double velocity;     // Reference velocity r₂ (speed in mm/s or turn rate in rad/s)
    double acceleration; // Reference acceleration feedforward r₃ (in mm/s² or rad/s²)
    bool done;           // Flag indicating whether trajectory duration has completed
};

// 5th-order (quintic) polynomial minimum-jerk trajectory profile generator
class QuinticProfile
{
public:
    QuinticProfile();

    // Configures trajectory duration and constraints from distance, max speed, and max acceleration
    bool Configure(double distance, double vmax, double amax);

    // Evaluates reference position, velocity, and acceleration at elapsed time t
    QuinticState Sample(double time) const;

    // Advances internal elapsed time by dt and returns the sampled state
    QuinticState Update(double dt);

    // Returns total planned duration in seconds
    double duration() const { return duration_; }

    // Returns target displacement distance
    double distance() const { return distance_; }

private:
    double distance_; // Total path displacement distance
    double duration_; // Total profile execution duration (seconds)
    double elapsed_;  // Accumulated execution time (seconds)
};

// 1D Trapezoidal / Triangular velocity profile with non-zero boundary velocity support
// for faster long-distance trajectories and continuous motion chaining.
class TrapezoidalProfile
{
public:
    TrapezoidalProfile();

    // Configures a signed 1D trajectory from 0 to `distance` with speed/accel limits
    // and optional non-negative boundary speeds along the direction of motion.
    bool Configure(double distance, double vmax, double amax,
                   double v_start = 0.0, double v_end = 0.0);

    // Evaluates reference position, velocity, and acceleration at elapsed time t
    QuinticState Sample(double time) const;

    // Advances internal elapsed time by dt and returns the sampled state
    QuinticState Update(double dt);

    // Resets internal elapsed time to zero
    void Reset() { elapsed_ = 0.0; }

    double duration() const { return duration_; }
    double distance() const { return distance_; }
    double start_velocity() const { return sign_ * v_start_; }
    double end_velocity() const { return sign_ * v_end_; }
    double peak_velocity() const { return sign_ * v_peak_; }

private:
    double distance_; // Signed total displacement
    double sign_;     // +1.0 for positive distance, -1.0 for negative
    double v_start_;  // Non-negative initial speed magnitude
    double v_end_;    // Non-negative final speed magnitude (clamped to reachable)
    double v_peak_;   // Non-negative peak speed magnitude
    double a_acc_;    // Positive acceleration magnitude in ramp-up phase
    double a_dec_;    // Positive deceleration magnitude in ramp-down phase
    double t_acc_;    // Duration of acceleration phase (seconds)
    double t_cruise_; // Duration of constant-velocity cruise phase (seconds)
    double t_dec_;    // Duration of deceleration phase (seconds)
    double d_acc_;    // Distance covered during acceleration phase
    double d_cruise_; // Distance covered during cruise phase
    double duration_; // Total profile duration (seconds)
    double elapsed_;  // Accumulated execution time (seconds)
};

// Alias for callers referencing 1D motion profile generically
typedef TrapezoidalProfile MotionProfile1D;

// Helper validating whether profile acceleration limits remain within motor voltage capabilities
bool ValidateQuinticLimits(double amax, double b0, double wc, double max_voltage);

// Single-axis quintic polynomial curve shaper for manual joystick control
class QuinticCurve
{
public:
    QuinticCurve(double deadband_pct = 5.0, double linear_weight = 0.25, double quintic_weight = 0.75);

    double Calculate(double input_pct) const;
    void SetDeadband(double deadband_pct) { deadband_ = deadband_pct; }
    double deadband() const { return deadband_; }

private:
    double deadband_;       // Deadband threshold percentage
    double linear_weight_;  // Linear component weighting coefficient
    double quintic_weight_; // Quintic (5th power) component weighting coefficient
};

#endif // QUINTIC_H
