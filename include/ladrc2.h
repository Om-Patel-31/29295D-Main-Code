#ifndef LADRC2_H
#define LADRC2_H

#include <cmath> // Include math library for fabs and isfinite checks

// ============================================================================
// Second-Order Linear Active Disturbance Rejection Control (LADRC)
// ============================================================================
// Models the plant as ÿ = f + b₀(u − u_ff) + f_known, where:
//   - u_ff is an optional physics-modeled feedforward voltage (gravity, static
//     friction, viscous damping) that cancels known plant dynamics
//   - f (z₃) is the residual lumped disturbance acceleration (units/s²)
//   - b₀ is the control authority gain ((units/s²)/Volt)
//
// Uses an exact discrete-time Zero-Order Hold (ZOH) current Extended State
// Observer (Miklosovic-Radke-Gao formulation) with triple pole at
//   β = exp(−ω₀·dt) ∈ (0, 1)
// making the observer unconditionally stable for all dt > 0 and ω₀ > 0.
//
// State estimates:
//   z₁: output position (same units as measured y)
//   z₂: output velocity (units/s)
//   z₃: residual lumped disturbance acceleration f (units/s²)
//
// Disturbance handling features:
//   - max_disturb_: Clamps z₃ to prevent observer windup / peaking during saturation.
//   - applied_u_ / applied_u_ff_: Tracks actual physical voltage and paired
//     feedforward delivered to actuators for exact anti-windup.
// ============================================================================
class Ladrc2
{
public:
    // Constructor initializes bandwidths, input gain, disturbance limit, and resets state
    Ladrc2(double wc, double b0, double wo = 0.0, double max_disturb = 0.0);

    // Resets observer state variables to specified position and velocity
    void Reset(double position, double velocity = 0.0);

    // Runs one discrete ZOH current-observer ESO step and computes PD + disturbance feedback
    double Update(double dt, double measured_position, double reference_position,
                  double reference_velocity, double reference_acceleration);

    // Physics-modeled ADRC update: ESO observes residual disturbance relative to
    // (u_applied − u_ff) and outputs u = u_ff + (k_p(r₁ − z₁) + k_d(r₂ − z₂) + r₃ − z₃) / b₀
    double UpdateWithFeedforward(double dt, double measured_position, double reference_position,
                                 double reference_velocity, double reference_acceleration,
                                 double feedforward_voltage);

    // Feeds back the actual actuator voltage applied after mixer / battery clamping
    void SetAppliedInput(double applied_input);

    // Sets or updates the maximum disturbance acceleration limit clamp
    void SetMaxDisturbance(double max_disturb) { max_disturb_ = max_disturb; }

    // Read current position estimate z₁ (units)
    double position_estimate() const { return z1_; }

    // Read current velocity estimate z₂ (units/s)
    double velocity_estimate() const { return z2_; }

    // Read current residual disturbance estimate z₃ (units/s²)
    double disturbance() const { return z3_; }

    // Read current commanded/applied control effort (Volts)
    double output() const { return applied_u_; }

    // Read last applied physics feedforward voltage (Volts)
    double feedforward() const { return applied_u_ff_; }

    // Check if the observer state and calculations are numerically valid (no NaN/Inf)
    bool valid() const { return valid_; }

    // Read the control authority gain b₀
    double input_gain() const { return b0_; }

    // Read the controller bandwidth ω_c (rad/s)
    double bandwidth() const { return wc_; }

    // Read the observer bandwidth ω₀ (rad/s)
    double observer_bandwidth() const { return wo_; }

    // Read the maximum disturbance clamp
    double max_disturbance() const { return max_disturb_; }

private:
    double wc_;           // Controller closed-loop bandwidth ω_c (rad/s)
    double wo_;           // Observer closed-loop bandwidth ω₀ (rad/s)
    double b0_;           // Plant input authority gain b₀ ((units/s²)/Volt)
    double max_disturb_;  // Maximum disturbance limit clamp to prevent observer windup
    double z1_;           // Observer state 1: estimated position
    double z2_;           // Observer state 2: estimated velocity
    double z3_;           // Observer state 3: estimated residual disturbance f
    double applied_u_;    // Actual voltage delivered to actuator in previous step
    double applied_u_ff_; // Modeled physics feedforward paired with applied_u_
    bool valid_;          // Flag indicating whether all internal states are finite and valid
};

#endif // LADRC2_H
