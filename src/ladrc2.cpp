#include "ladrc2.h" // Include LADRC class declaration
#include "tuning.h" // Include global tuning configuration for voltage limits
#include <cmath>    // Include math functions for exp, isfinite, fabs

// ============================================================================
// Second-Order LADRC & Exact Discrete ZOH Current-Observer ESO Implementation
// ============================================================================

Ladrc2::Ladrc2(double wc, double b0, double wo, double max_disturb)
    : wc_(wc),
      wo_(wo > 0.0 ? wo : 4.0 * wc),
      b0_(b0),
      max_disturb_(max_disturb),
      z1_(0.0),
      z2_(0.0),
      z3_(0.0),
      applied_u_(0.0),
      applied_u_ff_(0.0),
      valid_(false)
{
}

void Ladrc2::Reset(double position, double velocity)
{
    z1_ = position;
    z2_ = velocity;
    z3_ = 0.0;
    applied_u_ = 0.0;
    applied_u_ff_ = 0.0;
    valid_ = std::isfinite(position) && std::isfinite(velocity);
}

void Ladrc2::SetAppliedInput(double applied_input)
{
    if (std::isfinite(applied_input)) {
        applied_u_ = applied_input;
    } else {
        applied_u_ = 0.0;
        valid_ = false;
    }
}

double Ladrc2::Update(double dt, double y, double r1, double r2, double r3)
{
    return UpdateWithFeedforward(dt, y, r1, r2, r3, 0.0);
}

double Ladrc2::UpdateWithFeedforward(double dt, double y, double r1,
                                     double r2, double r3, double u_ff)
{
    // Validate timestep, sensor measurement, references, feedforward, and gains
    if (!(dt > 0.0 && dt <= 1.0 && std::isfinite(dt) &&
          std::isfinite(y) &&
          std::isfinite(r1) &&
          std::isfinite(r2) &&
          std::isfinite(r3) &&
          std::isfinite(u_ff) &&
          std::isfinite(b0_) && std::fabs(b0_) > 1e-9 &&
          std::isfinite(wc_) && wc_ >= 0.0 &&
          std::isfinite(wo_) && wo_ > 0.0)) {
        valid_ = false;
        applied_u_ = 0.0;
        applied_u_ff_ = 0.0;
        return 0.0;
    }

    // 1. Exact ZOH prediction step from k−1 to k using residual net input (u − u_ff)
    //    Φ = [1, dt, ½·dt²; 0, 1, dt; 0, 0, 1], Γ = [½·b₀·dt²; b₀·dt; 0]
    const double u_net = applied_u_ - applied_u_ff_;
    const double a_pred = z3_ + b0_ * u_net;
    const double z1_pred = z1_ + dt * z2_ + 0.5 * dt * dt * a_pred;
    const double z2_pred = z2_ + dt * a_pred;
    const double z3_pred = z3_;

    // 2. Exact discrete current-observer gains placing all 3 poles at β = exp(−ω₀·dt)
    //    Characteristic polynomial det(λI − (I − L_c·C)Φ) = (λ − β)³:
    //      l₁ = 1 − β³
    //      l₂ = (3 / (2·dt)) · (1 − β)² · (1 + β)
    //      l₃ = (1 − β)³ / dt²
    const double beta = std::exp(-wo_ * dt);
    const double omb = 1.0 - beta; // 1 − β ∈ (0, 1)
    const double omb2 = omb * omb;
    const double omb3 = omb2 * omb;
    const double l1 = 1.0 - beta * beta * beta;
    const double l2 = (1.5 / dt) * omb2 * (1.0 + beta);
    const double l3 = omb3 / (dt * dt);

    // 3. Measurement correction (current-observer innovation e = y[k] − z₁_pred)
    const double innovation = y - z1_pred;
    z1_ = z1_pred + l1 * innovation;
    z2_ = z2_pred + l2 * innovation;
    z3_ = z3_pred + l3 * innovation;

    // 4. Anti-windup residual disturbance clamp
    if (max_disturb_ > 0.0) {
        if (z3_ > max_disturb_) {
            z3_ = max_disturb_;
        } else if (z3_ < -max_disturb_) {
            z3_ = -max_disturb_;
        }
    }

    // 5. Critically damped state-feedback + feedforward + residual disturbance cancellation
    const double kp = wc_ * wc_;
    const double kd = 2.0 * wc_;
    const double u0 = kp * (r1 - z1_) + kd * (r2 - z2_) + r3 - z3_;
    const double raw = u_ff + u0 / b0_;

    if (!std::isfinite(raw) || !std::isfinite(z1_) ||
        !std::isfinite(z2_) || !std::isfinite(z3_)) {
        valid_ = false;
        applied_u_ = 0.0;
        applied_u_ff_ = 0.0;
        return 0.0;
    }

    // 6. Saturate to system voltage limits and remember paired (applied_u_, applied_u_ff_)
    const double v_max = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                             ? tuning.max_voltage
                             : 12.0;
    if (raw > v_max) {
        applied_u_ = v_max;
    } else if (raw < -v_max) {
        applied_u_ = -v_max;
    } else {
        applied_u_ = raw;
    }
    applied_u_ff_ = u_ff;

    valid_ = true;
    return applied_u_;
}
