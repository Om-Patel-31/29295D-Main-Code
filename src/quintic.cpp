#include "quintic.h" // Include quintic/trapezoidal profile, curve, and PID declarations
#include <algorithm> // Include std::max, std::min
#include <cmath>     // Include math library for fabs, sqrt, isfinite

// ============================================================================
// 1. Quintic Polynomial Minimum-Jerk Trajectory Profile Implementation
// ============================================================================

QuinticProfile::QuinticProfile()
    : distance_(0.0),
      duration_(0.0),
      elapsed_(0.0)
{
}

bool QuinticProfile::Configure(double distance, double vmax, double amax)
{
    if (!std::isfinite(distance) || !std::isfinite(vmax) || !std::isfinite(amax) ||
        vmax <= 0.0 || amax <= 0.0) {
        distance_ = 0.0;
        duration_ = 0.0;
        elapsed_ = 0.0;
        return false;
    }

    distance_ = distance;
    const double abs_dist = std::fabs(distance);

    if (abs_dist < 1e-6) {
        duration_ = 0.05;
        elapsed_ = 0.0;
        return true;
    }

    // Minimum duration for velocity bound: v_peak = 1.875 · L / T ≤ v_max
    const double t_vel = 1.875 * abs_dist / vmax;

    // Minimum duration for acceleration bound: a_peak = (10√3 / 3) · L / T² ≤ a_max
    const double t_acc = std::sqrt(5.77350269 * abs_dist / amax);

    duration_ = std::max(t_vel, std::max(t_acc, 0.05));
    elapsed_ = 0.0;
    return true;
}

QuinticState QuinticProfile::Sample(double time) const
{
    if (duration_ <= 0.0 || time >= duration_) {
        return {distance_, 0.0, 0.0, true};
    }
    if (time <= 0.0) {
        return {0.0, 0.0, 0.0, false};
    }

    const double tau = time / duration_;
    const double tau2 = tau * tau;
    const double tau3 = tau2 * tau;
    const double tau4 = tau3 * tau;
    const double tau5 = tau4 * tau;

    const double s = distance_ * (10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5);
    const double v = (distance_ / duration_) * (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4);
    const double a = (distance_ / (duration_ * duration_)) * (60.0 * tau - 180.0 * tau2 + 120.0 * tau3);

    return {s, v, a, false};
}

QuinticState QuinticProfile::Update(double dt)
{
    elapsed_ += dt;
    return Sample(elapsed_);
}

// ============================================================================
// 2. Trapezoidal / Triangular 1D Motion Profile (Non-Zero v_start / v_end)
// ============================================================================

TrapezoidalProfile::TrapezoidalProfile()
    : distance_(0.0),
      sign_(1.0),
      v_start_(0.0),
      v_end_(0.0),
      v_peak_(0.0),
      a_acc_(0.0),
      a_dec_(0.0),
      t_acc_(0.0),
      t_cruise_(0.0),
      t_dec_(0.0),
      d_acc_(0.0),
      d_cruise_(0.0),
      duration_(0.0),
      elapsed_(0.0)
{
}

bool TrapezoidalProfile::Configure(double distance, double vmax, double amax,
                                   double v_start, double v_end)
{
    if (!std::isfinite(distance) || !std::isfinite(vmax) || !std::isfinite(amax) ||
        !std::isfinite(v_start) || !std::isfinite(v_end) ||
        vmax <= 0.0 || amax <= 0.0 || v_start < 0.0 || v_end < 0.0) {
        distance_ = 0.0;
        duration_ = 0.0;
        elapsed_ = 0.0;
        return false;
    }

    distance_ = distance;
    sign_ = (distance >= 0.0) ? 1.0 : -1.0;
    const double L = std::fabs(distance);
    elapsed_ = 0.0;

    if (L < 1e-6) {
        v_start_ = 0.0;
        v_end_ = 0.0;
        v_peak_ = 0.0;
        a_acc_ = amax;
        a_dec_ = amax;
        t_acc_ = 0.0;
        t_cruise_ = 0.0;
        t_dec_ = 0.0;
        d_acc_ = 0.0;
        d_cruise_ = 0.0;
        duration_ = 0.0;
        return true;
    }

    const double v0 = std::min(vmax, v_start);
    double vf = std::min(vmax, v_end);
    a_acc_ = amax;
    a_dec_ = amax;

    // Check single-phase reachability between v₀ and vf over distance L
    if (vf > v0 && (vf * vf - v0 * v0) / (2.0 * amax) >= L) {
        // Pure acceleration ramp; cap vf to what is physically reachable within amax
        vf = std::sqrt(v0 * v0 + 2.0 * amax * L);
        v_start_ = v0;
        v_end_ = vf;
        v_peak_ = vf;
        t_acc_ = (vf - v0) / amax;
        t_cruise_ = 0.0;
        t_dec_ = 0.0;
        d_acc_ = L;
        d_cruise_ = 0.0;
        duration_ = t_acc_;
        return true;
    }

    if (v0 > vf && (v0 * v0 - vf * vf) / (2.0 * amax) >= L) {
        // Pure deceleration ramp; elevate a_dec_ so profile lands cleanly at (L, vf)
        a_dec_ = (v0 * v0 - vf * vf) / (2.0 * L);
        v_start_ = v0;
        v_end_ = vf;
        v_peak_ = v0;
        t_acc_ = 0.0;
        t_cruise_ = 0.0;
        t_dec_ = (v0 + vf > 1e-9) ? (2.0 * L / (v0 + vf)) : 0.0;
        d_acc_ = 0.0;
        d_cruise_ = 0.0;
        duration_ = t_dec_;
        return true;
    }

    const double d_acc_full = (vmax * vmax - v0 * v0) / (2.0 * amax);
    const double d_dec_full = (vmax * vmax - vf * vf) / (2.0 * amax);

    v_start_ = v0;
    v_end_ = vf;

    if (d_acc_full + d_dec_full <= L) {
        // Full trapezoid with cruise plateau at vmax
        v_peak_ = vmax;
        d_acc_ = d_acc_full;
        d_cruise_ = L - d_acc_full - d_dec_full;
        t_acc_ = (vmax - v0) / amax;
        t_cruise_ = d_cruise_ / vmax;
        t_dec_ = (vmax - vf) / amax;
    } else {
        // Triangular profile: peak velocity strictly below vmax
        v_peak_ = std::sqrt(std::max(0.0, amax * L + 0.5 * (v0 * v0 + vf * vf)));
        t_acc_ = std::max(0.0, (v_peak_ - v0) / amax);
        t_cruise_ = 0.0;
        t_dec_ = std::max(0.0, (v_peak_ - vf) / amax);
        d_acc_ = v0 * t_acc_ + 0.5 * amax * t_acc_ * t_acc_;
        d_cruise_ = 0.0;
    }

    duration_ = t_acc_ + t_cruise_ + t_dec_;
    return true;
}

QuinticState TrapezoidalProfile::Sample(double time) const
{
    if (duration_ <= 0.0 || time >= duration_) {
        return {distance_, sign_ * v_end_, 0.0, true};
    }
    if (time <= 0.0) {
        double a0 = 0.0;
        if (t_acc_ > 0.0) {
            a0 = a_acc_;
        } else if (t_cruise_ <= 0.0 && t_dec_ > 0.0) {
            a0 = -a_dec_;
        }
        return {0.0, sign_ * v_start_, sign_ * a0, false};
    }

    double s = 0.0;
    double v = 0.0;
    double a = 0.0;

    if (time < t_acc_) {
        s = v_start_ * time + 0.5 * a_acc_ * time * time;
        v = v_start_ + a_acc_ * time;
        a = a_acc_;
    } else if (time < t_acc_ + t_cruise_) {
        const double dt_c = time - t_acc_;
        s = d_acc_ + v_peak_ * dt_c;
        v = v_peak_;
        a = 0.0;
    } else {
        const double dt_d = time - (t_acc_ + t_cruise_);
        s = d_acc_ + d_cruise_ + v_peak_ * dt_d - 0.5 * a_dec_ * dt_d * dt_d;
        v = std::max(v_end_, v_peak_ - a_dec_ * dt_d);
        a = -a_dec_;
    }

    return {sign_ * s, sign_ * v, sign_ * a, false};
}

QuinticState TrapezoidalProfile::Update(double dt)
{
    elapsed_ += dt;
    return Sample(elapsed_);
}

bool ValidateQuinticLimits(double amax, double b0, double wc, double max_voltage)
{
    if (!std::isfinite(amax) || amax <= 0.0 ||
        !std::isfinite(b0) || b0 <= 0.0 ||
        !std::isfinite(wc) || wc <= 0.0 ||
        !std::isfinite(max_voltage) || max_voltage <= 0.0) {
        return false;
    }
    const double u_ff = amax / b0;
    return (u_ff <= 0.85 * max_voltage);
}

// ============================================================================
// 3. Quintic Polynomial Joystick Curve Shaper Implementation
// ============================================================================

QuinticCurve::QuinticCurve(double deadband_pct, double linear_weight, double quintic_weight)
    : deadband_(deadband_pct),
      linear_weight_(linear_weight),
      quintic_weight_(quintic_weight)
{
}

double QuinticCurve::Calculate(double input_pct) const
{
    if (std::fabs(input_pct) < deadband_) {
        return 0.0;
    }
    const double sign = (input_pct > 0.0) ? 1.0 : -1.0;
    const double max_range = 100.0 - deadband_;
    const double norm = (std::fabs(input_pct) - deadband_) / max_range;
    const double norm5 = norm * norm * norm * norm * norm;
    const double shaped = (linear_weight_ * norm) + (quintic_weight_ * norm5);
    return sign * shaped * 100.0;
}

// ============================================================================
// 4. Discrete PID Controller Implementation
// ============================================================================

PID::PID(double kp, double ki, double kd, double integral_max)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      integral_max_(integral_max),
      integral_(0.0),
      prev_error_(0.0),
      hold_timer_(0.0),
      first_run_(true)
{
}

void PID::SetGains(double kp, double ki, double kd, double integral_max)
{
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
    integral_max_ = integral_max;
}

void PID::Reset()
{
    integral_ = 0.0;
    prev_error_ = 0.0;
    hold_timer_ = 0.0;
    first_run_ = true;
}

double PID::Calculate(double error, double dt)
{
    if (!std::isfinite(error) || !std::isfinite(dt) || dt <= 0.0) {
        return 0.0;
    }

    const double p_term = kp_ * error;

    integral_ += error * dt;
    if (integral_max_ > 0.0) {
        if (integral_ > integral_max_) {
            integral_ = integral_max_;
        } else if (integral_ < -integral_max_) {
            integral_ = -integral_max_;
        }
    }
    const double i_term = ki_ * integral_;

    double derivative = 0.0;
    if (!first_run_) {
        derivative = (error - prev_error_) / dt;
    } else {
        first_run_ = false;
    }
    const double d_term = kd_ * derivative;

    prev_error_ = error;

    return p_term + i_term + d_term;
}

double PID::Calculate(double target, double measured, double dt)
{
    return Calculate(target - measured, dt);
}

bool PID::IsSettled(double tolerance, double dt, double hold_time_s)
{
    if (std::fabs(prev_error_) <= tolerance) {
        hold_timer_ += dt;
    } else {
        hold_timer_ = 0.0;
    }
    return hold_timer_ >= hold_time_s;
}
