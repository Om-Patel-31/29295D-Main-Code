#include "odometry.h"
#include "tuning.h"
#include <cmath>

// ============================================================================
// Midpoint Arc-Chord Odometry with 5225A Offset Compensation
// ============================================================================
// Tracks the robot's (x, y, heading) pose in global coordinates (mm, rad)
// using parallel tracking wheel (or drive encoder fallback) + V5 Inertial Sensor.
//
// Features:
// 1. Unconditional tracking-wheel priority when enabled and vertical_valid == true
//    (no noisy threshold fallback or sign-flip heuristics).
// 2. 5225A arc chord offset compensation:
//      |Δθ| ≥ 10⁻⁶: forward_mm = 2·sin(Δθ/2)·(dv/Δθ + s_V_mm)
//      else:        forward_mm = dv
// 3. Midpoint heading integration (θ + ½·Δθ) and finite sanitization.
// ============================================================================

Odometry::Odometry()
    : pose_{0.0, 0.0, 0.0},
      previous_(),
      heading_bias_(0.0),
      velocity_(0.0),
      turn_rate_(0.0),
      initialized_(false)
{
}

void Odometry::Reset(const OdometryMeasurement& m, double bias)
{
    if (!std::isfinite(m.left_mm) || !std::isfinite(m.right_mm) ||
        (m.vertical_valid && !std::isfinite(m.vertical_mm)) ||
        !std::isfinite(m.inertial_heading) || !std::isfinite(m.inertial_rate) ||
        !std::isfinite(bias)) {
        return;
    }

    previous_ = m;
    heading_bias_ = bias;
    pose_ = {0.0, 0.0, m.inertial_heading - bias};
    velocity_ = 0.0;
    turn_rate_ = 0.0;
    initialized_ = true;
}

void Odometry::SetPose(const Pose2& pose)
{
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.heading)) {
        return;
    }
    pose_ = pose;
    if (initialized_) {
        heading_bias_ = previous_.inertial_heading - pose.heading;
    }
}

Pose2 Odometry::Update(double dt, const OdometryMeasurement& m)
{
    // Sanity-check inputs: abort update if any active reading contains NaN/Inf
    if (!std::isfinite(m.left_mm) || !std::isfinite(m.right_mm) ||
        (m.vertical_valid && !std::isfinite(m.vertical_mm)) ||
        !std::isfinite(m.inertial_heading) || !std::isfinite(m.inertial_rate)) {
        return pose_;
    }

    if (!initialized_) {
        Reset(m, 0.0);
        return pose_;
    }

    if (!(dt > 0.0 && std::isfinite(dt))) {
        return pose_;
    }

    // Heading delta in radians from inertial gyro rotation
    const double dtheta = m.inertial_heading - previous_.inertial_heading;

    // Linear displacement: unconditionally use parallel tracking wheel when
    // enabled and valid (falling back to drive encoders only if disabled or invalid).
    const bool use_vertical = tuning.use_parallel_tracking_wheel &&
                              m.vertical_valid && previous_.vertical_valid;

    double forward_mm = 0.0;
    if (use_vertical) {
        const double dv = m.vertical_mm - previous_.vertical_mm;
        const double s_v_mm = tuning.parallel_tracking_offset_mm();
        if (std::fabs(dtheta) >= 1e-6) {
            forward_mm = 2.0 * std::sin(0.5 * dtheta) * (dv / dtheta + s_v_mm);
        } else {
            forward_mm = dv;
        }
    } else {
        const double dl = m.left_mm - previous_.left_mm;
        const double dr = m.right_mm - previous_.right_mm;
        const double d_drive = 0.5 * (dl + dr);
        if (std::fabs(dtheta) >= 1e-6) {
            forward_mm = 2.0 * std::sin(0.5 * dtheta) * (d_drive / dtheta);
        } else {
            forward_mm = d_drive;
        }
    }

    // Midpoint heading integration
    const double mid_heading = pose_.heading + (0.5 * dtheta);

    // Transform local robot forward chord into field-centric (x, y)
    pose_.x += forward_mm * std::cos(mid_heading);
    pose_.y += forward_mm * std::sin(mid_heading);
    pose_.heading = m.inertial_heading - heading_bias_;

    // Instantaneous rate estimates
    velocity_ = forward_mm / dt;
    turn_rate_ = m.inertial_rate;

    previous_ = m;
    return pose_;
}
