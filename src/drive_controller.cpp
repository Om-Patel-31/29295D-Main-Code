#include "drive_controller.h"
#include "tuning.h"
#include <algorithm>
#include <cmath>

// ============================================================================
// Pure C++11 DriveController, MotionExitMonitor & RamseteController
// ============================================================================

namespace {
const double kPi = 3.14159265358979323846;
const double kMmPerIn = 25.4;
const double kMmToMeters = 0.001;
const double kMetersToMm = 1000.0;

double AvailableDriveVoltage(double supply_voltage)
{
    const double max_v = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                             ? tuning.max_voltage
                             : 12.0;
    if (!std::isfinite(supply_voltage) || supply_voltage <= 0.0) {
        return max_v;
    }
    return std::min(max_v, supply_voltage);
}

// Numerically stable sinc(x) = sin(x) / x with Taylor expansion near 0
double SafeSinc(double x)
{
    if (std::fabs(x) < 1e-5) {
        return 1.0 - (x * x) / 6.0;
    }
    return std::sin(x) / x;
}
} // namespace

double WrapToNear(double angle, double reference)
{
    return reference + std::remainder(angle - reference, 2.0 * kPi);
}

double MeasurePathDistance(const BezierPath& path, const Point2& point)
{
    const double s = path.ProjectDistance(point);
    const Point2 nearest = path.PointAt(s);
    const double heading = path.HeadingAt(s);
    const double along = (point.x - nearest.x) * std::cos(heading) +
                         (point.y - nearest.y) * std::sin(heading);
    const double spacing = path.length() / static_cast<double>(BezierPath::samples);
    const double lo = s <= 0.0 ? -1e9 : -spacing;
    const double hi = s >= path.length() ? 1e9 : spacing;
    return s + std::max(lo, std::min(hi, along));
}

DriveVoltages MixAngularPriority(double u_long, double u_turn, double voltage_limit)
{
    if (!std::isfinite(u_long) || !std::isfinite(u_turn) ||
        !std::isfinite(voltage_limit) || voltage_limit <= 0.0) {
        return {0.0, 0.0};
    }
    // Preserve angular (heading) authority first, then allocate remaining voltage to drive
    const double turn_applied = std::max(-voltage_limit, std::min(voltage_limit, u_turn));
    const double long_budget = std::max(0.0, voltage_limit - std::fabs(turn_applied));
    const double long_applied = std::max(-long_budget, std::min(long_budget, u_long));
    return {long_applied + turn_applied, long_applied - turn_applied};
}

double BatteryHeadroomScale(double supply_voltage, double nominal_voltage, double min_scale)
{
    if (!std::isfinite(supply_voltage) || supply_voltage <= 0.0 ||
        !std::isfinite(nominal_voltage) || nominal_voltage <= 0.0) {
        return 1.0;
    }
    const double lo = (std::isfinite(min_scale) && min_scale > 0.0 && min_scale <= 1.0)
                          ? min_scale
                          : 0.45;
    const double ratio = supply_voltage / nominal_voltage;
    if (ratio < lo) return lo;
    if (ratio > 1.0) return 1.0;
    return ratio;
}

// ============================================================================
// MotionExitParams & MotionExitMonitor
// ============================================================================

MotionExitParams::MotionExitParams()
    : small_pos_tol_mm(tuning.drive_tolerance_mm()),
      small_heading_tol_rad(tuning.turn_tolerance_rad()),
      small_hold_time_s(tuning.settle_hold_time_s),
      large_pos_tol_mm(tuning.large_pos_tol_mm()),
      large_heading_tol_rad(tuning.large_heading_tol_rad()),
      large_hold_time_s(tuning.large_settle_hold_s),
      early_exit_mm(0.0),
      early_exit_rad(0.0),
      enable_stall_exit(false),
      stall_vel_mm_s(tuning.stall_vel_mm_s()),
      stall_min_voltage(tuning.stall_min_voltage),
      stall_time_s(tuning.stall_time_s),
      settle_speed_mm_s(-1.0),
      settle_turn_rate_rad_s(-1.0)
{
}

MotionExitParams MotionExitParams::FromTuning()
{
    MotionExitParams p;
    p.small_pos_tol_mm = tuning.drive_tolerance_mm();
    p.small_heading_tol_rad = tuning.turn_tolerance_rad();
    p.small_hold_time_s = tuning.settle_hold_time_s;
    p.large_pos_tol_mm = tuning.large_pos_tol_mm();
    p.large_heading_tol_rad = tuning.large_heading_tol_rad();
    p.large_hold_time_s = tuning.large_settle_hold_s;
    p.early_exit_mm = 0.0;
    p.early_exit_rad = 0.0;
    p.enable_stall_exit = true;
    p.stall_vel_mm_s = tuning.stall_vel_mm_s();
    p.stall_min_voltage = tuning.stall_min_voltage;
    p.stall_time_s = tuning.stall_time_s;
    p.settle_speed_mm_s = tuning.settle_speed_mm_s();
    p.settle_turn_rate_rad_s = tuning.settle_turn_rate_rad_s();
    return p;
}

MotionExitMonitor::MotionExitMonitor()
    : params_(),
      small_hold_time_(0.0),
      large_hold_time_(0.0),
      stall_time_(0.0),
      reason_(MotionExitReason::None)
{
}

void MotionExitMonitor::Reset(const MotionExitParams& params)
{
    params_ = params;
    small_hold_time_ = 0.0;
    large_hold_time_ = 0.0;
    stall_time_ = 0.0;
    reason_ = MotionExitReason::None;
}

MotionExitReason MotionExitMonitor::Update(double dt,
                                           bool profile_done,
                                           double remaining_pos_mm,
                                           double pos_error_mm,
                                           double heading_error_rad,
                                           double speed_mm_s,
                                           double turn_rate_rad_s,
                                           double applied_effort_v,
                                           double measured_speed_mm_s)
{
    if (reason_ != MotionExitReason::None) {
        return reason_;
    }
    if (!(dt > 0.0 && std::isfinite(dt))) {
        return MotionExitReason::None;
    }

    // 1. Early-exit radius / angle for smooth motion chaining
    if (params_.early_exit_mm > 0.0 && remaining_pos_mm <= params_.early_exit_mm) {
        if (params_.early_exit_rad <= 0.0 || std::fabs(heading_error_rad) <= params_.early_exit_rad) {
            reason_ = MotionExitReason::EarlyExit;
            return reason_;
        }
    } else if (params_.early_exit_mm <= 0.0 && params_.early_exit_rad > 0.0 &&
               std::fabs(heading_error_rad) <= params_.early_exit_rad) {
        reason_ = MotionExitReason::EarlyExit;
        return reason_;
    }

    // 2. Velocity-stall exit (high sustained voltage with near-zero physical movement)
    const double stall_speed = (measured_speed_mm_s >= 0.0)
                                   ? measured_speed_mm_s
                                   : std::fabs(speed_mm_s);
    if (params_.enable_stall_exit && params_.stall_time_s > 0.0) {
        if (std::fabs(applied_effort_v) >= params_.stall_min_voltage &&
            stall_speed <= params_.stall_vel_mm_s) {
            stall_time_ += dt;
            if (stall_time_ >= params_.stall_time_s) {
                reason_ = MotionExitReason::Stalled;
                return reason_;
            }
        } else {
            stall_time_ = 0.0;
        }
    }

    // 3. Dual-tier settle (evaluated once trajectory reference has reached destination)
    if (profile_done) {
        const double abs_pos = std::fabs(pos_error_mm);
        const double abs_hdg = std::fabs(heading_error_rad);
        const bool slow =
            (params_.settle_speed_mm_s < 0.0 || std::fabs(speed_mm_s) <= params_.settle_speed_mm_s) &&
            (params_.settle_turn_rate_rad_s < 0.0 || std::fabs(turn_rate_rad_s) <= params_.settle_turn_rate_rad_s);

        // Tier 1: small tolerance
        if (abs_pos <= params_.small_pos_tol_mm &&
            abs_hdg <= params_.small_heading_tol_rad && slow) {
            small_hold_time_ += dt;
            if (small_hold_time_ >= params_.small_hold_time_s) {
                reason_ = MotionExitReason::SettledSmall;
                return reason_;
            }
        } else {
            small_hold_time_ = 0.0;
        }

        // Tier 2: wider tolerance fallback
        if (params_.large_hold_time_s > 0.0 &&
            abs_pos <= params_.large_pos_tol_mm &&
            abs_hdg <= params_.large_heading_tol_rad && slow) {
            large_hold_time_ += dt;
            if (large_hold_time_ >= params_.large_hold_time_s) {
                reason_ = MotionExitReason::SettledLarge;
                return reason_;
            }
        } else {
            large_hold_time_ = 0.0;
        }
    }

    return MotionExitReason::None;
}

// ============================================================================
// DriveController
// ============================================================================

DriveController::DriveController()
    : path_(),
      profile_(),
      longitudinal_(tuning.drive_wc(), tuning.drive_b0_mm(),
                    tuning.drive_wo(), tuning.drive_max_disturb_mm()),
      heading_(tuning.turn_wc(), tuning.turn_b0_rad(),
               tuning.turn_wo(), tuning.turn_max_disturb_rad()),
      exit_params_(),
      exit_monitor_(),
      mode_(DriveMode::Idle),
      exit_reason_(MotionExitReason::None),
      elapsed_(0.0),
      prev_measured_s_(0.0),
      measured_vel_filtered_(0.0),
      has_prev_measured_s_(false),
      use_curvature_profile_(true),
      active_(false),
      faulted_(false)
{
}

DriveController::DriveController(double lwc, double lb0, double hwc, double hb0)
    : path_(),
      profile_(),
      longitudinal_(lwc, lb0, lwc * tuning.drive_wo_ratio, tuning.drive_max_disturb_mm()),
      heading_(hwc, hb0, hwc * tuning.turn_wo_ratio, tuning.turn_max_disturb_rad()),
      exit_params_(),
      exit_monitor_(),
      mode_(DriveMode::Idle),
      exit_reason_(MotionExitReason::None),
      elapsed_(0.0),
      prev_measured_s_(0.0),
      measured_vel_filtered_(0.0),
      has_prev_measured_s_(false),
      use_curvature_profile_(true),
      active_(false),
      faulted_(false)
{
}

void DriveController::SetSettleSpeeds(double speed, double turn_rate)
{
    exit_params_.settle_speed_mm_s = speed;
    exit_params_.settle_turn_rate_rad_s = turn_rate;
    if (active_) {
        exit_monitor_.Reset(exit_params_);
    }
}

void DriveController::SetExitParams(const MotionExitParams& params)
{
    exit_params_ = params;
    if (active_) {
        exit_monitor_.Reset(exit_params_);
    }
}

void DriveController::SetEarlyExit(double early_exit_mm, double early_exit_rad)
{
    exit_params_.early_exit_mm = early_exit_mm;
    exit_params_.early_exit_rad = early_exit_rad;
    if (active_) {
        exit_monitor_.Reset(exit_params_);
    }
}

void DriveController::SetStallExit(bool enable)
{
    exit_params_.enable_stall_exit = enable;
    if (active_) {
        exit_monitor_.Reset(exit_params_);
    }
}

bool DriveController::StartPath(const BezierPath& path, const Pose2& measured,
                                double vmax, double amax,
                                double v_start, double v_end,
                                bool use_curvature_profile,
                                double a_dec,
                                double supply_voltage)
{
    active_ = false;
    faulted_ = false;
    mode_ = DriveMode::Idle;
    exit_reason_ = MotionExitReason::None;

    if (!path.valid() ||
        !std::isfinite(amax) || amax <= 0.0 ||
        !std::isfinite(a_dec) ||
        !std::isfinite(vmax) || vmax <= 0.0 ||
        !std::isfinite(v_start) || v_start < 0.0 ||
        !std::isfinite(v_end) || v_end < 0.0 ||
        !std::isfinite(longitudinal_.input_gain()) || longitudinal_.input_gain() <= 0.0 ||
        !std::isfinite(longitudinal_.bandwidth()) || longitudinal_.bandwidth() <= 0.0 ||
        !std::isfinite(tuning.max_voltage) || tuning.max_voltage <= 0.0) {
        return false;
    }

    const double v_avail = (std::isfinite(supply_voltage) && supply_voltage > 0.0)
                               ? AvailableDriveVoltage(supply_voltage)
                               : tuning.max_voltage;
    const double batt_scale = BatteryHeadroomScale(v_avail, tuning.max_voltage);
    const double eff_vmax = vmax * batt_scale;
    const double eff_amax = amax * batt_scale;
    const double eff_adec = (a_dec > 0.0) ? (a_dec * batt_scale) : a_dec;
    const double eff_v_start = std::min(v_start, eff_vmax);
    const double eff_v_end = std::min(v_end, eff_vmax);

    if (!ValidateQuinticLimits(eff_adec > 0.0 ? std::max(eff_amax, eff_adec) : eff_amax,
                               longitudinal_.input_gain(),
                               longitudinal_.bandwidth(), v_avail)) {
        return false;
    }

    path_ = path;

    // Configure fallback/diagnostic quintic profile with global curvature cap
    const double kappa = path_.max_curvature();
    const double curvature_limit = kappa > 0.0
                                       ? std::sqrt(tuning.lateral_accel_max_mm() / kappa)
                                       : eff_vmax;
    const double effective_vmax = std::min(eff_vmax, curvature_limit);
    const bool quintic_ok = profile_.Configure(path_.length(), effective_vmax, eff_amax);

    // Build per-sample curvature-limited velocity profile (supports v_start / v_end chaining)
    use_curvature_profile_ = false;
    if (use_curvature_profile) {
        if (path_.BuildVelocityProfile(eff_vmax, eff_amax, tuning.lateral_accel_max_mm(),
                                       tuning.track_width_mm(), eff_v_start, eff_v_end, eff_adec)) {
            use_curvature_profile_ = true;
        }
    }

    active_ = use_curvature_profile_ || quintic_ok;
    if (!active_) {
        return false;
    }

    mode_ = (kappa < 1e-6) ? DriveMode::Straight : DriveMode::BezierPath;
    elapsed_ = 0.0;
    exit_monitor_.Reset(exit_params_);

    const double projected = path_.ProjectDistance({measured.x, measured.y});
    const double s0 = std::max(0.0, std::min(path_.length(), projected));
    const double heading_reference = path_.HeadingAt(s0);
    const double omega0 = eff_v_start * path_.CurvatureAt(s0);

    longitudinal_.Reset(s0, eff_v_start);
    heading_.Reset(WrapToNear(measured.heading, heading_reference), omega0);
    longitudinal_.SetAppliedInput(0.0);
    heading_.SetAppliedInput(0.0);
    prev_measured_s_ = s0;
    measured_vel_filtered_ = eff_v_start;
    has_prev_measured_s_ = true;
    return true;
}

void DriveController::Reset(const Pose2& p)
{
    longitudinal_.Reset(0.0, 0.0);
    heading_.Reset(p.heading, 0.0);
    longitudinal_.SetAppliedInput(0.0);
    heading_.SetAppliedInput(0.0);
    elapsed_ = 0.0;
    prev_measured_s_ = 0.0;
    measured_vel_filtered_ = 0.0;
    has_prev_measured_s_ = false;
    exit_monitor_.Reset(exit_params_);
    mode_ = DriveMode::Idle;
    exit_reason_ = MotionExitReason::None;
    active_ = false;
    faulted_ = false;
}

void DriveController::SyncFromTuning()
{
    longitudinal_ = Ladrc2(tuning.drive_wc(), tuning.drive_b0_mm(),
                           tuning.drive_wo(), tuning.drive_max_disturb_mm());
    heading_ = Ladrc2(tuning.turn_wc(), tuning.turn_b0_rad(),
                      tuning.turn_wo(), tuning.turn_max_disturb_rad());
    exit_params_ = MotionExitParams();
    exit_monitor_.Reset(exit_params_);
    mode_ = DriveMode::Idle;
    exit_reason_ = MotionExitReason::None;
    elapsed_ = 0.0;
    prev_measured_s_ = 0.0;
    measured_vel_filtered_ = 0.0;
    has_prev_measured_s_ = false;
    use_curvature_profile_ = true;
    active_ = false;
    faulted_ = false;
}

void DriveController::SetLongitudinalGains(double wc, double b0, double wo, double max_disturb)
{
    longitudinal_ = Ladrc2(wc, b0, wo, max_disturb);
}

double DriveController::planned_duration() const
{
    if (use_curvature_profile_ && path_.has_velocity_profile()) {
        return path_.profile_duration();
    }
    return profile_.duration();
}

QuinticState DriveController::SampleReference(double time) const
{
    if (use_curvature_profile_ && path_.has_velocity_profile()) {
        const PathProfileState st = path_.SampleProfileAtTime(time);
        return {st.distance, st.velocity, st.acceleration, st.done};
    }
    return profile_.Sample(time);
}

DriveVoltages DriveController::Update(double dt, const Pose2& measured, double supply_voltage)
{
    if (!active_) return {0.0, 0.0};

    const double total_duration = planned_duration();
    const bool profile_done = elapsed_ >= total_duration;
    const double final_heading = path_.HeadingAt(path_.length());

    const QuinticState ref = profile_done
                                 ? QuinticState{path_.length(), 0.0, 0.0, true}
                                 : SampleReference(elapsed_);

    const double measured_s = MeasurePathDistance(path_, {measured.x, measured.y});
    double theta = path_.HeadingAt(ref.position);
    const double kappa = path_.CurvatureAt(ref.position);
    const double dkappa_ds = path_.CurvatureDerivativeAt(ref.position);

    // Exact curve angular velocity and angular acceleration feedforward:
    //   ω = v · κ
    //   α = a · κ + v² · dκ/ds
    const double omega = profile_done ? 0.0 : (ref.velocity * kappa);
    const double alpha = profile_done
                             ? 0.0
                             : (ref.acceleration * kappa +
                                ref.velocity * ref.velocity * dkappa_ds);

    if (!profile_done) {
        const double s_near = std::max(0.0, std::min(path_.length(), measured_s));
        const Point2 closest = path_.PointAt(s_near);
        const double h_near = path_.HeadingAt(s_near);
        const double e = -(measured.x - closest.x) * std::sin(h_near) +
                          (measured.y - closest.y) * std::cos(h_near);
        const double fade = std::min(1.0, std::fabs(ref.velocity) / 50.0);
        const double raw_correction = tuning.cross_track_gain_rad_per_mm() * e;
        const double max_corr = tuning.cross_track_max_rad();
        const double correction = std::max(-max_corr, std::min(max_corr, raw_correction));
        theta -= fade * correction;
    }

    const double u_long = longitudinal_.Update(dt, measured_s, ref.position,
                                               ref.velocity, ref.acceleration);
    const double measured_heading = WrapToNear(measured.heading, theta);
    const double u_turn = heading_.Update(dt, measured_heading, theta, omega, alpha);

    if (!longitudinal_.valid() || !heading_.valid()) {
        faulted_ = true;
        active_ = false;
        mode_ = DriveMode::Idle;
        exit_reason_ = MotionExitReason::Faulted;
        return {0.0, 0.0};
    }

    // Angular-priority voltage desaturation mixer
    const double voltage_limit = AvailableDriveVoltage(supply_voltage);
    const DriveVoltages out = MixAngularPriority(u_long, u_turn, voltage_limit);
    const double applied_long = 0.5 * (out.left + out.right);
    const double applied_turn = 0.5 * (out.left - out.right);

    // Feed actual applied common-mode and differential voltages back to both ESOs
    longitudinal_.SetAppliedInput(applied_long);
    heading_.SetAppliedInput(applied_turn);

    // Unbiased physical velocity estimate (low-pass filtered ds/dt) for stall detection
    if (has_prev_measured_s_ && dt > 0.0 && std::isfinite(dt)) {
        const double inst_vel = (measured_s - prev_measured_s_) / dt;
        measured_vel_filtered_ = 0.7 * measured_vel_filtered_ + 0.3 * inst_vel;
    } else {
        measured_vel_filtered_ = 0.0;
        has_prev_measured_s_ = true;
    }
    prev_measured_s_ = measured_s;

    // Evaluate early exit, velocity-stall exit, and dual-tier settle
    const double remaining_pos_mm = path_.length() - measured_s;
    const double heading_error_rad = WrapToNear(measured.heading, final_heading) - final_heading;
    const MotionExitReason reason = exit_monitor_.Update(
        dt, profile_done,
        remaining_pos_mm, remaining_pos_mm, heading_error_rad,
        longitudinal_.velocity_estimate(), heading_.velocity_estimate(),
        applied_long, std::fabs(measured_vel_filtered_));

    if (reason != MotionExitReason::None) {
        exit_reason_ = reason;
        active_ = false;
        mode_ = DriveMode::Idle;
    }

    if (!profile_done) {
        elapsed_ += dt;
    }
    return out;
}

// ============================================================================
// RamseteController (Pure C++11, SI Meters Internally)
// ============================================================================

RamseteController::RamseteController(double b, double zeta)
    : b_(b > 0.0 ? b : 2.0),
      zeta_((zeta > 0.0 && zeta < 1.0) ? zeta : 0.7)
{
}

RamseteController RamseteController::FromTuning()
{
    return RamseteController(tuning.ramsete_b, tuning.ramsete_zeta);
}

void RamseteController::SetGains(double b, double zeta)
{
    if (std::isfinite(b) && b > 0.0) {
        b_ = b;
    }
    if (std::isfinite(zeta) && zeta > 0.0 && zeta < 1.0) {
        zeta_ = zeta;
    }
}

RamseteOutput RamseteController::Calculate(const Pose2& current_mm,
                                           const Pose2& desired_mm,
                                           double desired_v_mm_s,
                                           double desired_omega_rad_s,
                                           double track_width_mm,
                                           double max_speed_mm_s,
                                           double voltage_limit) const
{
    RamseteOutput out = {0.0, 0.0, 0.0, 0.0, {0.0, 0.0}};

    if (!std::isfinite(current_mm.x) || !std::isfinite(current_mm.y) ||
        !std::isfinite(current_mm.heading) || !std::isfinite(desired_mm.x) ||
        !std::isfinite(desired_mm.y) || !std::isfinite(desired_mm.heading) ||
        !std::isfinite(desired_v_mm_s) || !std::isfinite(desired_omega_rad_s) ||
        !std::isfinite(track_width_mm) || track_width_mm <= 0.0 ||
        !std::isfinite(max_speed_mm_s) || max_speed_mm_s <= 0.0) {
        return out;
    }

    // Transform global pose error into robot body frame (converted to SI meters)
    const double dx_m = (desired_mm.x - current_mm.x) * kMmToMeters;
    const double dy_m = (desired_mm.y - current_mm.y) * kMmToMeters;
    const double c = std::cos(current_mm.heading);
    const double s = std::sin(current_mm.heading);

    const double e_x = c * dx_m + s * dy_m;
    const double e_y = -s * dx_m + c * dy_m;
    const double e_theta = WrapToNear(desired_mm.heading, current_mm.heading) - current_mm.heading;

    const double v_ref = desired_v_mm_s * kMmToMeters;
    const double w_ref = desired_omega_rad_s;

    // Nonlinear time-varying RAMSETE gain: k = 2·ζ·√(ω_ref² + b·v_ref²)
    const double k = 2.0 * zeta_ * std::sqrt(w_ref * w_ref + b_ * v_ref * v_ref);

    // Commanded chassis velocities in SI units
    const double v_cmd_m_s = v_ref * std::cos(e_theta) + k * e_x;
    const double w_cmd_rad_s = w_ref + k * e_theta + b_ * v_ref * SafeSinc(e_theta) * e_y;

    out.v_mm_s = v_cmd_m_s * kMetersToMm;
    out.omega_rad_s = w_cmd_rad_s;

    // Differential drive inverse kinematics (CW positive: left = v + ½·W·ω, right = v − ½·W·ω)
    const double half_w_omega = 0.5 * track_width_mm * out.omega_rad_s;
    out.left_mm_s = out.v_mm_s + half_w_omega;
    out.right_mm_s = out.v_mm_s - half_w_omega;

    // Convert to voltages using nominal motor calibration voltage, then clamp to live battery headroom
    const double v_nom = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                             ? tuning.max_voltage
                             : 12.0;
    const double v_lim = AvailableDriveVoltage(voltage_limit);
    const double u_long = (out.v_mm_s / max_speed_mm_s) * v_nom;
    const double u_turn = (half_w_omega / max_speed_mm_s) * v_nom;
    out.volts = MixAngularPriority(u_long, u_turn, v_lim);

    return out;
}

RamseteOutput RamseteController::CalculateInches(double cur_x_in, double cur_y_in, double cur_heading_rad,
                                                 double ref_x_in, double ref_y_in, double ref_heading_rad,
                                                 double ref_v_in_s, double ref_omega_rad_s,
                                                 double track_width_in,
                                                 double max_speed_in_s,
                                                 double voltage_limit) const
{
    const Pose2 cur = {cur_x_in * kMmPerIn, cur_y_in * kMmPerIn, cur_heading_rad};
    const Pose2 ref = {ref_x_in * kMmPerIn, ref_y_in * kMmPerIn, ref_heading_rad};
    return Calculate(cur, ref, ref_v_in_s * kMmPerIn, ref_omega_rad_s,
                     track_width_in * kMmPerIn, max_speed_in_s * kMmPerIn, voltage_limit);
}
