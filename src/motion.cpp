#include "motion.h"
#include "autons.h"
#include "drivetrain.h"
#include "robot.h"
#include "subsystems.h"
#include "telemetry.h"
#include "tuning.h"
#include "vex.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <string>

using namespace vex;

namespace {

const double kPi = 3.14159265358979323846;
const double kDegToRad = kPi / 180.0;
const double kMmPerIn = 25.4;

const uint32_t kOdomLoopPeriodMs = 10;
const double kMinDtSec = 0.002;
const double kMaxDtSec = 0.050;

double ClampDouble(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

class ScopedMutex
{
public:
    explicit ScopedMutex(vex::mutex& m) : mutex_(m) { mutex_.lock(); }
    ~ScopedMutex() { mutex_.unlock(); }
private:
    ScopedMutex(const ScopedMutex&);
    ScopedMutex& operator=(const ScopedMutex&);
    vex::mutex& mutex_;
};

// ============================================================================
// Persistent Global Odometry & Optional DSR / MCL Localization State
// ============================================================================

vex::mutex g_odom_mutex;
std::atomic<bool> g_odom_running(false);
std::atomic<bool> g_odom_stop_req(false);
std::atomic<bool> g_odom_task_exited(true);
vex::task g_odom_task;

// File-scope static storage (≈22 KB in BSS, never on small V5 task stacks)
MonteCarloLocalizer g_mcl_localizer;
DistanceSensorMount g_distance_mounts[kMaxDistanceSensors] = {
    {0.0, 0.0, 0.0, false},
    {0.0, 0.0, 0.0, false},
    {0.0, 0.0, 0.0, false},
    {0.0, 0.0, 0.0, false}
};
Pose2 g_mcl_prev_odom = {0.0, 0.0, 0.0};

// File-scope static motion buffers (in BSS, never on small V5 task stacks)
BezierPath g_motion_path;
DriveController g_motion_drive_ctrl;
BezierPath g_ramsete_path;
TelemetrySample g_motion_sample;

// ============================================================================
// Async Motion Runner & Progress Tracking State
// ============================================================================

enum class AsyncMotionType
{
    None = 0,
    Drive,
    Turn,
    BezierDrive,
    MoveToPoint,
    MoveToPose
};

struct AsyncMotionJob
{
    AsyncMotionType type;
    double a; // distance_in / angle_deg / forward_in / x_in
    double b; // speed_pct / right_in / y_in
    double c; // timeout_s / end_heading_deg / target_heading_deg
    double d; // early_exit / lead
    double e; // v_start_in_s / max_vel_in_s
    double f; // v_end_in_s / early_exit_in
    double g; // timeout_s / v_start_in_s
    double h; // v_end_in_s (for BezierDrive)
    bool flag; // reversed

    AsyncMotionJob()
        : type(AsyncMotionType::None),
          a(0.0), b(0.0), c(0.0), d(0.0), e(0.0), f(0.0), g(0.0), h(0.0),
          flag(false)
    {
    }
};

vex::mutex g_async_mutex;
vex::mutex g_progress_mutex;
AsyncMotionJob g_async_job;
vex::task g_async_task;

std::atomic<bool> g_motion_running(false);
std::atomic<bool> g_motion_cancel_req(false);
std::atomic<bool> g_async_task_active(false);
std::atomic<bool> g_async_task_exited(true);

double g_motion_traveled_in = 0.0;
double g_motion_remaining_in = 0.0;

void set_motion_progress(double traveled_in, double remaining_in)
{
    ScopedMutex lock(g_progress_mutex);
    g_motion_traveled_in = std::isfinite(traveled_in) ? std::max(0.0, traveled_in) : 0.0;
    g_motion_remaining_in = std::isfinite(remaining_in) ? std::max(0.0, remaining_in) : 0.0;
}

class ScopedBlockingMotionGuard
{
public:
    ScopedBlockingMotionGuard()
    {
        g_motion_running.store(true);
    }
    ~ScopedBlockingMotionGuard()
    {
        g_motion_running.store(false);
    }
private:
    ScopedBlockingMotionGuard(const ScopedBlockingMotionGuard&);
    ScopedBlockingMotionGuard& operator=(const ScopedBlockingMotionGuard&);
};

// ============================================================================
// Hardware & Sensor Helpers
// ============================================================================

void stop_drive()
{
    chassis.Stop(brake);
}

void set_drive(double left_volts, double right_volts)
{
    chassis.SetVoltage(left_volts, right_volts);
}

// Halts drivetrain and displays failure on Brain and Controller screens
// with ≥ 50 ms spacing between every Controller radio packet.
void show_failure(const char* message)
{
    stop_drive();
    Brain.Screen.clearScreen();
    Brain.Screen.setPenColor(color(255, 100, 100));
    Brain.Screen.printAt(20, 120, message);

    Controller.Screen.setCursor(3, 1);
    wait(55, msec);
    Controller.Screen.clearLine(3);
    wait(55, msec);
    Controller.Screen.print("%s", message);
    wait(55, msec);
    Controller.rumble("..");
}

double speed_scale(double speed_pct)
{
    if (!std::isfinite(speed_pct)) return 1.0;
    return ClampDouble(speed_pct / 100.0, 0.01, 1.0);
}

double available_voltage()
{
    const double battery = Brain.Battery.voltage(volt);
    if (!std::isfinite(battery) || battery <= 0.0) {
        return tuning.max_voltage;
    }
    return std::min(tuning.max_voltage, battery);
}

double imu_scale()
{
    if (std::isfinite(tuning.imu_scale_factor) && tuning.imu_scale_factor > 0.0) {
        return tuning.imu_scale_factor;
    }
    return 1.0;
}

// Reads continuous heading in clockwise-positive radians with empirical IMU scale factor,
// falling back to differential wheel encoders if IMU is unavailable or calibrating.
double imu_heading_rad()
{
    if (!g_imu_calibration_failed && imu.installed() && !imu.isCalibrating()) {
        const double raw_deg = imu.rotation(degrees);
        if (std::isfinite(raw_deg)) {
            return raw_deg * imu_scale() * kDegToRad;
        }
    }
    if (has_left_drive_motor() && has_right_drive_motor()) {
        return (average_left_mm() - average_right_mm()) / std::max(1.0, tuning.track_width_mm());
    }
    return 0.0;
}

// Reads inertial angular velocity in rad/s with IMU scale factor, returning 0.0 if unavailable.
double imu_rate_rad_s()
{
    if (!g_imu_calibration_failed && imu.installed() && !imu.isCalibrating()) {
        const double raw_dps = imu.gyroRate(zaxis, dps);
        if (std::isfinite(raw_dps)) {
            return raw_dps * imu_scale() * kDegToRad;
        }
    }
    return 0.0;
}

// Gathers current sensor readings into an OdometryMeasurement packet (mm, rad).
// Robot uses 4x drivetrain 6:1 motor encoders + drivetrain IMU (no external tracking wheel).
OdometryMeasurement read_measurement()
{
    return OdometryMeasurement(
        average_left_mm(),
        average_right_mm(),
        0.0,
        imu_heading_rad(),
        imu_rate_rad_s(),
        false);
}

void odom_step_once(double dt)
{
    const OdometryMeasurement m = read_measurement();
    ScopedMutex lock(g_odom_mutex);
    const Pose2 prev = g_odometry.pose();
    const Pose2 curr = g_odometry.Update(dt, m);
    if (tuning.use_mcl && g_mcl_localizer.initialized()) {
        g_mcl_localizer.PredictFromPoseDelta(prev, curr);
        g_mcl_localizer.AnchorHeading(curr.heading);
        g_mcl_prev_odom = curr;
    }
}

int odom_task_fn()
{
    vex::timer loop_timer;
    double prev_t = loop_timer.time(vex::sec);

    // Ensure odometry baseline is initialized cleanly on task entry
    {
        const OdometryMeasurement init_m = read_measurement();
        ScopedMutex lock(g_odom_mutex);
        g_odometry.Update(0.010, init_m);
        g_mcl_prev_odom = g_odometry.pose();
    }

    while (!g_odom_stop_req.load()) {
        const double now_t = loop_timer.time(vex::sec);
        double dt = now_t - prev_t;
        prev_t = now_t;
        if (!std::isfinite(dt) || dt < kMinDtSec) {
            dt = 0.010;
        } else if (dt > kMaxDtSec) {
            dt = kMaxDtSec;
        }

        odom_step_once(dt);
        vex::this_thread::sleep_for(kOdomLoopPeriodMs);
    }

    g_odom_task_exited.store(true);
    return 0;
}

double timeout_for(double timeout_s, double planned_s)
{
    return (std::isfinite(timeout_s) && timeout_s > 0.0)
               ? timeout_s
               : (planned_s + tuning.motion_timeout_margin_s);
}

double wait_tick(timer& clock, double& last_s)
{
    const double hz = (std::isfinite(tuning.control_hz) && tuning.control_hz > 1.0)
                          ? tuning.control_hz
                          : 100.0;
    const int loop_ms = static_cast<int>(1000.0 / hz + 0.5);
    wait(std::max(1, loop_ms), msec);
    const double now = clock.time(sec);
    const double dt = now - last_s;
    last_s = now;
    return ClampDouble(std::isfinite(dt) ? dt : 0.010, 0.001, 0.05);
}

Pose2 global_to_local_frame(const Pose2& global, const Pose2& origin)
{
    const double gx = global.x - origin.x;
    const double gy = global.y - origin.y;
    const double c = std::cos(origin.heading);
    const double s = std::sin(origin.heading);
    return {
        c * gx + s * gy,
        -s * gx + c * gy,
        global.heading - origin.heading
    };
}

Pose2 to_path_frame(const Pose2& local_pose, bool reverse)
{
    if (!reverse) return local_pose;
    return {-local_pose.x, -local_pose.y, local_pose.heading};
}

void log_extended_telemetry(const TelemetrySample& sample, double actual_dt_s)
{
    TelemetryLog(sample,
                 actual_dt_s,
                 chassis.GetMaxMotorTempC(),
                 chassis.GetMaxMotorCurrentA(),
                 lift_position_deg(),
                 lift_target_deg(),
                 lift_last_voltage());
}

// ============================================================================
// Core Motion Implementations (Called by Blocking & Async Wrappers)
// ============================================================================

bool follow_path_impl(double dx, double dy, double end_heading_rad,
                      double speed_pct, double timeout_s,
                      double early_exit_in, double v_start_in_s, double v_end_in_s,
                      double a_max_mm_s2 = -1.0, double a_dec_mm_s2 = -1.0)
{
    const bool reverse = dx < 0.0;
    if (!g_motion_path.Configure(reverse ? -dx : dx, reverse ? -dy : dy,
                                 end_heading_rad, tuning.min_turn_radius_mm())) {
        show_failure("Auton path invalid");
        return false;
    }

    if (!odom_is_running()) {
        odom_step_once(0.010);
    }
    const Pose2 start_global = get_pose();
    const Pose2 start_path = to_path_frame(global_to_local_frame(start_global, start_global), reverse);

    g_motion_drive_ctrl.SyncFromTuning();
    const bool is_curve = (std::fabs(dy) > 1e-6) || (std::fabs(end_heading_rad) > 1e-6);
    if (is_curve) {
        const double curve_wc = 4.0 / (tuning.drive_settle_time * 1.8);
        const double curve_b0 = tuning.drive_b0_mm() * 1.5;
        const double curve_wo = curve_wc * 3.5;
        g_motion_drive_ctrl.SetLongitudinalGains(curve_wc, curve_b0, curve_wo,
                                                 tuning.drive_max_disturb_mm());
    }
    MotionExitParams exit_params = MotionExitParams::FromTuning();
    g_motion_drive_ctrl.SetExitParams(exit_params);
    g_motion_drive_ctrl.SetEarlyExit(std::max(0.0, std::isfinite(early_exit_in) ? early_exit_in : 0.0) * kMmPerIn,
                                     0.0);
    g_motion_drive_ctrl.SetStallExit(true);

    const double v_max = tuning.v_max_mm_s() * speed_scale(speed_pct);
    const double a_max = (std::isfinite(a_max_mm_s2) && a_max_mm_s2 > 0.0)
                             ? a_max_mm_s2
                             : tuning.a_max_mm_s2();
    const double v_start = std::max(0.0, std::isfinite(v_start_in_s) ? v_start_in_s : 0.0) * kMmPerIn;
    const double v_end = std::max(0.0, std::isfinite(v_end_in_s) ? v_end_in_s : 0.0) * kMmPerIn;

    if (!g_motion_drive_ctrl.StartPath(g_motion_path, start_path, v_max, a_max,
                                       v_start, v_end, true, a_dec_mm_s2,
                                       available_voltage())) {
        show_failure("Auton drive limits invalid");
        return false;
    }

    const double path_len_in = g_motion_path.length() / kMmPerIn;
    set_motion_progress(0.0, path_len_in);

    const unsigned int log_segment = TelemetryBeginSegment();
    const double limit_s = timeout_for(timeout_s, g_motion_drive_ctrl.planned_duration());
    timer clock;
    clock.reset();
    const double start_s = clock.time(sec);
    double last_s = start_s;

    while (g_motion_drive_ctrl.active() && (clock.time(sec) - start_s) < limit_s) {
        if (g_motion_cancel_req.load()) {
            stop_drive();
            return false;
        }

        const double dt = wait_tick(clock, last_s);
        if (!odom_is_running()) {
            odom_step_once(dt);
        }

        const Pose2 global_pose = get_pose();
        const Pose2 pose = to_path_frame(global_to_local_frame(global_pose, start_global), reverse);
        const double sample_profile_time = g_motion_drive_ctrl.elapsed();
        const DriveVoltages out = g_motion_drive_ctrl.Update(dt, pose, available_voltage());

        if (g_motion_drive_ctrl.faulted()) {
            show_failure("Auton drive fault");
            return false;
        }

        if (reverse) set_drive(-out.right, -out.left);
        else set_drive(out.left, out.right);

        const double measured_s = MeasurePathDistance(g_motion_path, {pose.x, pose.y});
        set_motion_progress(measured_s / kMmPerIn, (g_motion_path.length() - measured_s) / kMmPerIn);

        if (TelemetryActive()) {
            const QuinticState ref = g_motion_drive_ctrl.SampleReference(sample_profile_time);
            const Point2 ref_point = g_motion_path.PointAt(ref.position);
            const double ref_heading = g_motion_path.HeadingAt(ref.position);
            const Point2 closest = g_motion_path.PointAt(g_motion_path.ProjectDistance({pose.x, pose.y}));
            const double cross_track = -(pose.x - closest.x) * std::sin(ref_heading) +
                                       (pose.y - closest.y) * std::cos(ref_heading);
            const double left_applied = reverse ? -out.right : out.left;
            const double right_applied = reverse ? -out.left : out.right;
            g_motion_sample = {
                log_segment, "drive", true, TelemetryTime(), "in",
                ref.position / kMmPerIn, measured_s / kMmPerIn,
                ref.velocity / kMmPerIn,
                g_motion_drive_ctrl.longitudinal_velocity_estimate() / kMmPerIn,
                ref.acceleration / kMmPerIn,
                g_motion_drive_ctrl.longitudinal_disturbance_estimate() / kMmPerIn,
                "in/s", "in/s^2", g_motion_drive_ctrl.longitudinal_output(),
                available_voltage(), left_applied, right_applied,
                ref_heading / kDegToRad, pose.heading / kDegToRad,
                ref_point.x / kMmPerIn, ref_point.y / kMmPerIn,
                pose.x / kMmPerIn, pose.y / kMmPerIn,
                cross_track / kMmPerIn,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u
            };
            log_extended_telemetry(g_motion_sample, dt);
        }
    }

    if (g_motion_drive_ctrl.active()) {
        show_failure("Auton drive timeout");
        return false;
    }
    set_motion_progress(path_len_in, 0.0);
    return true;
}

bool turn_by_impl(double angle_rad, double speed_pct, double timeout_s, double early_exit_deg)
{
    if (!std::isfinite(tuning.turn_a_max_rad_s2()) || tuning.turn_a_max_rad_s2() <= 0.0 ||
        !std::isfinite(tuning.turn_b0_rad()) || tuning.turn_b0_rad() <= 0.0 ||
        !std::isfinite(tuning.turn_wc()) || tuning.turn_wc() <= 0.0 ||
        !std::isfinite(tuning.max_voltage) || tuning.max_voltage <= 0.0) {
        show_failure("Auton turn limits invalid");
        return false;
    }
    if (!std::isfinite(angle_rad)) {
        show_failure("Auton turn angle invalid");
        return false;
    }
    if (std::fabs(angle_rad) < 1e-6) {
        set_motion_progress(0.0, 0.0);
        return true;
    }

    const double batt_scale = BatteryHeadroomScale(available_voltage(), tuning.max_voltage);
    QuinticProfile profile;
    if (!profile.Configure(angle_rad,
                           tuning.turn_v_max_rad_s() * speed_scale(speed_pct) * batt_scale,
                           tuning.turn_a_max_rad_s2() * batt_scale)) {
        show_failure("Auton turn profile invalid");
        return false;
    }

    const double start = imu_heading_rad();
    const double target = start + angle_rad;
    Ladrc2 heading(tuning.turn_wc(), tuning.turn_b0_rad(),
                   tuning.turn_wo(), tuning.turn_max_disturb_rad());
    heading.Reset(start, 0.0);
    heading.SetAppliedInput(0.0);

    MotionExitParams exit_params = MotionExitParams::FromTuning();
    exit_params.early_exit_mm = 0.0;
    exit_params.early_exit_rad = std::max(0.0, std::isfinite(early_exit_deg) ? early_exit_deg : 0.0) * kDegToRad;
    exit_params.enable_stall_exit = true;
    MotionExitMonitor exit_monitor;
    exit_monitor.Reset(exit_params);

    const double total_deg = std::fabs(angle_rad) / kDegToRad;
    set_motion_progress(0.0, total_deg);

    double elapsed = 0.0;
    double prev_measured = start;
    double filtered_omega = 0.0;
    const unsigned int log_segment = TelemetryBeginSegment();
    const double limit_s = timeout_for(timeout_s, profile.duration());
    timer clock;
    clock.reset();
    const double start_s = clock.time(sec);
    double last_s = start_s;

    while ((clock.time(sec) - start_s) < limit_s) {
        if (g_motion_cancel_req.load()) {
            stop_drive();
            return false;
        }

        const double dt = wait_tick(clock, last_s);
        if (!odom_is_running()) {
            odom_step_once(dt);
        }

        const double measured = imu_heading_rad();
        const bool profile_done = elapsed >= profile.duration();
        const QuinticState ref = profile_done
                                     ? QuinticState{angle_rad, 0.0, 0.0, true}
                                     : profile.Sample(elapsed);

        const double u = heading.Update(dt, measured, start + ref.position,
                                        ref.velocity, ref.acceleration);
        if (!heading.valid()) {
            show_failure("Auton turn fault");
            return false;
        }

        const double limit = available_voltage();
        const double applied = ClampDouble(u, -limit, limit);
        set_drive(applied, -applied);
        heading.SetAppliedInput(applied);

        const double inst_omega = (measured - prev_measured) / dt;
        filtered_omega = 0.7 * filtered_omega + 0.3 * inst_omega;
        prev_measured = measured;

        const double heading_err_rad = target - measured;
        const double traveled_deg = std::fabs(measured - start) / kDegToRad;
        const double remaining_deg = std::fabs(heading_err_rad) / kDegToRad;
        set_motion_progress(traveled_deg, remaining_deg);

        if (TelemetryActive()) {
            const double measured_deg = (measured - start) / kDegToRad;
            const double measured_heading_deg = measured / kDegToRad;
            const double ref_deg = (start + ref.position) / kDegToRad;
            const double battery = available_voltage();
            g_motion_sample = {
                log_segment, "turn", false, TelemetryTime(), "deg",
                ref.position / kDegToRad, measured_deg, ref.velocity / kDegToRad,
                heading.velocity_estimate() / kDegToRad,
                ref.acceleration / kDegToRad, heading.disturbance() / kDegToRad,
                "deg/s", "deg/s^2", applied, battery, applied, -applied,
                ref_deg, measured_heading_deg, 0.0, 0.0, 0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u
            };
            log_extended_telemetry(g_motion_sample, dt);
        }

        if (!profile_done) {
            elapsed += dt;
        }

        // Convert rotational wheel rim speed to mm/s so stall_vel_mm_s applies uniformly
        const double wheel_rim_speed_mm_s = 0.5 * tuning.track_width_mm() * std::fabs(filtered_omega);
        const MotionExitReason reason = exit_monitor.Update(
            dt, profile_done,
            0.0, 0.0, heading_err_rad,
            0.0, heading.velocity_estimate(),
            applied, wheel_rim_speed_mm_s);

        if (reason != MotionExitReason::None) {
            set_motion_progress(total_deg, 0.0);
            return true;
        }
    }

    show_failure("Auton turn timeout");
    return false;
}

bool move_to_point_impl(double x_in, double y_in, bool reversed,
                        double max_vel_in_s, double early_exit_in, double timeout_s)
{
    if (!std::isfinite(x_in) || !std::isfinite(y_in)) {
        show_failure("Auton MTP input invalid");
        return false;
    }

    if (!odom_is_running()) {
        odom_step_once(0.010);
    }

    const double tx_mm = x_in * kMmPerIn;
    const double ty_mm = y_in * kMmPerIn;
    const Pose2 start_pose = get_pose();
    const double d0_mm = std::hypot(tx_mm - start_pose.x, ty_mm - start_pose.y);
    if (d0_mm < 1e-3) {
        set_motion_progress(0.0, 0.0);
        return true;
    }

    const double batt_scale = BatteryHeadroomScale(available_voltage(), tuning.max_voltage);
    const double v_max_mm_s = ((std::isfinite(max_vel_in_s) && max_vel_in_s > 0.0)
                                   ? std::min(tuning.v_max_mm_s(), max_vel_in_s * kMmPerIn)
                                   : tuning.v_max_mm_s()) * batt_scale;
    const double a_max_mm_s2 = std::max(100.0, tuning.a_max_mm_s2() * batt_scale);
    const double planned_s = (d0_mm / std::max(100.0, v_max_mm_s)) + 1.5;
    const double limit_s = (std::isfinite(timeout_s) && timeout_s > 0.0)
                               ? timeout_s
                               : (planned_s + tuning.motion_timeout_margin_s);

    Ladrc2 lat_ctrl(tuning.drive_wc(), tuning.drive_b0_mm(),
                    tuning.drive_wo(), tuning.drive_max_disturb_mm());
    Ladrc2 heading_ctrl(tuning.turn_wc(), tuning.turn_b0_rad(),
                        tuning.turn_wo(), tuning.turn_max_disturb_rad());

    lat_ctrl.Reset(-d0_mm, 0.0);
    lat_ctrl.SetAppliedInput(0.0);
    heading_ctrl.Reset(start_pose.heading, 0.0);
    heading_ctrl.SetAppliedInput(0.0);

    MotionExitParams exit_params = MotionExitParams::FromTuning();
    exit_params.early_exit_mm = std::max(0.0, std::isfinite(early_exit_in) ? early_exit_in : 0.0) * kMmPerIn;
    exit_params.early_exit_rad = 0.0;
    exit_params.enable_stall_exit = true;
    MotionExitMonitor exit_monitor;
    exit_monitor.Reset(exit_params);

    const double close_radius_mm = std::max(150.0, 2.5 * tuning.large_pos_tol_mm());
    bool close_locked = false;
    double locked_heading = start_pose.heading;

    double ref_pos = -d0_mm;
    double ref_vel = 0.0;
    double prev_dist = d0_mm;
    double measured_vel_filtered = 0.0;

    set_motion_progress(0.0, d0_mm / kMmPerIn);

    const unsigned int log_segment = TelemetryBeginSegment();
    timer clock;
    clock.reset();
    const double start_s = clock.time(sec);
    double last_s = start_s;

    while ((clock.time(sec) - start_s) < limit_s) {
        if (g_motion_cancel_req.load()) {
            stop_drive();
            return false;
        }

        const double dt = wait_tick(clock, last_s);
        if (!odom_is_running()) {
            odom_step_once(dt);
        }

        const Pose2 cur = get_pose();
        const double dx = tx_mm - cur.x;
        const double dy = ty_mm - cur.y;
        const double dist = std::hypot(dx, dy);

        double target_heading = locked_heading;
        if (!close_locked) {
            const double angle_to_pt = std::atan2(dy, dx);
            target_heading = reversed ? (angle_to_pt + kPi) : angle_to_pt;
            if (dist <= close_radius_mm) {
                close_locked = true;
                locked_heading = target_heading;
            }
        }

        const double target_near = WrapToNear(target_heading, cur.heading);
        const double theta_err = target_near - cur.heading;
        const double travel_dir = reversed ? (target_heading + kPi) : target_heading;

        // When close, use signed projection onto locked travel axis to handle tiny overshoot
        const double signed_dist = close_locked
                                       ? (dx * std::cos(travel_dir) + dy * std::sin(travel_dir))
                                       : dist;
        const double y_meas = -signed_dist;

        // Velocity-limited stopping envelope driven from remaining reference distance (-ref_pos)
        const double cos_err = std::cos(theta_err);
        const double align_scale = close_locked ? 1.0 : std::max(0.0, cos_err);
        const double ref_rem = -ref_pos;
        const double v_brake = std::sqrt(2.0 * a_max_mm_s2 * std::fabs(ref_rem));
        const double v_des_mag = std::min(v_max_mm_s, v_brake) * align_scale;
        const double v_des = (ref_rem >= 0.0) ? v_des_mag : -v_des_mag;

        const double dv = ClampDouble(v_des - ref_vel, -a_max_mm_s2 * dt, a_max_mm_s2 * dt);
        double ref_acc = dv / dt;
        const double prev_ref_pos = ref_pos;
        ref_vel += dv;
        ref_pos += ref_vel * dt;

        // Prevent reference from crossing past 0.0 or running far ahead of physical pose
        if ((prev_ref_pos <= 0.0 && ref_pos >= 0.0) ||
            (prev_ref_pos >= 0.0 && ref_pos <= 0.0)) {
            ref_pos = 0.0;
            ref_vel = 0.0;
            ref_acc = 0.0;
        }
        ref_pos = ClampDouble(ref_pos, y_meas - 150.0, y_meas + 150.0);
        if ((signed_dist >= 0.0 && ref_pos > 0.0) ||
            (signed_dist <= 0.0 && ref_pos < 0.0)) {
            ref_pos = 0.0;
            ref_vel = 0.0;
            ref_acc = 0.0;
        }

        double u_lat = lat_ctrl.Update(dt, y_meas, ref_pos, ref_vel, ref_acc);
        const double u_turn = heading_ctrl.Update(dt, cur.heading, target_near, 0.0, 0.0);

        if (!lat_ctrl.valid() || !heading_ctrl.valid()) {
            show_failure("Auton MTP fault");
            return false;
        }

        // Cosine scaling reduces forward drive while heading error is large
        if (!close_locked) {
            u_lat *= std::max(0.0, cos_err);
        }

        const double v_limit = available_voltage();
        const double vel_v_cap = std::min(
            v_limit,
            tuning.max_voltage * ClampDouble(v_max_mm_s / std::max(1.0, tuning.v_max_mm_s()), 0.1, 1.0));
        u_lat = ClampDouble(u_lat, -vel_v_cap, vel_v_cap);

        const double u_long = reversed ? -u_lat : u_lat;
        const DriveVoltages out = MixAngularPriority(u_long, u_turn, v_limit);
        set_drive(out.left, out.right);

        const double applied_long = 0.5 * (out.left + out.right);
        const double applied_turn = 0.5 * (out.left - out.right);
        lat_ctrl.SetAppliedInput(reversed ? -applied_long : applied_long);
        heading_ctrl.SetAppliedInput(applied_turn);

        const double inst_vel = (prev_dist - dist) / dt;
        measured_vel_filtered = 0.7 * measured_vel_filtered + 0.3 * inst_vel;
        prev_dist = dist;

        set_motion_progress(std::max(0.0, (d0_mm - dist) / kMmPerIn), dist / kMmPerIn);

        if (TelemetryActive()) {
            g_motion_sample = {
                log_segment, "mtp", true, TelemetryTime(), "in",
                (d0_mm + ref_pos) / kMmPerIn, (d0_mm - dist) / kMmPerIn,
                ref_vel / kMmPerIn, lat_ctrl.velocity_estimate() / kMmPerIn,
                ref_acc / kMmPerIn, lat_ctrl.disturbance() / kMmPerIn,
                "in/s", "in/s^2", u_long, available_voltage(),
                out.left, out.right,
                target_near / kDegToRad, cur.heading / kDegToRad,
                x_in, y_in, cur.x / kMmPerIn, cur.y / kMmPerIn,
                0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u
            };
            log_extended_telemetry(g_motion_sample, dt);
        }

        const bool near_target = (dist <= close_radius_mm) || (std::fabs(ref_pos) <= 2.0);
        const MotionExitReason reason = exit_monitor.Update(
            dt, near_target,
            dist, dist, 0.0,
            lat_ctrl.velocity_estimate(), heading_ctrl.velocity_estimate(),
            applied_long, std::fabs(measured_vel_filtered));

        if (reason != MotionExitReason::None) {
            set_motion_progress(d0_mm / kMmPerIn, 0.0);
            return true;
        }
    }

    show_failure("Auton MTP timeout");
    return false;
}

bool move_to_pose_impl(double x_in, double y_in, double target_heading_deg,
                       double lead, bool reversed,
                       double max_vel_in_s, double early_exit_in, double timeout_s)
{
    if (!std::isfinite(x_in) || !std::isfinite(y_in) || !std::isfinite(target_heading_deg)) {
        show_failure("Auton Boomerang invalid");
        return false;
    }

    if (!odom_is_running()) {
        odom_step_once(0.010);
    }

    const double tx_mm = x_in * kMmPerIn;
    const double ty_mm = y_in * kMmPerIn;
    const double theta_t = target_heading_deg * kDegToRad;
    const double lead_val = (std::isfinite(lead) && lead >= 0.0)
                                ? ClampDouble(lead, 0.0, 0.95)
                                : ClampDouble(tuning.boomerang_lead, 0.0, 0.95);
    const double drift_k = (std::isfinite(tuning.boomerang_drift_k) && tuning.boomerang_drift_k > 0.0)
                               ? tuning.boomerang_drift_k
                               : 2.0;

    const Pose2 start_pose = get_pose();
    const double d0_mm = std::hypot(tx_mm - start_pose.x, ty_mm - start_pose.y);
    const double batt_scale = BatteryHeadroomScale(available_voltage(), tuning.max_voltage);
    const double v_max_mm_s = ((std::isfinite(max_vel_in_s) && max_vel_in_s > 0.0)
                                   ? std::min(tuning.v_max_mm_s(), max_vel_in_s * kMmPerIn)
                                   : tuning.v_max_mm_s()) * batt_scale;
    const double a_max_mm_s2 = std::max(100.0, tuning.a_max_mm_s2() * batt_scale);
    const double planned_s = (d0_mm / std::max(100.0, v_max_mm_s)) + 2.0;
    const double limit_s = (std::isfinite(timeout_s) && timeout_s > 0.0)
                               ? timeout_s
                               : (planned_s + tuning.motion_timeout_margin_s);

    Ladrc2 lat_ctrl(tuning.drive_wc(), tuning.drive_b0_mm(),
                    tuning.drive_wo(), tuning.drive_max_disturb_mm());
    Ladrc2 heading_ctrl(tuning.turn_wc(), tuning.turn_b0_rad(),
                        tuning.turn_wo(), tuning.turn_max_disturb_rad());

    lat_ctrl.Reset(-d0_mm, 0.0);
    lat_ctrl.SetAppliedInput(0.0);
    heading_ctrl.Reset(start_pose.heading, 0.0);
    heading_ctrl.SetAppliedInput(0.0);

    MotionExitParams exit_params = MotionExitParams::FromTuning();
    exit_params.early_exit_mm = std::max(0.0, std::isfinite(early_exit_in) ? early_exit_in : 0.0) * kMmPerIn;
    exit_params.early_exit_rad = 0.0;
    exit_params.enable_stall_exit = true;
    MotionExitMonitor exit_monitor;
    exit_monitor.Reset(exit_params);

    const double close_radius_mm = std::max(175.0, 2.5 * tuning.large_pos_tol_mm());
    const double dir_sign = reversed ? -1.0 : 1.0;
    const double travel_dir_t = reversed ? (theta_t + kPi) : theta_t;
    bool close = (d0_mm <= close_radius_mm);

    double ref_pos = -d0_mm;
    double ref_vel = 0.0;
    double prev_dist = d0_mm;
    double measured_vel_filtered = 0.0;

    set_motion_progress(0.0, d0_mm / kMmPerIn);

    const unsigned int log_segment = TelemetryBeginSegment();
    timer clock;
    clock.reset();
    const double start_s = clock.time(sec);
    double last_s = start_s;

    while ((clock.time(sec) - start_s) < limit_s) {
        if (g_motion_cancel_req.load()) {
            stop_drive();
            return false;
        }

        const double dt = wait_tick(clock, last_s);
        if (!odom_is_running()) {
            odom_step_once(dt);
        }

        const Pose2 cur = get_pose();
        const double dx_t = tx_mm - cur.x;
        const double dy_t = ty_mm - cur.y;
        const double dist = std::hypot(dx_t, dy_t);

        if (!close && dist <= close_radius_mm) {
            close = true;
        }

        // Boomerang carrot point matched to repo's (+X fwd, +Y right, +θ CW) frame:
        //   forward:  carrot = target − d · lead · (cos(θ_t), sin(θ_t))
        //   reversed: carrot = target + d · lead · (cos(θ_t), sin(θ_t))
        const double carrot_x = close ? tx_mm : (tx_mm - dir_sign * dist * lead_val * std::cos(theta_t));
        const double carrot_y = close ? ty_mm : (ty_mm - dir_sign * dist * lead_val * std::sin(theta_t));
        const double dx_c = carrot_x - cur.x;
        const double dy_c = carrot_y - cur.y;
        const double dist_c = std::hypot(dx_c, dy_c);

        double desired_heading = theta_t;
        if (!close && dist_c > 1e-3) {
            const double angle_to_carrot = std::atan2(dy_c, dx_c);
            desired_heading = reversed ? (angle_to_carrot + kPi) : angle_to_carrot;
        }

        const double target_near = WrapToNear(desired_heading, cur.heading);
        const double theta_err = target_near - cur.heading;

        // Instantaneous arc curvature to carrot for lateral drift speed limiting
        double v_curv_cap = v_max_mm_s;
        if (!close && dist_c > 10.0) {
            const double travel_h = reversed ? (cur.heading + kPi) : cur.heading;
            const double y_local = -std::sin(travel_h) * dx_c + std::cos(travel_h) * dy_c;
            const double kappa = (2.0 * std::fabs(y_local)) / (dist_c * dist_c);
            if (kappa > 1e-6) {
                v_curv_cap = std::sqrt(tuning.lateral_accel_max_mm() / (kappa * std::max(0.5, drift_k)));
            }
        }
        const double v_eff_max = std::min(v_max_mm_s, v_curv_cap);

        const double signed_dist = close
                                       ? (dx_t * std::cos(travel_dir_t) + dy_t * std::sin(travel_dir_t))
                                       : dist;
        const double y_meas = -signed_dist;

        const double cos_err = std::cos(theta_err);
        const double align_scale = close ? 1.0 : std::max(0.0, cos_err);
        const double ref_rem = -ref_pos;
        const double v_brake = std::sqrt(2.0 * a_max_mm_s2 * std::fabs(ref_rem));
        const double v_des_mag = std::min(v_eff_max, v_brake) * align_scale;
        const double v_des = (ref_rem >= 0.0) ? v_des_mag : -v_des_mag;

        const double dv = ClampDouble(v_des - ref_vel, -a_max_mm_s2 * dt, a_max_mm_s2 * dt);
        double ref_acc = dv / dt;
        const double prev_ref_pos = ref_pos;
        ref_vel += dv;
        ref_pos += ref_vel * dt;

        // Prevent reference from crossing past 0.0 or running far ahead of physical pose
        if ((prev_ref_pos <= 0.0 && ref_pos >= 0.0) ||
            (prev_ref_pos >= 0.0 && ref_pos <= 0.0)) {
            ref_pos = 0.0;
            ref_vel = 0.0;
            ref_acc = 0.0;
        }
        ref_pos = ClampDouble(ref_pos, y_meas - 150.0, y_meas + 150.0);
        if ((signed_dist >= 0.0 && ref_pos > 0.0) ||
            (signed_dist <= 0.0 && ref_pos < 0.0)) {
            ref_pos = 0.0;
            ref_vel = 0.0;
            ref_acc = 0.0;
        }

        double u_lat = lat_ctrl.Update(dt, y_meas, ref_pos, ref_vel, ref_acc);
        const double u_turn = heading_ctrl.Update(dt, cur.heading, target_near, 0.0, 0.0);

        if (!lat_ctrl.valid() || !heading_ctrl.valid()) {
            show_failure("Auton Boomerang fault");
            return false;
        }

        if (!close) {
            u_lat *= std::max(0.0, cos_err);
        }

        const double v_limit = available_voltage();
        const double vel_v_cap = std::min(
            v_limit,
            tuning.max_voltage * ClampDouble(v_eff_max / std::max(1.0, tuning.v_max_mm_s()), 0.1, 1.0));
        u_lat = ClampDouble(u_lat, -vel_v_cap, vel_v_cap);

        const double u_long = reversed ? -u_lat : u_lat;
        const DriveVoltages out = MixAngularPriority(u_long, u_turn, v_limit);
        set_drive(out.left, out.right);

        const double applied_long = 0.5 * (out.left + out.right);
        const double applied_turn = 0.5 * (out.left - out.right);
        lat_ctrl.SetAppliedInput(reversed ? -applied_long : applied_long);
        heading_ctrl.SetAppliedInput(applied_turn);

        const double inst_vel = (prev_dist - dist) / dt;
        measured_vel_filtered = 0.7 * measured_vel_filtered + 0.3 * inst_vel;
        prev_dist = dist;

        set_motion_progress(std::max(0.0, (d0_mm - dist) / kMmPerIn), dist / kMmPerIn);

        const double final_heading_err = WrapToNear(cur.heading, theta_t) - theta_t;

        if (TelemetryActive()) {
            g_motion_sample = {
                log_segment, "boomerang", true, TelemetryTime(), "in",
                (d0_mm + ref_pos) / kMmPerIn, (d0_mm - dist) / kMmPerIn,
                ref_vel / kMmPerIn, lat_ctrl.velocity_estimate() / kMmPerIn,
                ref_acc / kMmPerIn, lat_ctrl.disturbance() / kMmPerIn,
                "in/s", "in/s^2", u_long, available_voltage(),
                out.left, out.right,
                target_near / kDegToRad, cur.heading / kDegToRad,
                carrot_x / kMmPerIn, carrot_y / kMmPerIn,
                cur.x / kMmPerIn, cur.y / kMmPerIn,
                0.0,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u
            };
            log_extended_telemetry(g_motion_sample, dt);
        }

        const MotionExitReason reason = exit_monitor.Update(
            dt, close,
            dist, dist, final_heading_err,
            lat_ctrl.velocity_estimate(), heading_ctrl.velocity_estimate(),
            applied_long, std::fabs(measured_vel_filtered));

        if (reason != MotionExitReason::None) {
            set_motion_progress(d0_mm / kMmPerIn, 0.0);
            return true;
        }
    }

    show_failure("Auton Boomerang timeout");
    return false;
}

bool follow_path_ramsete_impl(const BezierPath& path, bool reversed,
                              double max_vel_in_s, double timeout_s,
                              bool chain_exit)
{
    if (!path.valid()) {
        show_failure("Auton RAMSETE invalid");
        return false;
    }

    g_ramsete_path = path;
    const double batt_scale = BatteryHeadroomScale(available_voltage(), tuning.max_voltage);
    const double v_max_mm_s = ((std::isfinite(max_vel_in_s) && max_vel_in_s > 0.0)
                                   ? std::min(tuning.v_max_mm_s(), max_vel_in_s * kMmPerIn)
                                   : tuning.v_max_mm_s()) * batt_scale;

    // Build per-point curvature velocity profile unless caller already built a custom chained profile
    if (!g_ramsete_path.has_velocity_profile() || (std::isfinite(max_vel_in_s) && max_vel_in_s > 0.0)) {
        if (!g_ramsete_path.BuildVelocityProfile(v_max_mm_s,
                                                 tuning.a_max_mm_s2() * batt_scale,
                                                 tuning.lateral_accel_max_mm(),
                                                 tuning.track_width_mm(),
                                                 0.0, 0.0)) {
            show_failure("Auton RAMSETE profile err");
            return false;
        }
    }

    if (!odom_is_running()) {
        odom_step_once(0.010);
    }

    const RamseteController ramsete = RamseteController::FromTuning();
    const double duration = g_ramsete_path.profile_duration();
    const double limit_s = timeout_for(timeout_s, duration);
    const double path_len_in = g_ramsete_path.length() / kMmPerIn;

    MotionExitParams exit_params = MotionExitParams::FromTuning();
    exit_params.enable_stall_exit = true;
    MotionExitMonitor exit_monitor;
    exit_monitor.Reset(exit_params);

    set_motion_progress(0.0, path_len_in);

    const unsigned int log_segment = TelemetryBeginSegment();
    timer clock;
    clock.reset();
    const double start_s = clock.time(sec);
    double last_s = start_s;
    double elapsed = 0.0;
    double prev_s = 0.0;
    double vel_filtered = 0.0;

    const Point2 end_pt = g_ramsete_path.PointAt(g_ramsete_path.length());
    const double end_heading = g_ramsete_path.HeadingAt(g_ramsete_path.length()) + (reversed ? kPi : 0.0);

    while ((clock.time(sec) - start_s) < limit_s) {
        if (g_motion_cancel_req.load()) {
            stop_drive();
            return false;
        }

        const double dt = wait_tick(clock, last_s);
        if (!odom_is_running()) {
            odom_step_once(dt);
        }

        const Pose2 cur = get_pose();
        const bool profile_done = elapsed >= duration;
        const PathProfileState ref = profile_done
                                         ? PathProfileState{g_ramsete_path.length(), 0.0, 0.0, true}
                                         : g_ramsete_path.SampleProfileAtTime(elapsed);

        const Point2 ref_pt = g_ramsete_path.PointAt(ref.distance);
        const double ref_tangent = g_ramsete_path.HeadingAt(ref.distance);
        const double kappa = g_ramsete_path.CurvatureAt(ref.distance);

        const Pose2 desired = {
            ref_pt.x,
            ref_pt.y,
            reversed ? (ref_tangent + kPi) : ref_tangent
        };
        const double desired_v = reversed ? -ref.velocity : ref.velocity;
        const double desired_w = ref.velocity * kappa;

        const RamseteOutput cmd = ramsete.Calculate(
            cur, desired, desired_v, desired_w,
            tuning.track_width_mm(), tuning.v_max_mm_s(), available_voltage());

        set_drive(cmd.volts.left, cmd.volts.right);

        const double measured_s = MeasurePathDistance(g_ramsete_path, {cur.x, cur.y});
        const double inst_vel = (measured_s - prev_s) / dt;
        vel_filtered = 0.7 * vel_filtered + 0.3 * inst_vel;
        prev_s = measured_s;

        const double dist_to_end = std::hypot(end_pt.x - cur.x, end_pt.y - cur.y);
        const double heading_err = WrapToNear(cur.heading, end_heading) - end_heading;
        set_motion_progress(measured_s / kMmPerIn, std::max(0.0, (g_ramsete_path.length() - measured_s) / kMmPerIn));

        if (TelemetryActive()) {
            const Point2 closest = g_ramsete_path.PointAt(g_ramsete_path.ProjectDistance({cur.x, cur.y}));
            const double cross_track = -(cur.x - closest.x) * std::sin(ref_tangent) +
                                       (cur.y - closest.y) * std::cos(ref_tangent);
            g_motion_sample = {
                log_segment, "ramsete", true, TelemetryTime(), "in",
                ref.distance / kMmPerIn, measured_s / kMmPerIn,
                ref.velocity / kMmPerIn, vel_filtered / kMmPerIn,
                ref.acceleration / kMmPerIn, 0.0,
                "in/s", "in/s^2", 0.5 * (cmd.volts.left + cmd.volts.right),
                available_voltage(), cmd.volts.left, cmd.volts.right,
                desired.heading / kDegToRad, cur.heading / kDegToRad,
                ref_pt.x / kMmPerIn, ref_pt.y / kMmPerIn,
                cur.x / kMmPerIn, cur.y / kMmPerIn,
                cross_track / kMmPerIn,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0u
            };
            log_extended_telemetry(g_motion_sample, dt);
        }

        if (!profile_done) {
            elapsed += dt;
        } else if (chain_exit) {
            // Seamless handoff to the next chained waypoint segment
            return true;
        }

        const double applied_long = 0.5 * (cmd.volts.left + cmd.volts.right);
        const MotionExitReason reason = exit_monitor.Update(
            dt, profile_done,
            dist_to_end, dist_to_end, heading_err,
            vel_filtered, imu_rate_rad_s(),
            applied_long, std::fabs(vel_filtered));

        if (reason != MotionExitReason::None) {
            set_motion_progress(path_len_in, 0.0);
            return true;
        }
    }

    show_failure("Auton RAMSETE timeout");
    return false;
}

// ============================================================================
// Async Motion Worker Task
// ============================================================================

int async_motion_task_fn()
{
    AsyncMotionJob job;
    {
        ScopedMutex lock(g_async_mutex);
        job = g_async_job;
    }

    switch (job.type) {
        case AsyncMotionType::Drive:
            if (std::isfinite(job.a) && std::fabs(job.a) >= 1e-6) {
                follow_path_impl(job.a * kMmPerIn, 0.0, 0.0,
                                 job.b, job.c, job.d, job.e, job.f);
            }
            break;

        case AsyncMotionType::Turn:
            turn_by_impl(job.a * kDegToRad, job.b, job.c, job.d);
            break;

        case AsyncMotionType::BezierDrive:
            if (std::isfinite(job.a) && std::isfinite(job.b) && std::isfinite(job.c)) {
                follow_path_impl(job.a * kMmPerIn, job.b * kMmPerIn, job.c * kDegToRad,
                                 job.d, job.e, job.f, job.g, job.h,
                                 tuning.bdrive_a_max_mm_s2(), tuning.bdrive_a_dec_mm_s2());
            }
            break;

        case AsyncMotionType::MoveToPoint:
            move_to_point_impl(job.a, job.b, job.flag, job.e, job.f, job.g);
            break;

        case AsyncMotionType::MoveToPose:
            move_to_pose_impl(job.a, job.b, job.c, job.d, job.flag, job.e, job.f, job.g);
            break;

        case AsyncMotionType::None:
        default:
            break;
    }

    g_motion_running.store(false);
    g_async_task_active.store(false);
    g_async_task_exited.store(true);
    return 0;
}

void launch_async_job(const AsyncMotionJob& job, double initial_remaining_in)
{
    motion_cancel();
    {
        ScopedMutex lock(g_async_mutex);
        g_async_job = job;
    }
    set_motion_progress(0.0, initial_remaining_in);
    g_motion_cancel_req.store(false);
    g_motion_running.store(true);
    g_async_task_active.store(true);
    g_async_task_exited.store(false);
    g_async_task = vex::task(async_motion_task_fn);
}

void ensure_no_async_conflict()
{
    if (g_async_task_active.load()) {
        motion_cancel();
    }
    g_motion_cancel_req.store(false);
}

} // namespace

// ============================================================================
// Persistent Global Odometry & DSR / MCL Localization Public API
// ============================================================================

void odom_start_task()
{
    if (g_odom_running.load()) {
        return;
    }
    g_odom_stop_req.store(false);
    g_odom_task_exited.store(false);
    g_odom_running.store(true);
    g_odom_task = vex::task(odom_task_fn);
}

void odom_stop_task()
{
    if (!g_odom_running.load()) {
        return;
    }
    g_odom_stop_req.store(true);
    for (int i = 0; i < 25 && !g_odom_task_exited.load(); ++i) {
        vex::this_thread::sleep_for(10);
    }
    if (!g_odom_task_exited.load()) {
        g_odom_task.stop();
        g_odom_task_exited.store(true);
    }
    g_odom_running.store(false);
}

bool odom_is_running()
{
    return g_odom_running.load();
}

void set_pose(double x_in, double y_in, double heading_deg)
{
    if (!std::isfinite(x_in) || !std::isfinite(y_in) || !std::isfinite(heading_deg)) {
        return;
    }
    const OdometryMeasurement m = read_measurement();
    const Pose2 target = {x_in * kMmPerIn, y_in * kMmPerIn, heading_deg * kDegToRad};

    ScopedMutex lock(g_odom_mutex);
    g_odometry.Reset(m, m.inertial_heading - target.heading);
    g_odometry.SetPose(target);
    if (tuning.use_mcl) {
        g_mcl_localizer.Init(target);
        g_mcl_prev_odom = target;
    }
}

Pose2 get_pose()
{
    ScopedMutex lock(g_odom_mutex);
    return g_odometry.pose();
}

double get_pose_x_in()
{
    return get_pose().x / kMmPerIn;
}

double get_pose_y_in()
{
    return get_pose().y / kMmPerIn;
}

double get_pose_heading_deg()
{
    return get_pose().heading / kDegToRad;
}

void localization_configure_sensor(int idx, const DistanceSensorMount& mount)
{
    if (idx < 0 || idx >= kMaxDistanceSensors) {
        return;
    }
    ScopedMutex lock(g_odom_mutex);
    g_distance_mounts[idx] = mount;
    g_mcl_localizer.SetSensor(idx, mount);
}

bool localization_apply_distance_readings(const DistanceReading* readings, int count)
{
    if ((!tuning.use_distance_localization && !tuning.use_mcl) ||
        readings == nullptr || count <= 0) {
        return false;
    }

    const int n = std::min(count, kMaxDistanceSensors);
    ScopedMutex lock(g_odom_mutex);
    const Pose2 cur = g_odometry.pose();

    if (tuning.use_mcl) {
        if (!g_mcl_localizer.initialized()) {
            g_mcl_localizer.Init(cur);
            g_mcl_prev_odom = cur;
        } else {
            g_mcl_localizer.PredictFromPoseDelta(g_mcl_prev_odom, cur);
            g_mcl_prev_odom = cur;
        }
        g_mcl_localizer.AnchorHeading(cur.heading);

        if (g_mcl_localizer.UpdateSensors(readings, n)) {
            const MclEstimate est = g_mcl_localizer.Estimate();
            if (est.valid) {
                const Pose2 corrected = {est.pose.x, est.pose.y, cur.heading};
                g_odometry.SetPose(corrected);
                g_mcl_prev_odom = corrected;
                return true;
            }
        }
        return false;
    }

    int applied_count = 0;
    const Pose2 corrected = DistanceWallResetAll(
        cur, g_distance_mounts, readings, n, DefaultWallResetConfig(), &applied_count);
    if (applied_count > 0) {
        g_odometry.SetPose(corrected);
        return true;
    }
    return false;
}

// ============================================================================
// Blocking Autonomous Motion Public API
// ============================================================================

bool drive(double distance_in, double speed_pct, double timeout_s,
           double early_exit_in, double v_start_in_s, double v_end_in_s)
{
    if (!std::isfinite(distance_in)) {
        show_failure("Auton drive distance invalid");
        return false;
    }
    if (std::fabs(distance_in) < 1e-6) return true;
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return follow_path_impl(distance_in * kMmPerIn, 0.0, 0.0,
                            speed_pct, timeout_s,
                            early_exit_in, v_start_in_s, v_end_in_s);
}

bool turn(double angle_deg, double speed_pct, double timeout_s, double early_exit_deg)
{
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return turn_by_impl(angle_deg * kDegToRad, speed_pct, timeout_s, early_exit_deg);
}

bool turn_to(double heading_deg, double speed_pct, double timeout_s, double early_exit_deg)
{
    if (!odom_is_running()) {
        odom_step_once(0.010);
    }
    const double current_heading = get_pose_heading_deg();
    if (!std::isfinite(heading_deg) || !std::isfinite(current_heading)) {
        show_failure("Auton turn_to invalid");
        return false;
    }
    const double error_deg = std::remainder(heading_deg - current_heading, 360.0);
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return turn_by_impl(error_deg * kDegToRad, speed_pct, timeout_s, early_exit_deg);
}

bool bezier_drive(double forward_in, double right_in, double end_heading_deg,
                  double speed_pct, double timeout_s,
                  double early_exit_in, double v_start_in_s, double v_end_in_s)
{
    if (!std::isfinite(forward_in) || !std::isfinite(right_in) ||
        !std::isfinite(end_heading_deg)) {
        show_failure("Auton bezier input invalid");
        return false;
    }
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return follow_path_impl(forward_in * kMmPerIn, right_in * kMmPerIn,
                            end_heading_deg * kDegToRad,
                            speed_pct, timeout_s,
                            early_exit_in, v_start_in_s, v_end_in_s,
                            tuning.bdrive_a_max_mm_s2(), tuning.bdrive_a_dec_mm_s2());
}

void sdrive()
{
    stop_drive();
}

// ============================================================================
// Global Pose Motions, Boomerang, RAMSETE & Multi-Waypoint Public API
// ============================================================================

bool move_to_point(double x_in, double y_in, bool reversed,
                   double max_vel_in_s, double early_exit_in, double timeout_s)
{
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return move_to_point_impl(x_in, y_in, reversed, max_vel_in_s, early_exit_in, timeout_s);
}

bool move_to_pose(double x_in, double y_in, double target_heading_deg,
                  double lead, bool reversed,
                  double max_vel_in_s, double early_exit_in, double timeout_s)
{
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return move_to_pose_impl(x_in, y_in, target_heading_deg, lead, reversed,
                             max_vel_in_s, early_exit_in, timeout_s);
}

bool follow_path_ramsete(const BezierPath& path, bool reversed,
                         double max_vel_in_s, double timeout_s)
{
    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;
    return follow_path_ramsete_impl(path, reversed, max_vel_in_s, timeout_s, false);
}

bool follow_waypoints(const std::vector<Waypoint2>& waypoints, bool reversed, double max_vel_in_s)
{
    if (waypoints.size() < 2) {
        return false;
    }

    std::vector<BezierPath> segments = BuildMultiWaypointPath(
        waypoints, 0.5, tuning.min_turn_radius_mm());
    if (segments.empty()) {
        show_failure("Auton waypoints invalid");
        return false;
    }

    const double batt_scale = BatteryHeadroomScale(available_voltage(), tuning.max_voltage);
    const double base_vmax = ((std::isfinite(max_vel_in_s) && max_vel_in_s > 0.0)
                                  ? std::min(tuning.v_max_mm_s(), max_vel_in_s * kMmPerIn)
                                  : tuning.v_max_mm_s()) * batt_scale;

    // Compute smooth junction velocities between consecutive segments
    const std::size_t n_seg = segments.size();
    std::vector<double> junction_v(n_seg + 1, 0.0);
    for (std::size_t i = 1; i < n_seg; ++i) {
        const double k_prev = std::fabs(segments[i - 1].CurvatureAt(segments[i - 1].length()));
        const double k_next = std::fabs(segments[i].CurvatureAt(0.0));
        const double k_max = std::max(k_prev, k_next);
        double v_j = base_vmax;
        if (k_max > 1e-6) {
            const double v_lat = std::sqrt(tuning.lateral_accel_max_mm() / k_max);
            const double v_wheel = base_vmax / (1.0 + 0.5 * tuning.track_width_mm() * k_max);
            v_j = std::min(v_j, std::min(v_lat, v_wheel));
        }
        junction_v[i] = std::max(0.0, v_j);
    }

    ensure_no_async_conflict();
    ScopedBlockingMotionGuard guard;

    for (std::size_t i = 0; i < n_seg; ++i) {
        if (g_motion_cancel_req.load()) {
            stop_drive();
            return false;
        }
        if (!segments[i].BuildVelocityProfile(base_vmax,
                                              tuning.a_max_mm_s2() * batt_scale,
                                              tuning.lateral_accel_max_mm(),
                                              tuning.track_width_mm(),
                                              junction_v[i],
                                              junction_v[i + 1])) {
            show_failure("Auton spline profile err");
            return false;
        }
        const bool chain_next = (i + 1 < n_seg);
        if (!follow_path_ramsete_impl(segments[i], reversed, -1.0, -1.0, chain_next)) {
            return false;
        }
    }

    return true;
}

bool follow_jerry_path(const char* jerry_text, bool reversed, double max_vel_in_s)
{
    if (jerry_text == nullptr) {
        return false;
    }
    const std::vector<Waypoint2> wps = ParseJerryPath(std::string(jerry_text), kMmPerIn);
    if (wps.size() < 2) {
        return false;
    }
    return follow_waypoints(wps, reversed, max_vel_in_s);
}

// ============================================================================
// Async Motion Runner & waitUntil Public API
// ============================================================================

void drive_async(double distance_in, double speed_pct, double timeout_s,
                 double early_exit_in, double v_start_in_s, double v_end_in_s)
{
    AsyncMotionJob job;
    job.type = AsyncMotionType::Drive;
    job.a = distance_in;
    job.b = speed_pct;
    job.c = timeout_s;
    job.d = early_exit_in;
    job.e = v_start_in_s;
    job.f = v_end_in_s;
    const double init_rem = std::isfinite(distance_in) ? std::fabs(distance_in) : 0.0;
    launch_async_job(job, init_rem);
}

void turn_async(double angle_deg, double speed_pct, double timeout_s, double early_exit_deg)
{
    AsyncMotionJob job;
    job.type = AsyncMotionType::Turn;
    job.a = angle_deg;
    job.b = speed_pct;
    job.c = timeout_s;
    job.d = early_exit_deg;
    const double init_rem = std::isfinite(angle_deg) ? std::fabs(angle_deg) : 0.0;
    launch_async_job(job, init_rem);
}

void bezier_drive_async(double forward_in, double right_in, double end_heading_deg,
                        double speed_pct, double timeout_s,
                        double early_exit_in, double v_start_in_s, double v_end_in_s)
{
    AsyncMotionJob job;
    job.type = AsyncMotionType::BezierDrive;
    job.a = forward_in;
    job.b = right_in;
    job.c = end_heading_deg;
    job.d = speed_pct;
    job.e = timeout_s;
    job.f = early_exit_in;
    job.g = v_start_in_s;
    job.h = v_end_in_s;
    const double init_rem = (std::isfinite(forward_in) && std::isfinite(right_in))
                                ? std::hypot(forward_in, right_in)
                                : 0.0;
    launch_async_job(job, init_rem);
}

void move_to_point_async(double x_in, double y_in, bool reversed,
                         double max_vel_in_s, double early_exit_in, double timeout_s)
{
    const Pose2 cur = get_pose();
    const double init_rem = (std::isfinite(x_in) && std::isfinite(y_in))
                                ? std::hypot(x_in - cur.x / kMmPerIn, y_in - cur.y / kMmPerIn)
                                : 0.0;
    AsyncMotionJob job;
    job.type = AsyncMotionType::MoveToPoint;
    job.a = x_in;
    job.b = y_in;
    job.flag = reversed;
    job.e = max_vel_in_s;
    job.f = early_exit_in;
    job.g = timeout_s;
    launch_async_job(job, init_rem);
}

void move_to_pose_async(double x_in, double y_in, double target_heading_deg,
                        double lead, bool reversed,
                        double max_vel_in_s, double early_exit_in, double timeout_s)
{
    const Pose2 cur = get_pose();
    const double init_rem = (std::isfinite(x_in) && std::isfinite(y_in))
                                ? std::hypot(x_in - cur.x / kMmPerIn, y_in - cur.y / kMmPerIn)
                                : 0.0;
    AsyncMotionJob job;
    job.type = AsyncMotionType::MoveToPose;
    job.a = x_in;
    job.b = y_in;
    job.c = target_heading_deg;
    job.d = lead;
    job.flag = reversed;
    job.e = max_vel_in_s;
    job.f = early_exit_in;
    job.g = timeout_s;
    launch_async_job(job, init_rem);
}

bool motion_is_running()
{
    return g_motion_running.load();
}

double motion_traveled_in()
{
    ScopedMutex lock(g_progress_mutex);
    return g_motion_traveled_in;
}

double motion_remaining_in()
{
    ScopedMutex lock(g_progress_mutex);
    return g_motion_remaining_in;
}

void wait_until_distance(double dist_in)
{
    if (!std::isfinite(dist_in)) {
        return;
    }
    while (motion_is_running() &&
           !g_motion_cancel_req.load() &&
           motion_traveled_in() < dist_in) {
        wait(10, msec);
    }
}

void wait_until_remaining(double rem_in)
{
    if (!std::isfinite(rem_in)) {
        return;
    }
    while (motion_is_running() &&
           !g_motion_cancel_req.load() &&
           motion_remaining_in() > rem_in) {
        wait(10, msec);
    }
}

void wait_until_done()
{
    while (motion_is_running()) {
        wait(10, msec);
    }
}

void motion_cancel()
{
    g_motion_cancel_req.store(true);
    if (g_async_task_active.load()) {
        for (int i = 0; i < 40 && !g_async_task_exited.load(); ++i) {
            vex::this_thread::sleep_for(5);
        }
        if (!g_async_task_exited.load()) {
            g_async_task.stop();
            g_async_task_exited.store(true);
        }
        g_async_task_active.store(false);
    }
    g_motion_running.store(false);
    chassis.Stop(coast);
}
