#ifndef MOTION_H
#define MOTION_H

// ============================================================================
// Autonomous Motion Engine, Persistent Global Odometry & Async Motion Runner
// ============================================================================
// Integrates:
//   - Pure-C++11 DriveController, MotionExitMonitor & RamseteController
//     (from drive_controller.h)
//   - Persistent 10 ms mutex-guarded global odometry task (odom_start_task /
//     odom_stop_task / set_pose / get_pose)
//   - Optional Distance-Sensor Wall Reset (DSR) & Monte Carlo Localization (MCL)
//   - Blocking & async autonomous motion primitives with chaining/exit params:
//       drive, turn, turn_to, bezier_drive (bdrive / curve_drive), sdrive
//       move_to_point, move_to_pose (Boomerang), follow_path_ramsete,
//       follow_waypoints, follow_jerry_path
//   - Async motion runner + waitUntil triggers (wait_until_distance,
//     wait_until_remaining, wait_until_done, motion_cancel)
// ============================================================================

#include "bezier.h"
#include "drive_controller.h"
#include "ladrc2.h"
#include "localization.h"
#include "odometry.h"
#include "quintic.h"
#include <vector>

// ============================================================================
// Persistent Global Odometry & Optional DSR/MCL Localization API
// ============================================================================

// Starts/stops the continuous 10 ms mutex-guarded global odometry task
void odom_start_task();
void odom_stop_task();
bool odom_is_running();

// Sets the robot's global field pose (inches, degrees) mutex-safely and syncs
// encoder/IMU baselines (and MCL cloud if enabled) without jump transients.
void set_pose(double x_in, double y_in, double heading_deg);

// Thread-safe global pose getters (Pose2 is mm/rad; scalar helpers are in/°)
Pose2 get_pose();
double get_pose_x_in();
double get_pose_y_in();
double get_pose_heading_deg();

// Configures a distance sensor mount (slot 0..kMaxDistanceSensors-1) for DSR/MCL
void localization_configure_sensor(int idx, const DistanceSensorMount& mount);

// Applies distance sensor readings via DSR or MCL (controlled by tuning flags)
// and updates global odometry mutex-safely. Safe no-op returning false if disabled.
bool localization_apply_distance_readings(const DistanceReading* readings, int count);

// ============================================================================
// Blocking Autonomous Motion API (Inches & Degrees)
// ============================================================================

// Straight-line drive with optional chaining/exit parameters
bool drive(double distance_in,
           double speed_pct = 100.0,
           double timeout_s = 0.0,
           double early_exit_in = 0.0,
           double v_start_in_s = 0.0,
           double v_end_in_s = 0.0);

// Relative turn in place (+90 = turn right/CW 90°, -90 = turn left/CCW 90°)
bool turn(double angle_deg,
          double speed_pct = 100.0,
          double timeout_s = 0.0,
          double early_exit_deg = 0.0);

// Absolute turn in place to a field heading (degrees, CW-positive)
bool turn_to(double heading_deg,
             double speed_pct = 100.0,
             double timeout_s = 0.0,
             double early_exit_deg = 0.0);

// Curved Bezier drive: forward displacement (in), right displacement (in),
// relative end heading (°), plus optional chaining/exit parameters
bool bezier_drive(double forward_in,
                  double right_in,
                  double end_heading_deg,
                  double speed_pct = 100.0,
                  double timeout_s = 0.0,
                  double early_exit_in = 0.0,
                  double v_start_in_s = 0.0,
                  double v_end_in_s = 0.0);

// Short convenience alias for bezier_drive
inline bool bdrive(double forward_in,
                   double right_in,
                   double end_heading_deg,
                   double speed_pct = 100.0,
                   double timeout_s = 0.0,
                   double early_exit_in = 0.0,
                   double v_start_in_s = 0.0,
                   double v_end_in_s = 0.0)
{
    return bezier_drive(forward_in, right_in, end_heading_deg,
                        speed_pct, timeout_s, early_exit_in,
                        v_start_in_s, v_end_in_s);
}

// Convenience alias for bezier_drive
inline bool curve_drive(double forward_in,
                        double lateral_in,
                        double end_heading_deg,
                        double speed_pct = 100.0,
                        double timeout_s = 0.0,
                        double early_exit_in = 0.0,
                        double v_start_in_s = 0.0,
                        double v_end_in_s = 0.0)
{
    return bezier_drive(forward_in, lateral_in, end_heading_deg,
                        speed_pct, timeout_s, early_exit_in,
                        v_start_in_s, v_end_in_s);
}

// Actively stops and holds all 4 drivetrain motors using motor brake mode
void sdrive();

// ============================================================================
// Global Pose Motions, Boomerang, RAMSETE & path.jerryio Multi-Waypoint API
// ============================================================================

// Global pose closed-loop drive to (x_in, y_in) with cosine scaling,
// angular-priority desaturation, dual-tier settle, early exit & stall exit
bool move_to_point(double x_in,
                   double y_in,
                   bool reversed = false,
                   double max_vel_in_s = -1.0,
                   double early_exit_in = 0.0,
                   double timeout_s = -1.0);

// Boomerang carrot-point controller to global pose (x_in, y_in, target_heading_deg)
// with curvature/drift speed cap, angular-priority desaturation & dual-tier settle
bool move_to_pose(double x_in,
                  double y_in,
                  double target_heading_deg,
                  double lead = -1.0,
                  bool reversed = false,
                  double max_vel_in_s = -1.0,
                  double early_exit_in = 0.0,
                  double timeout_s = -1.0);

// Tracks a global-frame BezierPath using RamseteController + per-point curvature profile
bool follow_path_ramsete(const BezierPath& path,
                         bool reversed = false,
                         double max_vel_in_s = -1.0,
                         double timeout_s = -1.0);

// Builds a C¹ multi-waypoint cubic Bezier spline and follows it with RAMSETE
bool follow_waypoints(const std::vector<Waypoint2>& waypoints,
                      bool reversed = false,
                      double max_vel_in_s = -1.0);

// Parses path.jerryio / CSV waypoint text (inches) and follows it with RAMSETE
bool follow_jerry_path(const char* jerry_text,
                       bool reversed = false,
                       double max_vel_in_s = -1.0);

// ============================================================================
// Async Motion Runner & waitUntil Trigger API
// ============================================================================

void drive_async(double distance_in,
                 double speed_pct = 100.0,
                 double timeout_s = 0.0,
                 double early_exit_in = 0.0,
                 double v_start_in_s = 0.0,
                 double v_end_in_s = 0.0);

void turn_async(double angle_deg,
                double speed_pct = 100.0,
                double timeout_s = 0.0,
                double early_exit_deg = 0.0);

void bezier_drive_async(double forward_in,
                        double right_in,
                        double end_heading_deg,
                        double speed_pct = 100.0,
                        double timeout_s = 0.0,
                        double early_exit_in = 0.0,
                        double v_start_in_s = 0.0,
                        double v_end_in_s = 0.0);

void move_to_point_async(double x_in,
                         double y_in,
                         bool reversed = false,
                         double max_vel_in_s = -1.0,
                         double early_exit_in = 0.0,
                         double timeout_s = -1.0);

void move_to_pose_async(double x_in,
                        double y_in,
                        double target_heading_deg,
                        double lead = -1.0,
                        bool reversed = false,
                        double max_vel_in_s = -1.0,
                        double early_exit_in = 0.0,
                        double timeout_s = -1.0);

bool motion_is_running();
double motion_traveled_in();
double motion_remaining_in();
void wait_until_distance(double dist_in);
void wait_until_remaining(double rem_in);
void wait_until_done();
void motion_cancel();

#endif // MOTION_H
