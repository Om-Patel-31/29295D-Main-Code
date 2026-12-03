# Autonomous Motion & Subsystem Functions

All autonomous drivetrain, odometry, and async motion functions are declared in [`include/motion.h`](../include/motion.h). Manipulator commands are declared in [`include/subsystems.h`](../include/subsystems.h), and competition routine entry points live in [`include/autons.h`](../include/autons.h) / [`src/autons.cpp`](../src/autons.cpp).

## Conventions & Units

- **Units:** Inches for distance/position, degrees for angles, seconds for timeouts, and `in/s` for linear velocities.
- **Coordinate frame:** `+X` is forward, `+Y` is right, and `+heading` is clockwise (CW).
- **Timeouts:** Passing `timeout_s <= 0.0` uses the automatic safety timeout (`planned_duration + tuning.motion_timeout_margin_s`).
- **Return values:** Blocking drivetrain motion commands return `true` when settled or exited early, and `false` on invalid input, controller fault, cancellation, or timeout.

---

## Straight & Turn Motions (Blocking)

### `drive`

```cpp
bool drive(double distance_in,
           double speed_pct = 100.0,
           double timeout_s = 0.0,
           double early_exit_in = 0.0,
           double v_start_in_s = 0.0,
           double v_end_in_s = 0.0);
```

Drives straight for a given distance using the curvature-limited profile and dual-LADRC controller.

- `distance_in`: Distance to drive in inches (`> 0` forward, `< 0` reverse).
- `speed_pct` *(optional)*: Max speed percentage (`1` to `100`, default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (`0.0` = automatic timeout, default `0.0`).
- `early_exit_in` *(optional)*: Exit early when remaining distance is `<= early_exit_in` inches for fast motion chaining (`0.0` = wait for full settle, default `0.0`).
- `v_start_in_s` *(optional)*: Entry chaining velocity in `in/s` (default `0.0`).
- `v_end_in_s` *(optional)*: Exit chaining velocity in `in/s` (default `0.0`).

**Example:**

```cpp
drive(24.0);
drive(15.0, 60.0);
drive(5.0, 100.0, 0.0, 0.75);  // Fast early-exit chaining (used in RS())
drive(-12.0, 50.0, 3.0);
```

---

### `turn`

```cpp
bool turn(double angle_deg,
          double speed_pct = 100.0,
          double timeout_s = 0.0,
          double early_exit_deg = 0.0);
```

Turns in place by a relative angle.

- `angle_deg`: Relative angle in degrees (`+90.0` = right/CW, `-90.0` = left/CCW).
- `speed_pct` *(optional)*: Max speed percentage (default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (`0.0` = automatic timeout, default `0.0`).
- `early_exit_deg` *(optional)*: Exit early when remaining heading error is `<= early_exit_deg` degrees (default `0.0`).

**Example:**

```cpp
turn(90.0);
turn(-90.0, 50.0);
turn(45.0, 100.0, 0.0, 2.0);
```

---

### `turn_to`

```cpp
bool turn_to(double heading_deg,
             double speed_pct = 100.0,
             double timeout_s = 0.0,
             double early_exit_deg = 0.0);
```

Turns in place along the shortest wrapped path to an absolute field heading.

- `heading_deg`: Target field heading in degrees (CW-positive).
- `speed_pct` *(optional)*: Max speed percentage (default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (`0.0` = automatic timeout, default `0.0`).
- `early_exit_deg` *(optional)*: Exit early when remaining heading error is `<= early_exit_deg` degrees (default `0.0`).

**Example:**

```cpp
turn_to(180.0);
turn_to(45.0, 60.0);
```

---

## Curved Motions (Blocking)

### `bezier_drive` / `bdrive` / `curve_drive`

```cpp
bool bezier_drive(double forward_in,
                  double right_in,
                  double end_heading_deg,
                  double speed_pct = 100.0,
                  double timeout_s = 0.0,
                  double early_exit_in = 0.0,
                  double v_start_in_s = 0.0,
                  double v_end_in_s = 0.0);

inline bool bdrive(double forward_in,
                   double right_in,
                   double end_heading_deg,
                   double speed_pct = 100.0,
                   double timeout_s = 0.0,
                   double early_exit_in = 0.0,
                   double v_start_in_s = 0.0,
                   double v_end_in_s = 0.0);

inline bool curve_drive(double forward_in,
                        double lateral_in,
                        double end_heading_deg,
                        double speed_pct = 100.0,
                        double timeout_s = 0.0,
                        double early_exit_in = 0.0,
                        double v_start_in_s = 0.0,
                        double v_end_in_s = 0.0);
```

Executes a curved cubic Bezier drive to a relative target pose. (`bdrive` and `curve_drive` are inline aliases for `bezier_drive`.)

- `forward_in`: Forward displacement in inches (`< 0` drives in reverse).
- `right_in` / `lateral_in`: Lateral (rightward) displacement in inches.
- `end_heading_deg`: Relative ending heading in degrees (CW-positive).
- `speed_pct` *(optional)*: Max speed percentage (default `100.0`).
- `timeout_s` *(optional)*: Timeout in seconds (`0.0` = automatic timeout, default `0.0`).
- `early_exit_in` *(optional)*: Early-exit remaining distance in inches (default `0.0`).
- `v_start_in_s` *(optional)*: Entry chaining velocity in `in/s` (default `0.0`).
- `v_end_in_s` *(optional)*: Exit chaining velocity in `in/s` (default `0.0`).

Curved drives automatically apply `max_lateral_accel`, `bdrive_accel_scale`, `bdrive_decel_scale`, and damped curved longitudinal LADRC gains from [`src/tuning.cpp`](../src/tuning.cpp).

**Example:**

```cpp
bdrive(16.5, 17.5, 90.0);
curve_drive(24.0, 12.0, 45.0, 60.0);
```

---

## Drivetrain Stop

### `sdrive`

```cpp
void sdrive();
```

Actively stops and holds all 4 drivetrain motors using motor brake mode.

**Example:**

```cpp
sdrive();
```

---

## Global Pose, Boomerang & RAMSETE Path Motions (Blocking)

### `move_to_point`

```cpp
bool move_to_point(double x_in,
                   double y_in,
                   bool reversed = false,
                   double max_vel_in_s = -1.0,
                   double early_exit_in = 0.0,
                   double timeout_s = -1.0);
```

Drives closed-loop to global field point `(x_in, y_in)` with cosine scaling, angular-priority desaturation, dual-tier settle, early exit, and stall exit.

- `x_in`, `y_in`: Target field coordinates in inches.
- `reversed` *(optional)*: Drive backwards toward the point (default `false`).
- `max_vel_in_s` *(optional)*: Linear velocity cap in `in/s` (`<= 0` uses `tuning.drive_max_speed`, default `-1.0`).
- `early_exit_in` *(optional)*: Early-exit radius in inches (default `0.0`).
- `timeout_s` *(optional)*: Timeout in seconds (`<= 0` uses automatic timeout, default `-1.0`).

---

### `move_to_pose`

```cpp
bool move_to_pose(double x_in,
                  double y_in,
                  double target_heading_deg,
                  double lead = -1.0,
                  bool reversed = false,
                  double max_vel_in_s = -1.0,
                  double early_exit_in = 0.0,
                  double timeout_s = -1.0);
```

Boomerang carrot-point controller driving to global pose `(x_in, y_in, target_heading_deg)` with curvature/drift speed limiting and angular-priority desaturation.

- `lead` *(optional)*: Carrot lead factor in `[0.0, 0.95]` (`< 0` uses `tuning.boomerang_lead`, default `-1.0`).
- Other parameters match `move_to_point`.

---

### `follow_path_ramsete` / `follow_waypoints` / `follow_jerry_path`

```cpp
bool follow_path_ramsete(const BezierPath& path,
                         bool reversed = false,
                         double max_vel_in_s = -1.0,
                         double timeout_s = -1.0);

bool follow_waypoints(const std::vector<Waypoint2>& waypoints,
                      bool reversed = false,
                      double max_vel_in_s = -1.0);

bool follow_jerry_path(const char* jerry_text,
                       bool reversed = false,
                       double max_vel_in_s = -1.0);
```

Tracks global curved paths using `RamseteController` and per-point curvature velocity profiling:

- `follow_path_ramsete`: Follows a pre-built `BezierPath`.
- `follow_waypoints`: Builds a $C^1$ multi-waypoint cubic Bezier spline from `waypoints` (`mm` / `rad`) with smooth junction speeds and follows it with RAMSETE.
- `follow_jerry_path`: Parses `path.jerryio` / CSV waypoint text (`x,y[,speed]` in inches) and follows it with `follow_waypoints`.

---

## Async Motions & `waitUntil` Triggers

All async motions run on a background `vex::task` so subsystems (lift, chainbar, clamp) can trigger mid-motion. Starting a new motion automatically cancels any previous async motion.

### Async Launch Functions

```cpp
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
```

### Progress, Triggers & Cancellation

```cpp
bool motion_is_running();
double motion_traveled_in();
double motion_remaining_in();
void wait_until_distance(double dist_in);
void wait_until_remaining(double rem_in);
void wait_until_done();
void motion_cancel();
```

**Example:**

```cpp
drive_async(24.0);
wait_until_distance(12.0);
lift_to(LiftPreset::Mid);
wait_until_remaining(2.0);
clamp_open();
wait_until_done();
```

---

## Odometry & Localization

```cpp
void odom_start_task();
void odom_stop_task();
bool odom_is_running();

void set_pose(double x_in, double y_in, double heading_deg);
Pose2 get_pose();
double get_pose_x_in();
double get_pose_y_in();
double get_pose_heading_deg();

void localization_configure_sensor(int idx, const DistanceSensorMount& mount);
bool localization_apply_distance_readings(const DistanceReading* readings, int count);
```

- `odom_start_task` / `odom_stop_task` / `odom_is_running`: Manages the persistent 10 ms mutex-guarded global odometry task.
- `set_pose` / `get_pose*`: Thread-safe pose setter (`in`, `deg`) and getters (`Pose2` is `mm`/`rad`; scalar helpers return `in`/`deg`).
- `localization_configure_sensor` / `localization_apply_distance_readings`: Optional distance-sensor wall reset (DSR) or Monte Carlo Localization (MCL) gated by `tuning.use_distance_localization` and `tuning.use_mcl`.

---

## Subsystems / Manipulator Auton Commands

Declared in [`include/subsystems.h`](../include/subsystems.h) (executed by the 10 ms background subsystem manager when enabled).

### Pneumatic Clamp

```cpp
void clamp_close();
void clamp_open();
void clamp_toggle();
void clamp_set(bool closed);
bool clamp_is_closed();
```

### Cascade Lift

```cpp
bool lift_to(LiftPreset preset);   // LiftPreset::Stow, Low, Mid, High
bool lift_to_stage(int stage);     // 0..3
bool lift_to_deg(double deg);
void lift_stop_hold();
bool lift_is_settled();
double lift_position_deg();
double lift_target_deg();
void subsystems_zero_lift();
```

### Chainbar

```cpp
bool chainbar_to(ChainbarPreset preset); // ChainbarPreset::Stow, Carry, Score, Extended
bool chainbar_to_deg(double deg);
void chainbar_stop_hold();
bool chainbar_is_settled();
double chainbar_position_deg();
double chainbar_target_deg();
void subsystems_zero_chainbar();
```

---

## Autonomous Routines & Setup Helpers

Declared in [`include/autons.h`](../include/autons.h) and implemented in [`src/autons.cpp`](../src/autons.cpp):

- `RS()` — Right-side match autonomous routine (`AutonSelection::RightSide`).
- `LS()` — Left-side match autonomous routine (`AutonSelection::LeftSide`).
- `Skills()` — Programming Skills autonomous routine (`AutonSelection::Skills`).
- `reset_odometry_and_sensors()` — Resets drive motor encoders, IMU heading (when calibrated), and global pose to `(0, 0, 0)`.
- `reset_robot_state()` — Calls `reset_odometry_and_sensors()`, zeroes lift and chainbar, and closes the clamp.
- `run_selected_auton()` — Waits for IMU calibration (with timeout), checks `g_selected_auton`, resets state, enables subsystems, runs `RS()`, `LS()`, or `Skills()`, cancels/brakes drivetrain, and manages optional telemetry.
