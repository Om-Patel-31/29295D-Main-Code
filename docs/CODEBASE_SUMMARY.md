# Codebase Summary

- **Robot runtime:** VEX competition entry point, pre-auton IMU setup, driver control, lift/claw control, and autonomous selection.
- **Drivetrain:** Shared voltage output layer for four motors, joystick shaping, saturation, braking, and motor checks.
- **Autonomous motion:** LADRC/ESO feedback, quintic motion profiles, cubic Bézier paths, odometry, turning, timeouts, and fault handling.
- **Sensors:** Drive encoders, one vertical/parallel tracking wheel, optional horizontal tracking wheel, and IMU.
- **Tooling:** SD telemetry exports research CSV files; Python tools analyze runs and estimate LADRC plant gains.
- **Testing:** Host-side C++ tests cover controller math, profiles, Bézier geometry, saturation, odometry, and heading wrapping.

# Improvements

## High priority

- **Repair the test build — High**
  - `tests/Makefile` now references current profile, odometry, EKF, and tuning sources.
  - Add a CI command that builds tests and the VEX project when the VEX toolchain is available.

- **Make hardware configuration single-source — High**
  - Port and motor-reversal values exist in `tuning.cpp`, but hardware construction is hardcoded separately in `robot.cpp`.
  - Use one validated hardware configuration to prevent silent mismatches.
  - Remove global initialization dependence on `tuning` where possible.

- **Add physical calibration workflows — High**
  - Calibrate drive-wheel scale, vertical tracking-wheel scale, tracking-wheel direction, IMU sign, and controller plant gains.
  - Store calibration metadata with telemetry runs.
  - Require a successful sensor/motor health check before autonomous.

- **Use independent accuracy measurements — High**
  - Current telemetry compares controller references against odometry, not ground truth.
  - Add repeatable field-marked tests or an external measurement method for real distance/heading accuracy.

## Medium priority

- **Research telemetry — Mid**
  - Autonomous starts and ends uniquely named SD-card runs.
  - CSV rows include controller state, sensors, drive encoders, and all motor speed/current/temperature values.

- **Field-mirror autonomous compiler — Mid**
  - `mirror_sequence()` generates the opposite-side sequence by transforming turn signs without duplicating steps.

- **Improve single-wheel odometry — Mid**
  - The vertical wheel measures forward motion well, but cannot measure lateral slip.
  - Keep horizontal-wheel logic disabled unless hardware exists; reduce reliance on Bézier cross-track correction when lateral state is unobserved.

- **Remove unused runtime state — Mid**
  - Review unused or incomplete items such as `s_mode_locked`, `dADRC`, `track_width_in`, and lift-control integration paths.
  - Either connect them to behavior or remove them to reduce confusion.

- **Centralize autonomous sequences — Mid**
  - Store motions as data or reusable sequence helpers instead of repeating `drive`/`turn` chains.
  - Add explicit action and failure handling for lift, claw, and waits.

## Low priority

- **Documentation cleanup — Low**
  - Keep `STATUS.md`, `TUNING.md`, and actual source names synchronized.

- **Style and maintainability — Low**
  - Reduce repetitive comments, standardize naming, and use one formatting convention.
  - Add short API documentation only where units or sign conventions are non-obvious.

# Famous Pre-Built Algorithms Associated With These Changes

- **Closed-loop driving:** PID, feedforward plus PID, LADRC/ESO, gain scheduling.
- **Heading control:** PID heading hold, profiled PID, IMU gyro feedback.
- **Path following:** Pure Pursuit, Stanley controller, Ramsete controller, nonlinear feedback control.
- **Localization:** Wheel odometry, complementary filter, Kalman filter, Extended Kalman Filter (EKF).
- **Trajectory generation:** Trapezoidal velocity profile, S-curve/minimum-jerk profile, time-optimal motion profiles.
- **Path planning:** A*, Dijkstra, RRT/RRT*, cubic Bézier splines, clothoids.
- **Testing/calibration:** System identification from step response, Monte Carlo tolerance testing, hardware-in-the-loop testing.

# Custom Algorithms That Could Be Built

- **Calibration wizard**
  - Run measured-distance and measured-turn routines, calculate scale/sign corrections, and write a calibration report.

- **Dual-source forward estimator**
  - Blend vertical tracking-wheel distance with averaged drive encoders using confidence checks to detect slip or sensor failure.

- **IMU/encoder complementary pose filter**
  - Use the IMU for short-term heading and encoders/tracking wheel for displacement, with reset and fault detection.

- **Slip-aware motion controller**
  - Detect disagreement between tracking wheel, drive encoders, and IMU; lower speed or switch estimator confidence when slip occurs.

- **Adaptive autonomous sequencer**
  - Represent each move as `{type, target, speed, timeout, action}` and execute it with retries, safe stops, and failure codes.

- **Field-mirror path compiler**
  - Generate left/right routines from one path while preserving coordinate-frame, heading, reverse, and action semantics.

- **Automated tuning harness**
  - Run safe step tests, estimate `b0`, sweep bandwidth/observer settings, reject unstable candidates, and save the best verified configuration.
