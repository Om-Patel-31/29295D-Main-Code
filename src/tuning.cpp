#include "tuning.h" // Include header containing the RobotTuning class declaration

// ============================================================================
// ALL ROBOT TUNING VARIABLES - DECLARATION & INITIALIZATION
// ============================================================================
// ALL TUNING VALUES FOR THE ENTIRE ROBOT ARE CONSOLIDATED RIGHT HERE AT THE TOP.
// Simply edit the values below to adjust any aspect of the robot's performance!
// Units used: Inches, Degrees, Seconds, Volts, Amps, RPM, and Percent.
// ============================================================================

RobotTuning tuning = {
    // ---- 1. Drivetrain Geometry & Odometry Calibration (Inches) ----
    3.25,                           // wheel_diameter_in: Driven wheel diameter in inches
    0.75,                           // drive_gear_ratio: Wheel revs per motor shaft rev (e.g., 36T:48T = 0.75)
    12.0,                           // track_width_in: Center-to-center distance between left and right wheels
    2.0,                            // tracking_wheel_diameter_in: Unused while use_parallel_tracking_wheel=false
    false,                          // use_parallel_tracking_wheel: False = use 4x 6:1 drive encoders + IMU
    false,                          // parallel_tracking_reversed: Unused while tracking wheel not installed
    1.0,                            // imu_scale_factor: Empirical IMU rotation multiplier (calibrate over 5-10 turns)
    0.0,                            // parallel_tracking_offset_in: Unused while tracking wheel not installed

    // ---- 2. Driver Control Gains, Anti-Tip Slew & Ergonomics ----
    0.12,                           // driver_accel_gain: Maps Axis 3 (−100..+100%) to ±12.0 V without early clipping
    0.11,                           // driver_turn_gain: Maps Axis 1 (−100..+100%) to ±11.0 V without early clipping
    48.0,                           // driver_slew_v_per_s: Voltage slew rate cap when lift is lowered (V/s)
    0.45,                           // driver_slew_raised_scale: Slew rate multiplier when lift is raised (anti-tip)
    0.50,                           // driver_speed_raised_scale: Throttle cap multiplier when lift is raised
    false,                          // driver_use_curvature: false = quintic arcade, true = curvature/cheesy drive

    // ---- 3. Linear LADRC & ESO Parameters (Drive) ----
    35.0,                           // drive_b0: Linear acceleration control authority b₀ (in/s² per Volt)
    0.25,                           // drive_settle_time: Desired settling time for position loop in seconds
    4.0,                            // drive_wo_ratio: Ratio of observer speed to controller speed (ω₀ / ω_c)
    700.0,                          // drive_max_disturb: Maximum disturbance acceleration clamp (in/s²)

    // ---- 4. Angular LADRC & ESO Parameters (Turn) ----
    750.0,                          // turn_b0: Rotational acceleration control authority b₀ (°/s² per Volt)
    0.5,                            // turn_settle_time: Desired settling time for heading loop in seconds
    4.0,                            // turn_wo_ratio: Ratio of observer speed to controller speed (ω₀ / ω_c)
    3000.0,                         // turn_max_disturb: Maximum disturbance angular acceleration clamp (°/s²)

    // ---- 5. Straight & Curved Drive Profile Limits ----
    100.0,                          // drive_max_speed: Maximum cruise speed for linear paths (in/s)
    220.0,                          // drive_max_accel: Maximum acceleration for straight/curved drives (in/s²)
    600.0,                          // drive_max_jerk: Bounded peak jerk rating for profile diagnostics (in/s³)
    4.0,                            // min_turn_radius_in: Minimum allowable radius for Bezier curves (inches)
    45.0,                           // max_lateral_accel: Maximum allowable lateral centripetal acceleration (in/s²)
    0.45,                           // bdrive_accel_scale: Acceleration multiplier for bdrive() launch (0.45 = smoother curved accel)
    0.35,                           // bdrive_decel_scale: Deceleration multiplier for bdrive() stops (0.5 = 50% softer)

    // ---- 6. Turn-In-Place Profile Limits ----
    300.0,                          // turn_max_speed: Maximum angular velocity for turns in place (°/s)
    600.0,                          // turn_max_accel: Maximum angular acceleration for turns (°/s²)
    2400.0,                         // turn_max_jerk: Bounded peak angular jerk rating for profile diagnostics (°/s³)

    // ---- 7. Path Following Correction (Cross-Track, Boomerang, RAMSETE) ----
    2.0,                            // cross_track_gain: Steering correction in degrees per inch of lateral error
    8.0,                            // cross_track_max: Maximum clamp on steering correction angle (degrees)
    0.4,                            // boomerang_lead: Carrot lead factor along target heading ray
    2.0,                            // boomerang_drift_k: Lateral drift velocity limiter constant
    2.0,                            // ramsete_b: RAMSETE convergence gain b (rad²/m²)
    0.7,                            // ramsete_zeta: RAMSETE damping ratio ζ ∈ (0, 1)

    // ---- 8. Autonomous Motion Exit, Dual-Tier Settle & Stall Criteria ----
    0.75,                           // drive_tolerance_in: Small-error distance tolerance (inches)
    1.0,                            // turn_tolerance_deg: Small-error heading tolerance (degrees)
    3.0,                            // settle_speed_in_s: Maximum linear speed to confirm robot is stopped (in/s)
    15.0,                           // settle_turn_rate_deg_s: Maximum angular rate to confirm robot stopped (°/s)
    0.06,                           // settle_hold_time_s: Required hold time within small tolerance (seconds)
    2.0,                            // large_pos_tol_in: Large-error fallback distance tolerance (inches)
    3.0,                            // large_heading_tol_deg: Large-error fallback heading tolerance (degrees)
    0.15,                           // large_settle_hold_s: Required hold time within large tolerance (seconds)
    1.0,                            // stall_vel_in_s: Velocity below which sustained effort counts as stalled (in/s)
    4.0,                            // stall_min_voltage: Minimum applied voltage to arm stall detector (Volts)
    0.25,                           // stall_time_s: Sustained stall duration before early exit (seconds)
    2.0,                            // motion_timeout_margin_s: Safety timeout added to planned duration (seconds)
    true,                           // chain_motions: true = no brake/settle between moves (only sdrive() brakes)

    // ---- 9. Manipulator Tuning (2x 18:1 Cascade Lift, 2x 5.5W Chainbar & Pneumatic Clamp) ----
    false,                          // cascade_rotation_reversed: Set true if cascade rotation sensor reads negative going up
    1.0,                            // cascade_rotation_ratio: Scale from cascade rotation sensor degrees to control degrees
    200.0,                          // lift_b0: Lift angular acceleration authority b₀ (°/s² per Volt) for 18:1 cascade
    0.45,                           // lift_settle_time_s: Desired lift ADRC settling time (seconds)
    4.0,                            // lift_eso_ratio: Lift ESO observer-to-controller bandwidth ratio (ω₀ / ω_c)
    1.2,                            // lift_kG: Lift gravity compensation feedforward (Volts)
    0.4,                            // lift_kS: Lift static friction compensation feedforward (Volts)
    0.024,                          // lift_kV: Lift velocity/back-EMF feedforward (V / (°/s))
    360.0,                          // lift_max_vel_deg_s: Lift max profile velocity (°/s)
    900.0,                          // lift_max_accel_deg_s2: Lift max profile acceleration (°/s²)
    0.0,                            // lift_min_deg: Lift lower soft limit (degrees)
    960.0,                          // lift_max_deg: Lift upper soft limit (degrees)
    35.0,                           // lift_desync_deg: Max allowed left-right lift motor divergence before fault (°)
    4000.0,                         // lift_max_disturb: Lift ESO disturbance clamp (°/s²)
    0.0,                            // lift_stage_0_deg: Cascade stage 0 / base (Stow) target angle (°)
    180.0,                          // lift_stage_1_deg: Cascade stage 1 (Low) target angle (°)
    420.0,                          // lift_stage_2_deg: Cascade stage 2 (Mid) target angle (°)
    680.0,                          // lift_stage_3_deg: Cascade stage 3 (High) target angle (°)
    920.0,                          // lift_stage_4_deg: Cascade stage 4 (Top / Scoring Stage 6) target angle (°)
    0.35,                           // lift_down_double_tap_s: Max interval between two DOWN presses to drop to base (seconds)
    0.15,                           // scoring_release_delay_s: Delay after clamp solenoid opens before CB returns to 0 deg (seconds)

    false,                          // chainbar_rotation_reversed: Set true if chainbar rotation sensor reads negative going up
    1.0,                            // chainbar_rotation_ratio: Scale from chainbar rotation sensor degrees to control degrees
    260.0,                          // chainbar_b0: Chainbar angular acceleration authority b₀ (°/s² per Volt) for 2x 5.5W
    0.30,                           // chainbar_settle_time_s: Desired chainbar LADRC settling time (seconds)
    4.0,                            // chainbar_eso_ratio: Chainbar ESO observer-to-controller bandwidth ratio (ω₀ / ω_c)
    0.0,                            // chainbar_kG: Chainbar gravity compensation feedforward peak (Volts)
    0.25,                           // chainbar_kS: Chainbar static friction feedforward (Volts)
    0.015,                          // chainbar_kV: Chainbar velocity/back-EMF feedforward (V / (°/s))
    320.0,                          // chainbar_max_vel_deg_s: Chainbar trapezoidal profile cruise velocity (°/s)
    900.0,                          // chainbar_max_accel_deg_s2: Chainbar trapezoidal profile acceleration (°/s²)
    3000.0,                         // chainbar_max_disturb: Chainbar ESO disturbance acceleration clamp (°/s²)
    -30.0,                          // chainbar_min_deg: Chainbar lower soft limit (degrees)
    210.0,                          // chainbar_max_deg: Chainbar upper soft limit (degrees)
    12.0,                           // chainbar_max_voltage: Chainbar maximum drive voltage cap (Volts)
    12.0,                           // chainbar_manual_voltage: Chainbar manual R1/R2 command voltage (Volts)
    3.0,                            // chainbar_pos_tol_deg: Chainbar position settle tolerance (degrees)
    0.0,                            // chainbar_home_deg: Chainbar home / stow preset angle (degrees)
    180.0,                          // chainbar_score_deg: Chainbar score preset angle (degrees)

    true,                           // clamp_extended_is_closed: true if solenoid HIGH closes clamp onto stack

    // ---- 10. Localization & System Hardware Limits ----
    false,                          // use_distance_localization: Disabled (no distance sensors on robot)
    false,                          // use_mcl: Disabled (no distance sensors on robot)
    false,                          // enable_auton_telemetry: Disabled by default so SD file I/O cannot block/stall auton
    12.0,                           // max_voltage: Maximum allowable motor command voltage (Volts)
    100.0,                          // control_hz: Control loop update frequency (Hz)
    5.0                             // imu_calib_timeout_s: Inertial sensor calibration timeout (seconds)
};

// ============================================================================
// Encoder Geometry Helper Functions
// ============================================================================

// Computes linear distance traveled in inches for one degree of motor rotation
double inches_per_motor_degree()
{
    const double pi = 3.14159265358979323846;
    return (tuning.wheel_diameter_in * pi / 360.0) * tuning.drive_gear_ratio;
}

// Computes linear distance traveled in millimeters for one degree of motor rotation
double mm_per_motor_degree()
{
    return inches_per_motor_degree() * 25.4;
}
