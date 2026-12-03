#ifndef TUNING_H
#define TUNING_H

#include <cmath> // Include math library for fabs, sqrt, sin, cos

// ============================================================================
// Robot & Control System Tuning Configuration Class
// ============================================================================
// Contains all user-tunable constants for the entire robot in one unified class:
//   - Physical drivetrain geometry & odometry calibration (inches)
//   - Driver control gains, anti-tip slew & ergonomics
//   - LADRC & Extended State Observer (ESO) disturbance rejection parameters
//   - Trajectory profile constraints (speed, acceleration, lateral limits)
//   - Cross-track, boomerang & RAMSETE path following parameters
//   - Dual-tier settle, early exit, and velocity-stall exit criteria
//   - Physics-modeled ADRC cascade lift, PD chainbar & pneumatic stack clamp
//   - Hardware system safety limits
//
// All user-facing values are entered in standard competition units:
//   Inches, Degrees, Seconds, Volts, Amps, RPM, and Percent.
// Inline conversion helpers convert to internal SI units (mm, rad) automatically.
// ============================================================================
class RobotTuning {
public:
    // ---- 1. Drivetrain Geometry & Odometry Calibration (Inches) ----
    double wheel_diameter_in;           // Driven wheel diameter (inches)
    double drive_gear_ratio;            // External gear ratio (wheel rev / motor rev)
    double track_width_in;              // Distance between left and right wheel contact patches (inches)
    double tracking_wheel_diameter_in;  // Optional tracking wheel diameter (unused when use_parallel_tracking_wheel=false)
    bool use_parallel_tracking_wheel;   // False: robot uses 4x drivetrain encoders + IMU
    bool parallel_tracking_reversed;    // Optional parallel tracking wheel direction flag
    double imu_scale_factor;            // Empirical IMU rotation multiplier (measured 360·N / raw_imu)
    double parallel_tracking_offset_in; // Optional lateral offset of parallel tracking wheel (in)

    // ---- 2. Driver Control Gains, Anti-Tip Slew & Ergonomics ----
    double driver_accel_gain;           // Forward/reverse joystick sensitivity scaling (V per %)
    double driver_turn_gain;            // Steering joystick sensitivity scaling (V per %)
    double driver_slew_v_per_s;         // Max voltage slew rate when lift is lowered (V/s)
    double driver_slew_raised_scale;    // Slew multiplier when lift is raised (anti-tip)
    double driver_speed_raised_scale;   // Max throttle scale when lift is raised (anti-tip)
    bool driver_use_curvature;          // true = Cheesy/curvature drive, false = quintic arcade

    // ---- 3. Linear LADRC & ESO Parameters (Drive/Longitudinal) ----
    double drive_b0;                    // Drivetrain linear acceleration authority b₀ (in/s² per Volt)
    double drive_settle_time;           // Desired settling time for position loop (seconds)
    double drive_wo_ratio;              // Ratio of observer bandwidth to controller bandwidth (ω₀ / ω_c)
    double drive_max_disturb;           // Maximum disturbance acceleration cap to prevent observer windup (in/s²)

    // ---- 4. Angular LADRC & ESO Parameters (Turn/Heading) ----
    double turn_b0;                     // Drivetrain rotational acceleration authority b₀ (°/s² per Volt)
    double turn_settle_time;            // Desired settling time for heading loop (seconds)
    double turn_wo_ratio;               // Ratio of observer bandwidth to controller bandwidth (ω₀ / ω_c)
    double turn_max_disturb;            // Maximum disturbance rotational acceleration cap (°/s²)

    // ---- 5. Straight & Curved Drive Profile Limits ----
    double drive_max_speed;             // Maximum cruise velocity for straight/curved drives (in/s)
    double drive_max_accel;             // Maximum acceleration for straight/curved drives (in/s²)
    double drive_max_jerk;              // Bounded peak jerk rating for profile diagnostics (in/s³)
    double min_turn_radius_in;          // Minimum allowable turn radius for Bezier curves (inches)
    double max_lateral_accel;           // Maximum allowable centripetal lateral acceleration on curves (in/s²)
    double bdrive_accel_scale;          // Acceleration scale factor for bdrive() launch (0.45 = smoother curved accel)
    double bdrive_decel_scale;          // Deceleration scale factor for bdrive() stopping (0.5 = 50% softer stop)

    // ---- 6. Turn-In-Place Profile Limits ----
    double turn_max_speed;              // Maximum angular velocity for turns (°/s)
    double turn_max_accel;              // Maximum angular acceleration for turns (°/s²)
    double turn_max_jerk;               // Bounded peak angular jerk rating for profile diagnostics (°/s³)

    // ---- 7. Path Following Correction (Cross-Track, Boomerang, RAMSETE) ----
    double cross_track_gain;            // Heading correction steering gain (degrees per inch of lateral offset)
    double cross_track_max;             // Maximum steering correction limit clamp (degrees)
    double boomerang_lead;              // Boomerang carrot lead factor (0.0 .. 1.0)
    double boomerang_drift_k;           // Boomerang lateral drift speed-limiting constant
    double ramsete_b;                   // RAMSETE convergence gain b (rad²/m², typical 2.0)
    double ramsete_zeta;                // RAMSETE damping ratio ζ ∈ (0, 1) (typical 0.7)

    // ---- 8. Autonomous Motion Exit, Dual-Tier Settle & Stall Criteria ----
    double drive_tolerance_in;          // Small-error distance tolerance (inches)
    double turn_tolerance_deg;          // Small-error heading tolerance (degrees)
    double settle_speed_in_s;           // Velocity threshold below which robot is considered stopped (in/s)
    double settle_turn_rate_deg_s;      // Turn rate threshold below which robot is considered stopped (°/s)
    double settle_hold_time_s;          // Required hold duration within small tolerance (seconds)
    double large_pos_tol_in;            // Large-error fallback distance tolerance (inches)
    double large_heading_tol_deg;       // Large-error fallback heading tolerance (degrees)
    double large_settle_hold_s;         // Required hold duration within large tolerance (seconds)
    double stall_vel_in_s;              // Speed below which sustained effort counts as stalled (in/s)
    double stall_min_voltage;           // Minimum applied voltage to arm stall detector (Volts)
    double stall_time_s;                // Duration under stall condition before early stall exit (seconds)
    double motion_timeout_margin_s;     // Extra safety margin added to planned duration (seconds)
    bool chain_motions;                 // true = moves hand off without braking/settling; only sdrive() brakes

    // ---- 9. Manipulator Tuning (2x 18:1 Cascade Lift, 2x 5.5W Chainbar & Pneumatic Clamp) ----
    bool cascade_rotation_reversed;     // Reverse cascade rotation sensor sign if mounted oppositely
    double cascade_rotation_ratio;      // Scale multiplier from cascade rotation sensor degrees to control degrees
    double lift_b0;                     // Lift angular acceleration authority b₀ (°/s² per Volt)
    double lift_settle_time_s;          // Lift LADRC desired settling time (seconds)
    double lift_eso_ratio;              // Lift ESO bandwidth ratio (ω₀ / ω_c)
    double lift_kG;                     // Lift gravity compensation feedforward (Volts)
    double lift_kS;                     // Lift static friction compensation feedforward (Volts)
    double lift_kV;                     // Lift velocity/back-EMF feedforward (V / (°/s))
    double lift_max_vel_deg_s;          // Lift maximum profile velocity (°/s)
    double lift_max_accel_deg_s2;       // Lift maximum profile acceleration (°/s²)
    double lift_min_deg;                // Lift lower soft limit (degrees)
    double lift_max_deg;                // Lift upper soft limit (degrees)
    double lift_desync_deg;             // Max allowed left-right lift motor divergence before fault (°)
    double lift_max_disturb;            // Lift ESO disturbance acceleration clamp (°/s²)
    double lift_stage_0_deg;            // Cascade stage 0 / base (Stow) target angle (°)
    double lift_stage_1_deg;            // Cascade stage 1 (Low) target angle (°)
    double lift_stage_2_deg;            // Cascade stage 2 (Mid) target angle (°)
    double lift_stage_3_deg;            // Cascade stage 3 (High) target angle (°)
    double lift_stage_4_deg;            // Cascade stage 4 (Top / Scoring Stage 6) target angle (°)
    double lift_down_double_tap_s;      // Max interval between two DOWN presses to drop to base stage (seconds)
    double scoring_release_delay_s;     // Delay after clamp solenoid opens before chainbar returns to 0 deg (seconds)

    bool chainbar_rotation_reversed;    // Reverse chainbar rotation sensor sign if mounted oppositely
    double chainbar_rotation_ratio;     // Scale multiplier from chainbar rotation sensor degrees to control degrees
    double chainbar_b0;                 // Chainbar angular acceleration authority b₀ (°/s² per Volt) for 2x 5.5W
    double chainbar_settle_time_s;      // Chainbar LADRC desired settling time (seconds)
    double chainbar_eso_ratio;          // Chainbar ESO bandwidth ratio (ω₀ / ω_c)
    double chainbar_kG;                 // Chainbar gravity compensation feedforward peak (Volts)
    double chainbar_kS;                 // Chainbar static friction feedforward (Volts)
    double chainbar_kV;                 // Chainbar velocity/back-EMF feedforward (V / (°/s))
    double chainbar_max_vel_deg_s;      // Chainbar trapezoidal profile cruise velocity (°/s)
    double chainbar_max_accel_deg_s2;   // Chainbar trapezoidal profile acceleration (°/s²)
    double chainbar_max_disturb;        // Chainbar ESO disturbance acceleration clamp (°/s²)
    double chainbar_min_deg;            // Chainbar lower soft limit (degrees)
    double chainbar_max_deg;            // Chainbar upper soft limit (degrees)
    double chainbar_max_voltage;        // Chainbar max command voltage (Volts)
    double chainbar_manual_voltage;     // Chainbar manual L1/L2 drive voltage (Volts)
    double chainbar_pos_tol_deg;        // Chainbar position settle tolerance (degrees)
    double chainbar_home_deg;           // Chainbar home / stow preset angle (degrees)
    double chainbar_score_deg;          // Chainbar score preset angle (degrees)

    bool clamp_extended_is_closed;      // True if solenoid HIGH (true) clamps onto the stack

    // ---- 10. Localization & System Hardware Limits ----
    bool use_distance_localization;     // Optional distance-sensor wall reset toggle (false = disabled)
    bool use_mcl;                       // Optional Monte Carlo Localization toggle (false = disabled)
    bool enable_auton_telemetry;        // Optional SD-card telemetry during autonomous (false = disabled)
    double max_voltage;                 // Maximum allowable motor command voltage (Volts, normally 12.0)
    double control_hz;                  // Nominal control loop execution rate (Hz)
    double imu_calib_timeout_s;         // Inertial sensor calibration timeout (seconds)

    // ---- Inline Unit Conversion Helpers (Inches/Deg → Internal mm/rad) ----
    double wheel_diameter_mm() const { return wheel_diameter_in * 25.4; }
    double track_width_mm() const { return track_width_in * 25.4; }
    double tracking_wheel_circ_mm() const { return tracking_wheel_diameter_in * 25.4 * 3.14159265358979323846; }
    double parallel_tracking_offset_mm() const { return parallel_tracking_offset_in * 25.4; }

    // LADRC bandwidth conversions: ω_c = 4.0 / settling_time
    double drive_wc() const { return 4.0 / drive_settle_time; }
    double drive_wo() const { return drive_wc() * drive_wo_ratio; }
    double drive_b0_mm() const { return drive_b0 * 25.4; }
    double drive_max_disturb_mm() const { return drive_max_disturb * 25.4; }

    double turn_wc() const { return 4.0 / turn_settle_time; }
    double turn_wo() const { return turn_wc() * turn_wo_ratio; }
    double turn_b0_rad() const { return turn_b0 * (3.14159265358979323846 / 180.0); }
    double turn_max_disturb_rad() const { return turn_max_disturb * (3.14159265358979323846 / 180.0); }

    double lift_wc() const { return 4.0 / lift_settle_time_s; }
    double lift_wo() const { return lift_wc() * lift_eso_ratio; }

    double chainbar_wc() const { return 4.0 / chainbar_settle_time_s; }
    double chainbar_wo() const { return chainbar_wc() * chainbar_eso_ratio; }

    // Motion limits in mm / rad
    double v_max_mm_s() const { return drive_max_speed * 25.4; }
    double a_max_mm_s2() const { return drive_max_accel * 25.4; }
    double j_max_mm_s3() const { return drive_max_jerk * 25.4; }
    double min_turn_radius_mm() const { return min_turn_radius_in * 25.4; }
    double lateral_accel_max_mm() const { return max_lateral_accel * 25.4; }
    double bdrive_a_max_mm_s2() const {
        const double scale = (std::isfinite(bdrive_accel_scale) && bdrive_accel_scale > 0.0)
                                 ? bdrive_accel_scale
                                 : 1.0;
        return a_max_mm_s2() * scale;
    }
    double bdrive_a_dec_mm_s2() const {
        const double scale = (std::isfinite(bdrive_decel_scale) && bdrive_decel_scale > 0.0)
                                 ? bdrive_decel_scale
                                 : 1.0;
        return a_max_mm_s2() * scale;
    }

    double turn_v_max_rad_s() const { return turn_max_speed * (3.14159265358979323846 / 180.0); }
    double turn_a_max_rad_s2() const { return turn_max_accel * (3.14159265358979323846 / 180.0); }
    double turn_j_max_rad_s3() const { return turn_max_jerk * (3.14159265358979323846 / 180.0); }

    double cross_track_gain_rad_per_mm() const {
        return (cross_track_gain * (3.14159265358979323846 / 180.0)) / 25.4;
    }
    double cross_track_max_rad() const {
        return cross_track_max * (3.14159265358979323846 / 180.0);
    }

    double drive_tolerance_mm() const { return drive_tolerance_in * 25.4; }
    double turn_tolerance_rad() const { return turn_tolerance_deg * (3.14159265358979323846 / 180.0); }
    double large_pos_tol_mm() const { return large_pos_tol_in * 25.4; }
    double large_heading_tol_rad() const { return large_heading_tol_deg * (3.14159265358979323846 / 180.0); }
    double settle_speed_mm_s() const { return settle_speed_in_s * 25.4; }
    double settle_turn_rate_rad_s() const { return settle_turn_rate_deg_s * (3.14159265358979323846 / 180.0); }
    double stall_vel_mm_s() const { return stall_vel_in_s * 25.4; }
};

// Global instance of the tuning configuration, declared and initialized at the top of tuning.cpp
extern RobotTuning tuning;

// Encoder calculation helper declarations
double inches_per_motor_degree(); // Calculates linear inches traveled per motor degree
double mm_per_motor_degree();     // Calculates linear millimeters traveled per motor degree

#endif // TUNING_H
