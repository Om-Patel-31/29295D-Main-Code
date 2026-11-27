#ifndef AUTONS_H
#define AUTONS_H

// ============================================================================
// Autonomous Routines & Selector Declarations Header
// ============================================================================
// Defines the available autonomous routines (Right Side, Left Side, Skills),
// the selection enumeration used across the controller UI and competition callbacks,
// and hardware/odometry initialization helpers executed during pre-auton & auton.
// ============================================================================

#include "motion.h" // Include autonomous motion commands (drive, turn, bdrive, sdrive, etc.)

// Enumeration of selectable autonomous routines
enum class AutonSelection {
    None,       // No autonomous (driver only)
    RightSide,  // Right-side match autonomous routine
    LeftSide,   // Left-side match autonomous routine
    Skills      // Full Programming Skills autonomous routine
};

// Global autonomous selection variable tracking user choice
extern AutonSelection g_selected_auton;

// Global flag tracking whether IMU calibration timed out during pre_auton()
extern bool g_imu_calibration_failed;

// Re-initializes drive encoders, tracking wheels, IMU heading, and global pose (0,0,0).
void reset_odometry_and_sensors();

// Resets odometry/sensors to (0, 0, 0) and zeroes lift encoders & ADRC state.
void reset_robot_state();

// Right Side Match Autonomous routine (distances in inches, angles in degrees)
void RS();

// Left Side Match Autonomous routine (distances in inches, angles in degrees)
void LS();

// Programming Skills Autonomous routine (distances in inches, angles in degrees)
void Skills();

// Runs the currently selected autonomous routine with IMU guard, subsystems, & telemetry
void run_selected_auton();

// Master autonomous function invoked by the VEX Competition system
void autonomous();

#endif // AUTONS_H
