#ifndef ROBOT_H
#define ROBOT_H

#include "vex.h"      // Include VEX Robotics V5 API
#include "odometry.h" // Include Odometry class definition

// ============================================================================
// Robot Hardware Declarations Header
// ============================================================================
// Provides extern declarations for all physical motors, pneumatics, sensors,
// and controllers configured in robot.cpp.

// V5 Brain instance
extern vex::brain Brain;

// Primary handheld controller instance
extern vex::controller Controller;

// Drivetrain motors (4x 6:1)
extern vex::motor left_front;  // Front-left chassis motor
extern vex::motor left_rear;   // Rear-left chassis motor
extern vex::motor right_front; // Front-right chassis motor
extern vex::motor right_rear;  // Rear-right chassis motor

// Manipulator motors (2x 18:1 cascade, 2x 5.5W chainbar)
extern vex::motor lift_left;       // Left cascade lift motor
extern vex::motor lift_right;      // Right cascade lift motor
extern vex::motor chainbar_left;   // Left 5.5W chainbar motor
extern vex::motor chainbar_right;  // Right 5.5W chainbar motor

// Pneumatics (single solenoid -> double-acting stack clamp piston)
extern vex::digital_out clamp_solenoid;

// Sensors (1x drivetrain IMU, 2x rotation sensors)
extern vex::inertial imu;               // Drivetrain V5 3-Axis Inertial Sensor
extern vex::rotation cascade_rotation;  // Cascade lift rotation sensor
extern vex::rotation chainbar_rotation; // Chainbar rotation sensor

// Global odometry tracking instance
extern Odometry g_odometry;             // Odometry pose estimator

// Helper functions for checking installed drive motors & reading wheel distances
bool has_left_drive_motor();
bool has_right_drive_motor();
bool has_any_drive_motor();
double average_left_degrees();  // Average rotation of left drivetrain motors (degrees)
double average_right_degrees(); // Average rotation of right drivetrain motors (degrees)
double average_left_inches();   // Average linear distance of left wheels (inches)
double average_right_inches();  // Average linear distance of right wheels (inches)
double average_left_mm();       // Average linear distance of left wheels (millimeters)
double average_right_mm();      // Average linear distance of right wheels (millimeters)

#endif // ROBOT_H
