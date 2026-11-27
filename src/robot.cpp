#include "robot.h"  // Include robot hardware declarations
#include "tuning.h" // Include tuning parameters for port assignments and dimensions

// ============================================================================
// Physical Robot Hardware Configuration
// ============================================================================
// Instantiates all physical motors, pneumatics, rotation sensors, inertial
// sensor, and the V5 Brain. This file contains ONLY physical hardware defs.
// ============================================================================

// V5 Brain instance managing display, battery, and system hardware
vex::brain Brain;

// Primary V5 wireless handheld controller
vex::controller Controller = vex::controller(vex::primary);

// -----------------------------------------------------------------------
// Motor ports and directions are defined only in this file. Keep hardware
// construction independent from runtime tuning initialization.
//
// ALWAYS use vex::PORTn. VEX device constructors take a ZERO-based index
// (vex::PORT1 == 0), so a bare `1` would silently mean port 2.
// Ports:
//   Drive (6:1):   LF=12  LR=2  RF=11  RR=1
//   Cascade (18:1): LiftL=3  LiftR=4
//   Chainbar (18:1): Chainbar=5
//   Sensors:       CascadeRot=7  ChainbarRot=8  IMU=19
//   Pneumatics:    ClampSolenoid=3-Wire Port A
// -----------------------------------------------------------------------

// Front-left drive motor  (port 12, reversed, 600 RPM blue 6:1)
vex::motor left_front(vex::PORT12, vex::gearSetting::ratio6_1, true);

// Rear-left drive motor   (port 2, reversed, 600 RPM blue 6:1)
vex::motor left_rear(vex::PORT2, vex::gearSetting::ratio6_1, true);

// Front-right drive motor (port 11, normal,   600 RPM blue 6:1)
vex::motor right_front(vex::PORT11, vex::gearSetting::ratio6_1, false);

// Rear-right drive motor  (port 1, normal,   600 RPM blue 6:1)
vex::motor right_rear(vex::PORT1, vex::gearSetting::ratio6_1, false);

// Left cascade lift motor  (port 3, normal,   200 RPM green 18:1)
vex::motor lift_left(vex::PORT3, vex::gearSetting::ratio18_1, false);

// Right cascade lift motor (port 4, reversed, 200 RPM green 18:1)
vex::motor lift_right(vex::PORT4, vex::gearSetting::ratio18_1, true);

// Chainbar motor (port 5, normal, 200 RPM green 18:1)
vex::motor chainbar(vex::PORT5, vex::gearSetting::ratio18_1, false);

// Single solenoid for double-acting stack clamp piston (3-Wire Port A)
vex::digital_out clamp_solenoid(Brain.ThreeWirePort.A);

// Cascade lift rotation sensor (port 7)
vex::rotation cascade_rotation(vex::PORT7);

// Chainbar rotation sensor (port 8)
vex::rotation chainbar_rotation(vex::PORT8);

// Drivetrain V5 3-Axis Inertial Sensor (port 19)
vex::inertial imu(vex::PORT19);

// Global Odometry tracking instance
Odometry g_odometry;

// ============================================================================
// Drivetrain Motor Position Measurement Helpers
// ============================================================================

// Returns the average rotation of the two left drive motors in degrees
double average_left_degrees()
{
    return 0.5 * (left_front.position(vex::degrees) + left_rear.position(vex::degrees));
}

// Returns the average rotation of the two right drive motors in degrees
double average_right_degrees()
{
    return 0.5 * (right_front.position(vex::degrees) + right_rear.position(vex::degrees));
}

// Returns the average linear travel of the left drive wheels in inches
double average_left_inches()
{
    return average_left_degrees() * inches_per_motor_degree();
}

// Returns the average linear travel of the right drive wheels in inches
double average_right_inches()
{
    return average_right_degrees() * inches_per_motor_degree();
}

// Returns the average linear travel of the left drive wheels in millimeters
double average_left_mm()
{
    return average_left_degrees() * mm_per_motor_degree();
}

// Returns the average linear travel of the right drive wheels in millimeters
double average_right_mm()
{
    return average_right_degrees() * mm_per_motor_degree();
}
