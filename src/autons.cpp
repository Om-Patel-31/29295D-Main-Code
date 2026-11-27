#include "autons.h"
#include "motion.h"
#include "odometry.h"
#include "robot.h"
#include "subsystems.h"
#include "telemetry.h"
#include "tuning.h"
#include "vex.h"

using namespace vex;

AutonSelection g_selected_auton = AutonSelection::RightSide;
bool g_imu_calibration_failed = false;

void reset_odometry_and_sensors()
{
    left_front.resetPosition();
    left_rear.resetPosition();
    right_front.resetPosition();
    right_rear.resetPosition();
    if (imu.installed() && !imu.isCalibrating()) {
        imu.resetRotation();
    }

    set_pose(0.0, 0.0, 0.0);
}

void reset_robot_state()
{
    reset_odometry_and_sensors();
    subsystems_zero_lift();
    subsystems_zero_chainbar();
    clamp_open();
}

void RS()
{
    drive(15.0);
    turn(-90.0);
    turn(90.0);
    drive(-15.0);
    sdrive();
}

void LS()
{
    drive(15.0, 60.0);
    turn(90.0, 50.0);
    drive(10.0, 60.0);
    sdrive();
}

void Skills()
{
    drive(24.0, 60.0);
    turn(180.0, 50.0);
    drive(24.0, 60.0);
    sdrive();
}

void run_selected_auton()
{
    if (imu.installed() && imu.isCalibrating()) {
        timer wait_calib;
        while (imu.isCalibrating() &&
               wait_calib.time(sec) < tuning.imu_calib_timeout_s) {
            wait(20, msec);
        }
    }

    // Do not start telemetry or drive anything if Driver-Only (None) is selected
    if (g_selected_auton == AutonSelection::None) {
        return;
    }

    reset_robot_state();
    subsystems_set_enabled(true);

    const char* routine = (g_selected_auton == AutonSelection::LeftSide) ? "LS" :
                          (g_selected_auton == AutonSelection::Skills)   ? "Skills" : "RS";
    const bool telemetry_started =
        TelemetryBegin("autonomous", "field", routine);

    switch (g_selected_auton) {
        case AutonSelection::LeftSide:
            LS();
            break;
        case AutonSelection::Skills:
            Skills();
            break;
        case AutonSelection::RightSide:
        default:
            RS();
            break;
    }

    motion_cancel();
    sdrive();
    if (telemetry_started) {
        TelemetryEnd();
    }
}

void autonomous()
{
    run_selected_auton();
}
