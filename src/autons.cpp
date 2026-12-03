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
	if (left_front.installed())  left_front.resetPosition();
	if (left_rear.installed())   left_rear.resetPosition();
	if (right_front.installed()) right_front.resetPosition();
	if (right_rear.installed())  right_rear.resetPosition();
	if (!g_imu_calibration_failed && imu.installed() && !imu.isCalibrating()) {
		imu.resetRotation();
	}

	set_pose(0.0, 0.0, 0.0);
}

void reset_robot_state()
{
	reset_odometry_and_sensors();
	subsystems_zero_lift();
	subsystems_zero_chainbar();
	clamp_close();
}

void RS()
{
	drive(5.0, 100.0, 0.0, 0.75);
	drive(-7.0, 100.0, 0.0, 0.75);
	drive(5.0, 100.0, 0.0, 0.75);
	drive(-10.0, 100.0, 0.0, 0.75);
	curve_drive(16.5, 17.5, 90.0);
	clamp_close();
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
	if (!g_imu_calibration_failed && imu.installed() && imu.isCalibrating()) {
		timer wait_calib;
		wait_calib.reset();
		const double calib_start_s = wait_calib.time(sec);
		while (imu.isCalibrating() &&
			   (wait_calib.time(sec) - calib_start_s) < tuning.imu_calib_timeout_s) {
			wait(20, msec);
		}
		if (imu.isCalibrating()) {
			g_imu_calibration_failed = true;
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
	Brain.Screen.setPenColor(color(80, 255, 120));
	Brain.Screen.printAt(10, 230, true, "AUTON RUNNING: %s%s", routine,
						 (!imu.installed() || g_imu_calibration_failed) ? " (NO IMU)" : "");
	const bool telemetry_started = tuning.enable_auton_telemetry
		? TelemetryBegin("autonomous", "field", routine)
		: false;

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
	Brain.Screen.setPenColor(color(80, 255, 120));
	Brain.Screen.printAt(10, 230, true, "AUTON DONE: %s", routine);
	if (telemetry_started) {
		TelemetryEnd();
	}
}

void autonomous()
{
	run_selected_auton();
}
