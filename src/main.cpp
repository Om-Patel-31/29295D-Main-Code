#include "vex.h"
#include "robot.h"
#include "tuning.h"
#include "autons.h"
#include "drivetrain.h"
#include "motion.h"
#include "subsystems.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

using namespace vex;

// ============================================================================
// Global System & Control Class Instantiations
// ============================================================================

competition Competition;

// ============================================================================
// Auton Selection (TUNABLE - Line 27)
// ============================================================================
//   0 = Driver Control only (no auton)
//   1 = Left Side  (LS)
//   2 = Right Side (RS)  <-- default
//   3 = Skills
static const int default_auton_selection = 2; // <-- CHANGE THIS

namespace {

const uint32_t kControllerRadioSpacingMs = 55u;

// Non-blocking state machine for throttled (≥100 ms / ≥55 ms spaced) Controller
// desync fault notifications during usercontrol without stalling the drive loop.
struct DesyncAlertState
{
    uint32_t last_tx_ms;
    uint32_t last_alert_cycle_ms;
    int step; // 0 = idle, 1 = setCursor sent, 2 = print sent, 3 = clearing line
    bool fault_shown;

    DesyncAlertState()
        : last_tx_ms(0u),
          last_alert_cycle_ms(0u),
          step(0),
          fault_shown(false)
    {
    }
};

void update_controller_desync_alert(DesyncAlertState& st, bool has_fault)
{
    const uint32_t now_ms = vex::timer::system();
    if (static_cast<uint32_t>(now_ms - st.last_tx_ms) < 60u) {
        return;
    }

    if (has_fault) {
        if (st.step == 0) {
            if (!st.fault_shown || static_cast<uint32_t>(now_ms - st.last_alert_cycle_ms) >= 1000u) {
                Controller.Screen.setCursor(3, 1);
                st.last_tx_ms = now_ms;
                st.step = 1;
            }
        } else if (st.step == 1) {
            Controller.Screen.print("LIFT DESYNC! X=CLR ");
            st.last_tx_ms = now_ms;
            st.step = 2;
        } else if (st.step == 2) {
            Controller.rumble(".");
            st.last_tx_ms = now_ms;
            st.last_alert_cycle_ms = now_ms;
            st.fault_shown = true;
            st.step = 0;
        } else {
            st.step = 0;
        }
    } else if (st.fault_shown) {
        if (st.step != 3) {
            Controller.Screen.setCursor(3, 1);
            st.last_tx_ms = now_ms;
            st.step = 3;
        } else {
            Controller.Screen.clearLine(3);
            st.last_tx_ms = now_ms;
            st.fault_shown = false;
            st.step = 0;
        }
    }
}

} // namespace

// ----------------------------------------------------------------------------
// Pre-Autonomous Initialization
// ----------------------------------------------------------------------------
void pre_auton()
{
    g_imu_calibration_failed = false;
    if (imu.installed()) {
        imu.calibrate();
        timer calib_timer;
        while (imu.isCalibrating() &&
               calib_timer.time(sec) < tuning.imu_calib_timeout_s) {
            wait(20, msec);
        }
        if (imu.isCalibrating()) {
            g_imu_calibration_failed = true;
        }
    }

    chassis.CheckAllHardware(true);
    odom_start_task();
    subsystems_init();
    subsystems_set_enabled(false);
    subsystems_start();
    reset_robot_state();

    if (g_imu_calibration_failed) {
        Brain.Screen.setPenColor(color(255, 80, 80));
        Brain.Screen.printAt(10, 210, "WARNING: IMU CALIBRATION FAILED!");
    }

    const char* auton_label = "Auton: Right Side  ";
    switch (default_auton_selection) {
        case 0:
            g_selected_auton = AutonSelection::None;
            auton_label = "Auton: Driver Only ";
            break;
        case 1:
            g_selected_auton = AutonSelection::LeftSide;
            auton_label = "Auton: Left Side   ";
            break;
        case 2:
            g_selected_auton = AutonSelection::RightSide;
            auton_label = "Auton: Right Side  ";
            break;
        case 3:
            g_selected_auton = AutonSelection::Skills;
            auton_label = "Auton: Skills      ";
            break;
        default:
            g_selected_auton = AutonSelection::RightSide;
            auton_label = "Auton: Right Side  ";
            break;
    }

    // Space every Controller screen/rumble radio transaction by ≥ 55 ms
    wait(kControllerRadioSpacingMs, msec);
    Controller.Screen.clearScreen();
    wait(kControllerRadioSpacingMs, msec);
    Controller.Screen.setCursor(1, 1);
    wait(kControllerRadioSpacingMs, msec);
    Controller.Screen.print("%s", auton_label);
    wait(kControllerRadioSpacingMs, msec);

    if (g_imu_calibration_failed) {
        Controller.Screen.setCursor(2, 1);
        wait(kControllerRadioSpacingMs, msec);
        Controller.Screen.print("IMU CALIB FAILED!  ");
        wait(kControllerRadioSpacingMs, msec);
        Controller.rumble("...");
    } else {
        Controller.rumble("-");
    }
}

// ----------------------------------------------------------------------------
// Driver Control Function (User Control)
// ----------------------------------------------------------------------------
void usercontrol()
{
    motion_cancel();
    subsystems_set_enabled(true);
    chassis.ResetSlew();

    bool prev_btn_a = Controller.ButtonA.pressing();
    bool prev_btn_b = Controller.ButtonB.pressing();
    bool prev_btn_y = Controller.ButtonY.pressing();
    bool prev_btn_x = Controller.ButtonX.pressing();
    bool prev_btn_up = Controller.ButtonUp.pressing();
    bool prev_btn_right = Controller.ButtonRight.pressing();
    bool prev_btn_left = Controller.ButtonLeft.pressing();
    bool prev_btn_down = Controller.ButtonDown.pressing();

    DesyncAlertState desync_alert;
    timer loop_timer;
    double prev_t = loop_timer.time(sec);

    while (true) {
        const double now_t = loop_timer.time(sec);
        double dt = now_t - prev_t;
        prev_t = now_t;
        if (!std::isfinite(dt) || dt < 0.005) {
            dt = 0.010;
        } else if (dt > 0.050) {
            dt = 0.050;
        }

        // 1. Drivetrain: anti-tip height-scaled arcade/curvature
        const double fwd_raw = Controller.Axis3.position(percent);
        const double turn_raw = Controller.Axis1.position(percent);
        const double lift_h = lift_normalized_height();
        chassis.Arcade(fwd_raw, turn_raw, dt, lift_h);

        // 2. Rising-edge driver mode, pneumatic clamp toggle & fault-clear buttons
        const bool btn_a = Controller.ButtonA.pressing();
        const bool btn_b = Controller.ButtonB.pressing();
        const bool btn_y = Controller.ButtonY.pressing();
        const bool btn_x = Controller.ButtonX.pressing();
        if (btn_a && !prev_btn_a) {
            clamp_toggle();
        }
        if (btn_b && !prev_btn_b) {
            chassis.SetHoldMode(!chassis.IsHoldMode());
        }
        if (btn_y && !prev_btn_y) {
            chassis.SetCurvatureDrive(!chassis.IsCurvatureDrive());
        }
        if (btn_x && !prev_btn_x) {
            lift_clear_fault();
        }
        prev_btn_a = btn_a;
        prev_btn_b = btn_b;
        prev_btn_y = btn_y;
        prev_btn_x = btn_x;

        // 3. Physics-Modeled ADRC Cascade Lift (2x 18:1 + Rotation):
        //    Presets (D-pad) + Manual override (R1/R2)
        const bool btn_up = Controller.ButtonUp.pressing();
        const bool btn_right = Controller.ButtonRight.pressing();
        const bool btn_left = Controller.ButtonLeft.pressing();
        const bool btn_down = Controller.ButtonDown.pressing();

        bool preset_triggered = false;
        if (btn_up && !prev_btn_up) {
            lift_to(LiftPreset::High);
            preset_triggered = true;
        } else if (btn_right && !prev_btn_right) {
            lift_to(LiftPreset::Mid);
            preset_triggered = true;
        } else if (btn_left && !prev_btn_left) {
            lift_to(LiftPreset::Low);
            preset_triggered = true;
        } else if (btn_down && !prev_btn_down) {
            lift_to(LiftPreset::Stow);
            preset_triggered = true;
        }
        prev_btn_up = btn_up;
        prev_btn_right = btn_right;
        prev_btn_left = btn_left;
        prev_btn_down = btn_down;

        const double lift_manual_v = tuning.max_voltage;
        if (Controller.ButtonR1.pressing()) {
            lift_manual_voltage(lift_manual_v);
        } else if (Controller.ButtonR2.pressing()) {
            lift_manual_voltage(-lift_manual_v);
        } else if (!preset_triggered && lift_state() == LiftState::Manual) {
            lift_stop_hold();
        }

        // 4. ADRC Chainbar (1x 18:1 + Rotation): L1 up / L2 down, release holds angle
        const double cb_manual_v = tuning.chainbar_manual_voltage;
        if (Controller.ButtonL1.pressing()) {
            chainbar_manual_voltage(cb_manual_v);
        } else if (Controller.ButtonL2.pressing()) {
            chainbar_manual_voltage(-cb_manual_v);
        } else if (chainbar_state() == ChainbarState::Manual) {
            chainbar_stop_hold();
        }

        // 5. Non-blocking throttled Controller alert on cascade lift desync fault
        update_controller_desync_alert(desync_alert, lift_has_desync_fault());

        wait(10, msec);
    }
}

// ----------------------------------------------------------------------------
// Main Program Entry Point
// ----------------------------------------------------------------------------
int main()
{
    Competition.autonomous(autonomous);
    Competition.drivercontrol(usercontrol);

    pre_auton();

    while (true) {
        // Safely disable background subsystems & cancel async motions whenever the
        // VEX Field Controller puts the robot in Disabled state (prevents ESO windup)
        if (!Competition.isEnabled()) {
            if (subsystems_is_enabled()) {
                subsystems_set_enabled(false);
            }
            if (motion_is_running()) {
                motion_cancel();
            }
        }
        wait(20, msec);
    }

    return 0;
}
