#ifndef SUBSYSTEMS_H
#define SUBSYSTEMS_H

#include "ladrc2.h"
#include "quintic.h"
#include "tuning.h"

// ============================================================================
// Subsystems: ADRC Cascade Lift, ADRC Chainbar & Pneumatic Stack Clamp
// ============================================================================
// Split into two cleanly separated layers:
//   1. Pure-C++11, host-testable control cores (zero vex.h dependency):
//        - LiftAdrcCore: Physics-modeled ADRC (exact discrete ZOH ESO via
//          Ladrc2::UpdateWithFeedforward) + TrapezoidalProfile reference
//          generation + gravity/friction/viscous feedforward + soft limits +
//          external cascade rotation sensor priority + dual-motor desync fault.
//        - ChainbarAdrcCore: Physics-modeled ADRC + TrapezoidalProfile preset
//          & manual hold controller for the 18:1 chainbar + rotation sensor.
//        - PneumaticClamp: State & polarity helper for the single-solenoid
//          double-acting stack clamp piston.
//   2. V5 Hardware Subsystem Manager (#ifdef VexV5):
//        - Thread-safe 10 ms background vex::task driving lift_left,
//          lift_right, chainbar, and clamp_solenoid from robot.h.
// ============================================================================

// Operating states for the cascade lift controller
enum class LiftState
{
    IdleHold = 0,
    Preset = 1,
    Manual = 2,
    FaultDesync = 3
};

// Named height presets for the cascade lift
enum class LiftPreset
{
    Stow = 0,
    Low = 1,
    Mid = 2,
    High = 3
};

// Returns the default target angle (degrees) for a lift preset
double DefaultLiftPresetDeg(LiftPreset preset);

// Configuration parameters for LiftAdrcCore (all angles in degrees)
struct LiftConfig
{
    double wc;                // Controller bandwidth ω_c (rad/s)
    double wo;                // Observer bandwidth ω₀ (rad/s)
    double b0;                // Angular acceleration authority b₀ (°/s² per Volt)
    double max_disturb;       // Residual ESO disturbance clamp (°/s²)
    double kG;                // Gravity compensation feedforward (Volts)
    double kS;                // Static / Coulomb friction feedforward (Volts)
    double kV;                // Viscous / back-EMF feedforward (Volts / (°/s))
    double max_vel_deg_s;     // Trapezoidal profile cruise speed limit (°/s)
    double max_accel_deg_s2;  // Trapezoidal profile acceleration limit (°/s²)
    double min_deg;           // Lower soft limit (degrees)
    double max_deg;           // Upper soft limit (degrees)
    double desync_deg;        // Max |motor_L − motor_R| before FaultDesync latches (°)
    double max_voltage;       // Maximum allowable command voltage (Volts)
    double pos_tol_deg;       // Position tolerance for settled detection (°)
    double vel_tol_deg_s;     // Velocity tolerance for settled detection (°/s)
    double settle_hold_s;     // Continuous duration inside tolerances to settle (s)

    LiftConfig();
    static LiftConfig FromTuning();
};

// Pure-C++11 physics-modeled ADRC cascade lift controller
class LiftAdrcCore
{
public:
    LiftAdrcCore();
    explicit LiftAdrcCore(const LiftConfig& config);

    // Reconfigures gains, feedforward, and limits (preserves current position)
    void Configure(const LiftConfig& config);

    // Reloads all parameters from the global `tuning` instance
    void SyncFromTuning();

    // Resets observer, targets, and clears any latched desync fault at pos_deg
    void Reset(double pos_deg = 0.0);

    // Commands a profiled move to target_deg (clamped to [min_deg, max_deg]).
    // Returns false if latched in FaultDesync or target_deg is non-finite.
    bool SetTarget(double target_deg);

    // Commands manual open-loop voltage respecting soft limits.
    // A zero command cleanly hands off the current position to IdleHold ADRC.
    void SetManualVoltage(double volts);

    // Cleanly hands off current position to IdleHold ADRC (no-op if already IdleHold)
    void StopHold();

    // Clears a latched FaultDesync and transitions to IdleHold at current position
    void ClearFault();

    // Steps the controller by dt (seconds) given left/right motor encoder angles (°),
    // optional battery-limited voltage cap (Volts; ≤ 0 uses config max_voltage),
    // and optional external cascade rotation sensor reading (prioritized when valid).
    // Returns synchronized motor command voltage ∈ [−v_lim, +v_lim].
    double Update(double dt, double pos_left_deg, double pos_right_deg,
                  double voltage_limit = 0.0,
                  bool has_ext_sensor = false, double ext_pos_deg = 0.0);

    // Telemetry and state getters
    double normalized_height() const;
    double position_deg() const { return position_deg_; }
    double target_deg() const { return target_deg_; }
    double last_voltage() const { return last_voltage_; }
    double last_feedforward_voltage() const { return last_u_ff_; }
    double disturbance() const { return ladrc_.disturbance(); }
    double velocity_deg_s() const { return ladrc_.velocity_estimate(); }
    double desync_deg() const { return desync_deg_; }
    double reference_position_deg() const { return ref_pos_; }
    double reference_velocity_deg_s() const { return ref_vel_; }
    double reference_acceleration_deg_s2() const { return ref_acc_; }
    LiftState state() const { return state_; }
    bool is_settled() const { return settled_; }
    bool has_desync_fault() const { return state_ == LiftState::FaultDesync; }
    const LiftConfig& config() const { return cfg_; }

private:
    double ClampPosition(double deg) const;
    double ComputeFeedforward(double pos_deg, double ref_vel_deg_s) const;
    bool StartProfileFrom(double start_pos_deg, double start_vel_deg_s, double clamped_target);

    LiftConfig cfg_;
    Ladrc2 ladrc_;
    TrapezoidalProfile profile_;
    LiftState state_;
    double position_deg_;
    double desync_deg_;
    double target_deg_;
    double profile_start_deg_;
    double ref_pos_;
    double ref_vel_;
    double ref_acc_;
    double manual_voltage_;
    double last_voltage_;
    double last_u_ff_;
    double settle_timer_;
    bool settled_;
    bool initialized_;
    bool pending_target_;
};

// Operating states for the chainbar controller
enum class ChainbarState
{
    IdleHold = 0,
    Preset = 1,
    Manual = 2
};

// Named angle presets for the chainbar
enum class ChainbarPreset
{
    Stow = 0,
    Carry = 1,
    Score = 2,
    Extended = 3
};

// Returns the default target angle (degrees) for a chainbar preset
double DefaultChainbarPresetDeg(ChainbarPreset preset);

// Configuration parameters for ChainbarAdrcCore (all angles in degrees)
struct ChainbarConfig
{
    double wc;               // Controller closed-loop bandwidth ω_c (rad/s)
    double wo;               // ESO observer bandwidth ω₀ (rad/s)
    double b0;               // Angular acceleration authority b₀ (°/s² per Volt)
    double max_disturb;      // Residual ESO disturbance clamp (°/s²)
    double kG;               // Gravity compensation feedforward (Volts)
    double kS;               // Static friction feedforward (Volts)
    double kV;               // Viscous / back-EMF feedforward (Volts / (°/s))
    double max_vel_deg_s;    // Trapezoidal profile cruise speed limit (°/s)
    double max_accel_deg_s2; // Trapezoidal profile acceleration limit (°/s²)
    double min_deg;          // Lower soft limit (degrees)
    double max_deg;          // Upper soft limit (degrees)
    double max_voltage;      // Maximum drive voltage ceiling (Volts)
    double pos_tol_deg;      // Position tolerance for settled detection (°)
    double vel_tol_deg_s;    // Velocity tolerance for settled detection (°/s)
    double settle_hold_s;    // Continuous duration inside tolerances to settle (s)

    ChainbarConfig();
    static ChainbarConfig FromTuning();
};

// Pure-C++11 ADRC preset + manual-hold controller for the 18:1 chainbar
class ChainbarAdrcCore
{
public:
    ChainbarAdrcCore();
    explicit ChainbarAdrcCore(const ChainbarConfig& config);

    void Configure(const ChainbarConfig& config);
    void SyncFromTuning();
    void Reset(double pos_deg = 0.0);
    void ResetObserver(double pos_deg);

    bool SetTarget(double target_deg);
    void SetManualVoltage(double volts);
    void StopHold();

    double Update(double dt, double pos_deg, double voltage_limit = 0.0);

    double position_deg() const { return position_deg_; }
    double target_deg() const { return target_deg_; }
    double last_voltage() const { return last_voltage_; }
    double last_feedforward_voltage() const { return last_u_ff_; }
    double disturbance() const { return ladrc_.disturbance(); }
    double velocity_deg_s() const { return ladrc_.velocity_estimate(); }
    double reference_position_deg() const { return ref_pos_; }
    double reference_velocity_deg_s() const { return ref_vel_; }
    ChainbarState state() const { return state_; }
    bool is_settled() const { return settled_; }
    const ChainbarConfig& config() const { return cfg_; }

private:
    double ClampPosition(double deg) const;
    double ComputeFeedforward(double ref_vel_deg_s) const;
    bool StartProfileFrom(double start_pos_deg, double start_vel_deg_s, double clamped_target);

    ChainbarConfig cfg_;
    Ladrc2 ladrc_;
    TrapezoidalProfile profile_;
    ChainbarState state_;
    double position_deg_;
    double target_deg_;
    double profile_start_deg_;
    double ref_pos_;
    double ref_vel_;
    double ref_acc_;
    double manual_voltage_;
    double last_voltage_;
    double last_u_ff_;
    double settle_timer_;
    bool settled_;
    bool initialized_;
    bool pending_target_;
};

// Pure-C++11 state & polarity helper for the single-solenoid pneumatic stack clamp
class PneumaticClamp
{
public:
    explicit PneumaticClamp(bool extended_is_closed = true);

    void Configure(bool extended_is_closed);
    void SyncFromTuning();
    void Reset(bool closed = false);

    void Close();
    void Open();
    void Toggle();
    void SetClosed(bool closed);

    bool is_closed() const { return closed_; }
    bool extended_is_closed() const { return extended_is_closed_; }
    bool solenoid_level() const { return closed_ ? extended_is_closed_ : !extended_is_closed_; }

private:
    bool extended_is_closed_;
    bool closed_;
};

// ============================================================================
// V5 Hardware Subsystem Manager API (compiled when targeting VEX V5)
// ============================================================================
#ifdef VexV5

// Lifecycle and safety control
void subsystems_init();
void subsystems_start();
void subsystems_stop();
void subsystems_set_enabled(bool enabled);
bool subsystems_is_enabled();
bool subsystems_is_running();
void subsystems_zero_lift();
void subsystems_zero_chainbar();

// Cascade lift preset configuration & motion API
void lift_set_preset_deg(LiftPreset preset, double deg);
double lift_get_preset_deg(LiftPreset preset);
bool lift_to(LiftPreset preset);
bool lift_to_deg(double deg);
void lift_manual_voltage(double volts);
void lift_stop_hold();
double lift_position_deg();
double lift_target_deg();
double lift_last_voltage();
double lift_disturbance();
double lift_normalized_height();
LiftState lift_state();
bool lift_is_settled();
bool lift_has_desync_fault();
void lift_clear_fault();

// Chainbar preset configuration & motion API
void chainbar_set_preset_deg(ChainbarPreset preset, double deg);
double chainbar_get_preset_deg(ChainbarPreset preset);
bool chainbar_to(ChainbarPreset preset);
bool chainbar_to_deg(double deg);
void chainbar_manual_voltage(double volts);
void chainbar_stop_hold();
double chainbar_position_deg();
double chainbar_target_deg();
double chainbar_last_voltage();
double chainbar_disturbance();
ChainbarState chainbar_state();
bool chainbar_is_settled();

// Pneumatic stack clamp API (single solenoid -> double-acting piston)
void clamp_close();
void clamp_open();
void clamp_toggle();
void clamp_set(bool closed);
bool clamp_is_closed();

#endif // VexV5

#endif // SUBSYSTEMS_H
