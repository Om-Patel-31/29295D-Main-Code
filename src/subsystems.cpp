#include "subsystems.h"
#include <algorithm>
#include <cmath>

#ifdef VexV5
#include "robot.h"
#include "vex.h"
#include <atomic>
#endif

namespace {

double ClampVal(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

double ComputeFrictionAndVelFeedforward(double kS, double kV, double ref_vel_deg_s)
{
    return kS * std::tanh(ref_vel_deg_s / 15.0) + kV * ref_vel_deg_s;
}

} // namespace

// ============================================================================
// Pure-C++11 Preset Defaults & LiftConfig
// ============================================================================

LiftPreset LiftPresetFromStage(int stage)
{
    if (stage <= 0) return LiftPreset::Stow;
    if (stage == 1) return LiftPreset::Low;
    if (stage == 2) return LiftPreset::Mid;
    if (stage == 3) return LiftPreset::High;
    return LiftPreset::Top;
}

int LiftStageFromPreset(LiftPreset preset)
{
    switch (preset) {
        case LiftPreset::Stow: return 0;
        case LiftPreset::Low:  return 1;
        case LiftPreset::Mid:  return 2;
        case LiftPreset::High: return 3;
        case LiftPreset::Top:  return 4;
        default:               return 0;
    }
}

double DefaultLiftPresetDeg(LiftPreset preset)
{
    switch (preset) {
        case LiftPreset::Stow:
            return std::isfinite(tuning.lift_stage_0_deg) ? tuning.lift_stage_0_deg : 0.0;
        case LiftPreset::Low:
            return std::isfinite(tuning.lift_stage_1_deg) ? tuning.lift_stage_1_deg : 180.0;
        case LiftPreset::Mid:
            return std::isfinite(tuning.lift_stage_2_deg) ? tuning.lift_stage_2_deg : 420.0;
        case LiftPreset::High:
            return std::isfinite(tuning.lift_stage_3_deg) ? tuning.lift_stage_3_deg : 680.0;
        case LiftPreset::Top:
            return std::isfinite(tuning.lift_stage_4_deg) ? tuning.lift_stage_4_deg : 920.0;
        default:
            return 0.0;
    }
}

double AverageInstalledMotorPair(bool first_ok, double first_val,
                                 bool second_ok, double second_val)
{
    const bool valid1 = first_ok && std::isfinite(first_val);
    const bool valid2 = second_ok && std::isfinite(second_val);
    if (valid1 && valid2) {
        return 0.5 * (first_val + second_val);
    }
    if (valid1) {
        return first_val;
    }
    if (valid2) {
        return second_val;
    }
    return 0.0;
}

bool ResolveDualMotorPositions(bool left_ok, double left_deg,
                               bool right_ok, double right_deg,
                               double& out_left, double& out_right)
{
    const bool valid_l = left_ok && std::isfinite(left_deg);
    const bool valid_r = right_ok && std::isfinite(right_deg);
    if (valid_l && valid_r) {
        out_left = left_deg;
        out_right = right_deg;
        return true;
    }
    if (valid_l) {
        out_left = left_deg;
        out_right = left_deg;
        return true;
    }
    if (valid_r) {
        out_left = right_deg;
        out_right = right_deg;
        return true;
    }
    out_left = 0.0;
    out_right = 0.0;
    return false;
}

LiftConfig::LiftConfig()
    : wc(4.0 / 0.45),
      wo(4.0 * (4.0 / 0.45)),
      b0(200.0),
      max_disturb(4000.0),
      kG(1.2),
      kS(0.4),
      kV(0.024),
      max_vel_deg_s(360.0),
      max_accel_deg_s2(900.0),
      min_deg(0.0),
      max_deg(960.0),
      desync_deg(35.0),
      max_voltage(12.0),
      pos_tol_deg(5.0),
      vel_tol_deg_s(20.0),
      settle_hold_s(0.08)
{
}

LiftConfig LiftConfig::FromTuning()
{
    LiftConfig cfg;
    cfg.wc = (std::isfinite(tuning.lift_settle_time_s) && tuning.lift_settle_time_s > 1e-4)
                 ? tuning.lift_wc()
                 : (4.0 / 0.45);
    const double ratio = (std::isfinite(tuning.lift_eso_ratio) && tuning.lift_eso_ratio > 0.0)
                             ? tuning.lift_eso_ratio
                             : 4.0;
    cfg.wo = cfg.wc * ratio;
    cfg.b0 = (std::isfinite(tuning.lift_b0) && std::fabs(tuning.lift_b0) > 1e-6)
                 ? tuning.lift_b0
                 : 200.0;
    cfg.max_disturb = (std::isfinite(tuning.lift_max_disturb) && tuning.lift_max_disturb >= 0.0)
                          ? tuning.lift_max_disturb
                          : 4000.0;
    cfg.kG = std::isfinite(tuning.lift_kG) ? tuning.lift_kG : 0.0;
    cfg.kS = std::isfinite(tuning.lift_kS) ? tuning.lift_kS : 0.0;
    cfg.kV = std::isfinite(tuning.lift_kV) ? tuning.lift_kV : 0.0;
    cfg.max_vel_deg_s = (std::isfinite(tuning.lift_max_vel_deg_s) && tuning.lift_max_vel_deg_s > 0.0)
                            ? tuning.lift_max_vel_deg_s
                            : 360.0;
    cfg.max_accel_deg_s2 = (std::isfinite(tuning.lift_max_accel_deg_s2) && tuning.lift_max_accel_deg_s2 > 0.0)
                               ? tuning.lift_max_accel_deg_s2
                               : 900.0;
    cfg.min_deg = std::isfinite(tuning.lift_min_deg) ? tuning.lift_min_deg : 0.0;
    cfg.max_deg = (std::isfinite(tuning.lift_max_deg) && tuning.lift_max_deg >= cfg.min_deg)
                      ? tuning.lift_max_deg
                      : cfg.min_deg;
    cfg.desync_deg = (std::isfinite(tuning.lift_desync_deg) && tuning.lift_desync_deg > 0.0)
                         ? tuning.lift_desync_deg
                         : 35.0;
    cfg.max_voltage = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                          ? tuning.max_voltage
                          : 12.0;
    cfg.pos_tol_deg = 5.0;
    cfg.vel_tol_deg_s = 20.0;
    cfg.settle_hold_s = 0.08;
    return cfg;
}

// ============================================================================
// Pure-C++11 Physics-Modeled ADRC Cascade Lift Core (LiftAdrcCore)
// ============================================================================

LiftAdrcCore::LiftAdrcCore()
    : cfg_(LiftConfig::FromTuning()),
      ladrc_(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb),
      profile_(),
      state_(LiftState::IdleHold),
      position_deg_(cfg_.min_deg),
      desync_deg_(0.0),
      target_deg_(cfg_.min_deg),
      profile_start_deg_(cfg_.min_deg),
      ref_pos_(cfg_.min_deg),
      ref_vel_(0.0),
      ref_acc_(0.0),
      manual_voltage_(0.0),
      last_voltage_(0.0),
      last_u_ff_(0.0),
      last_v_limit_(cfg_.max_voltage),
      settle_timer_(0.0),
      settled_(true),
      initialized_(false),
      pending_target_(false)
{
    ladrc_.Reset(cfg_.min_deg, 0.0);
}

LiftAdrcCore::LiftAdrcCore(const LiftConfig& config)
    : cfg_(config),
      ladrc_(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb),
      profile_(),
      state_(LiftState::IdleHold),
      position_deg_(cfg_.min_deg),
      desync_deg_(0.0),
      target_deg_(cfg_.min_deg),
      profile_start_deg_(cfg_.min_deg),
      ref_pos_(cfg_.min_deg),
      ref_vel_(0.0),
      ref_acc_(0.0),
      manual_voltage_(0.0),
      last_voltage_(0.0),
      last_u_ff_(0.0),
      last_v_limit_(cfg_.max_voltage),
      settle_timer_(0.0),
      settled_(true),
      initialized_(false),
      pending_target_(false)
{
    ladrc_.Reset(cfg_.min_deg, 0.0);
}

void LiftAdrcCore::Configure(const LiftConfig& config)
{
    cfg_ = config;
    if (cfg_.max_deg < cfg_.min_deg) {
        cfg_.max_deg = cfg_.min_deg;
    }
    const double prev_vel = initialized_ ? ladrc_.velocity_estimate() : 0.0;
    ladrc_ = Ladrc2(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb);
    ladrc_.Reset(position_deg_, prev_vel);
    target_deg_ = ClampPosition(target_deg_);
    ref_pos_ = ClampPosition(ref_pos_);
    last_v_limit_ = cfg_.max_voltage;
}

void LiftAdrcCore::SyncFromTuning()
{
    Configure(LiftConfig::FromTuning());
}

void LiftAdrcCore::Reset(double pos_deg)
{
    const double safe_pos = std::isfinite(pos_deg) ? pos_deg : cfg_.min_deg;
    position_deg_ = safe_pos;
    desync_deg_ = 0.0;
    target_deg_ = ClampPosition(safe_pos);
    profile_start_deg_ = target_deg_;
    ref_pos_ = target_deg_;
    ref_vel_ = 0.0;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    last_voltage_ = 0.0;
    last_u_ff_ = 0.0;
    last_v_limit_ = cfg_.max_voltage;
    settle_timer_ = cfg_.settle_hold_s;
    settled_ = true;
    state_ = LiftState::IdleHold;
    initialized_ = true;
    pending_target_ = false;
    profile_.Reset();
    ladrc_.Reset(safe_pos, 0.0);
    ladrc_.SetAppliedInput(0.0);
}

double LiftAdrcCore::ClampPosition(double deg) const
{
    return ClampVal(deg, cfg_.min_deg, cfg_.max_deg);
}

double LiftAdrcCore::ComputeFeedforward(double pos_deg, double ref_vel_deg_s) const
{
    // Suppress gravity feedforward while resting at the bottom hard stop targeting bottom
    const bool apply_kg = (pos_deg > cfg_.min_deg + 2.0) || (target_deg_ > cfg_.min_deg + 2.0);
    const double u_g = apply_kg ? cfg_.kG : 0.0;
    return u_g + ComputeFrictionAndVelFeedforward(cfg_.kS, cfg_.kV, ref_vel_deg_s);
}

bool LiftAdrcCore::StartProfileFrom(double start_pos_deg, double start_vel_deg_s,
                                    double clamped_target)
{
    const double delta = clamped_target - start_pos_deg;
    const double nom_headroom = std::max(1.0, cfg_.max_voltage - std::fabs(cfg_.kG));
    const double cur_headroom = std::max(0.0, last_v_limit_ - std::fabs(cfg_.kG));
    const double batt_scale = ClampVal(cur_headroom / nom_headroom, 0.35, 1.0);
    const double eff_max_vel = cfg_.max_vel_deg_s * batt_scale;
    const double eff_max_accel = cfg_.max_accel_deg_s2 * batt_scale;

    double v_start = 0.0;
    if (delta * start_vel_deg_s > 0.0) {
        v_start = std::min(eff_max_vel, std::fabs(start_vel_deg_s));
    }

    profile_start_deg_ = start_pos_deg;
    target_deg_ = clamped_target;
    if (!profile_.Configure(delta, eff_max_vel, eff_max_accel, v_start, 0.0)) {
        return false;
    }

    ref_pos_ = start_pos_deg;
    ref_vel_ = (delta >= 0.0) ? v_start : -v_start;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    settle_timer_ = 0.0;
    settled_ = false;
    state_ = LiftState::Preset;
    pending_target_ = false;
    return true;
}

bool LiftAdrcCore::SetTarget(double target_deg)
{
    if (state_ == LiftState::FaultDesync || !std::isfinite(target_deg)) {
        return false;
    }

    const double clamped = ClampPosition(target_deg);
    if (!initialized_) {
        target_deg_ = clamped;
        state_ = LiftState::Preset;
        pending_target_ = true;
        settled_ = false;
        settle_timer_ = 0.0;
        return true;
    }

    const double start_pos = (state_ == LiftState::Preset) ? ref_pos_ : position_deg_;
    const double start_vel = (state_ == LiftState::Preset) ? ref_vel_ : ladrc_.velocity_estimate();
    return StartProfileFrom(start_pos, start_vel, clamped);
}

void LiftAdrcCore::SetManualVoltage(double volts)
{
    if (state_ == LiftState::FaultDesync) {
        return;
    }
    if (!std::isfinite(volts) || std::fabs(volts) < 1e-6) {
        StopHold();
        return;
    }
    manual_voltage_ = volts;
    state_ = LiftState::Manual;
    pending_target_ = false;
    settled_ = false;
    settle_timer_ = 0.0;
}

void LiftAdrcCore::StopHold()
{
    if (state_ == LiftState::FaultDesync) {
        return;
    }
    if (state_ == LiftState::IdleHold) {
        manual_voltage_ = 0.0;
        return;
    }
    target_deg_ = ClampPosition(position_deg_);
    profile_start_deg_ = target_deg_;
    ref_pos_ = target_deg_;
    ref_vel_ = 0.0;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    pending_target_ = false;
    settle_timer_ = 0.0;
    settled_ = false;
    state_ = LiftState::IdleHold;
}

void LiftAdrcCore::ClearFault()
{
    if (state_ != LiftState::FaultDesync) {
        return;
    }
    state_ = LiftState::IdleHold;
    target_deg_ = ClampPosition(position_deg_);
    profile_start_deg_ = target_deg_;
    ref_pos_ = target_deg_;
    ref_vel_ = 0.0;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    last_voltage_ = 0.0;
    last_u_ff_ = 0.0;
    settle_timer_ = 0.0;
    settled_ = false;
    pending_target_ = false;
    ladrc_.Reset(position_deg_, 0.0);
    ladrc_.SetAppliedInput(0.0);
}

double LiftAdrcCore::Update(double dt, double pos_left_deg, double pos_right_deg,
                            double voltage_limit,
                            bool has_ext_sensor, double ext_pos_deg)
{
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0 ||
        !std::isfinite(pos_left_deg) || !std::isfinite(pos_right_deg)) {
        last_voltage_ = 0.0;
        last_u_ff_ = 0.0;
        ladrc_.SetAppliedInput(0.0);
        return 0.0;
    }

    const bool use_ext = has_ext_sensor && std::isfinite(ext_pos_deg);
    const double pos_deg = use_ext ? ext_pos_deg : (0.5 * (pos_left_deg + pos_right_deg));
    desync_deg_ = std::fabs(pos_left_deg - pos_right_deg);
    position_deg_ = pos_deg;

    // 1. Latched left/right motor encoder desync safety fault
    if (state_ == LiftState::FaultDesync || desync_deg_ > cfg_.desync_deg) {
        state_ = LiftState::FaultDesync;
        last_voltage_ = 0.0;
        last_u_ff_ = 0.0;
        settled_ = false;
        settle_timer_ = 0.0;
        initialized_ = true;
        ladrc_.SetAppliedInput(0.0);
        return 0.0;
    }

    // Effective battery-aware voltage ceiling (computed before lazy profile init)
    double v_lim = cfg_.max_voltage;
    if (std::isfinite(voltage_limit) && voltage_limit > 0.0) {
        v_lim = std::min(v_lim, voltage_limit);
    }
    last_v_limit_ = v_lim;

    // 2. First-sample lazy initialization
    if (!initialized_) {
        ladrc_.Reset(pos_deg, 0.0);
        initialized_ = true;
        if (pending_target_) {
            StartProfileFrom(pos_deg, 0.0, target_deg_);
        } else if (state_ == LiftState::IdleHold) {
            target_deg_ = ClampPosition(pos_deg);
            ref_pos_ = target_deg_;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
        }
    }

    // 3. Direct manual mode (unrestricted by soft limits so L1/L2 works even without sensors/zeroing)
    //    with live ESO tracking for bumpless StopHold() handoff
    if (state_ == LiftState::Manual) {
        settled_ = false;
        settle_timer_ = 0.0;

        const double u = ClampVal(manual_voltage_, -v_lim, v_lim);
        const double v_est = ladrc_.velocity_estimate();
        target_deg_ = ClampPosition(pos_deg);
        ref_pos_ = pos_deg;
        ref_vel_ = v_est;
        ref_acc_ = 0.0;
        const double u_ff = ComputeFeedforward(pos_deg, v_est);
        ladrc_.UpdateWithFeedforward(dt, pos_deg, pos_deg, v_est, 0.0, u_ff);
        ladrc_.SetAppliedInput(u);
        last_u_ff_ = u_ff;
        last_voltage_ = u;
        return u;
    }

    // 4. Preset profiled move or IdleHold ADRC regulation
    bool profile_done = true;
    if (state_ == LiftState::Preset) {
        const QuinticState ps = profile_.Update(dt);
        profile_done = ps.done;
        if (ps.done) {
            ref_pos_ = target_deg_;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
        } else {
            ref_pos_ = ClampPosition(profile_start_deg_ + ps.position);
            ref_vel_ = ps.velocity;
            ref_acc_ = ps.acceleration;
        }
    } else {
        ref_pos_ = target_deg_;
        ref_vel_ = 0.0;
        ref_acc_ = 0.0;
    }

    // Resting passively at the bottom hard stop: suppress active voltage and clear ESO
    const bool stowed_at_bottom =
        profile_done &&
        (target_deg_ <= cfg_.min_deg + 2.0) &&
        (pos_deg <= cfg_.min_deg + 2.0);

    double u_ff = 0.0;
    double u = 0.0;
    if (stowed_at_bottom) {
        ladrc_.Reset(pos_deg, 0.0);
        ladrc_.SetAppliedInput(0.0);
    } else {
        u_ff = ComputeFeedforward(pos_deg, ref_vel_);
        u = ladrc_.UpdateWithFeedforward(dt, pos_deg, ref_pos_, ref_vel_, ref_acc_, u_ff);

        const bool at_bottom_stop = (pos_deg <= cfg_.min_deg + 0.5) && (target_deg_ <= cfg_.min_deg + 2.0);
        if (at_bottom_stop && u < 0.0) {
            u = 0.0;
        }

        u = ClampVal(u, -v_lim, v_lim);
        ladrc_.SetAppliedInput(u);
    }
    last_u_ff_ = u_ff;
    last_voltage_ = u;

    // 5. Settle detection & automatic Preset -> IdleHold transition
    if (profile_done) {
        const double pos_err = std::fabs(target_deg_ - pos_deg);
        const double vel_mag = std::fabs(ladrc_.velocity_estimate());
        if (pos_err <= cfg_.pos_tol_deg && vel_mag <= cfg_.vel_tol_deg_s) {
            settle_timer_ += dt;
            if (settle_timer_ + 1e-9 >= cfg_.settle_hold_s) {
                settled_ = true;
                if (state_ == LiftState::Preset) {
                    state_ = LiftState::IdleHold;
                }
            }
        } else {
            settle_timer_ = 0.0;
            settled_ = false;
        }
    } else {
        settle_timer_ = 0.0;
        settled_ = false;
    }

    return u;
}

double LiftAdrcCore::normalized_height() const
{
    const double span = cfg_.max_deg - cfg_.min_deg;
    if (!std::isfinite(span) || span <= 1e-6) {
        return 0.0;
    }
    return ClampVal((position_deg_ - cfg_.min_deg) / span, 0.0, 1.0);
}

// ============================================================================
// Pure-C++11 7-Stage Scoring Sequence State Machine (ScoringSequenceMacro)
// ============================================================================

LiftPreset ScoringStageLiftPreset(int stage)
{
    if (stage <= 2) return LiftPreset::Stow;
    if (stage == 3) return LiftPreset::Low;
    if (stage == 4) return LiftPreset::Mid;
    if (stage == 5) return LiftPreset::High;
    return LiftPreset::Top;
}

bool ScoringStageUsesCascade(int stage)
{
    return stage >= 3 && stage < kScoringStageCount;
}

bool ScoringStageIsScoring(int stage)
{
    return stage >= 1 && stage < kScoringStageCount;
}

namespace {

int ClampScoringStage(int stage)
{
    if (stage <= 0) return 0;
    if (stage >= kScoringStageCount - 1) return kScoringStageCount - 1;
    return stage;
}

double SanitizeDoubleTapWindow(double window_s)
{
    return (std::isfinite(window_s) && window_s > 0.0) ? window_s : 0.35;
}

double SanitizeReleaseDelay(double delay_s)
{
    return (std::isfinite(delay_s) && delay_s >= 0.0) ? delay_s : 0.15;
}

} // namespace

ScoringSequenceMacro::ScoringSequenceMacro(double double_tap_window_s, double release_delay_s)
    : double_tap_window_s_(SanitizeDoubleTapWindow(double_tap_window_s)),
      release_delay_s_(SanitizeReleaseDelay(release_delay_s)),
      current_stage_(0),
      phase_(ScoringPhase::Idle),
      prev_up_(false),
      prev_down_(false),
      prev_clamp_closed_(true),
      down_tap_armed_(false),
      down_tap_elapsed_s_(0.0),
      release_triggered_(false),
      delay_elapsed_s_(0.0),
      return_lift_after_cb_(false),
      phase_ticks_(0)
{
}

ScoringSequenceMacro ScoringSequenceMacro::FromTuning()
{
    return ScoringSequenceMacro(tuning.lift_down_double_tap_s, tuning.scoring_release_delay_s);
}

void ScoringSequenceMacro::Configure(double double_tap_window_s, double release_delay_s)
{
    double_tap_window_s_ = SanitizeDoubleTapWindow(double_tap_window_s);
    release_delay_s_ = SanitizeReleaseDelay(release_delay_s);
}

void ScoringSequenceMacro::SyncFromTuning()
{
    Configure(tuning.lift_down_double_tap_s, tuning.scoring_release_delay_s);
}

void ScoringSequenceMacro::Reset(int stage, bool up_pressed, bool down_pressed, bool clamp_closed)
{
    current_stage_ = ClampScoringStage(stage);
    phase_ = ScoringPhase::Idle;
    prev_up_ = up_pressed;
    prev_down_ = down_pressed;
    prev_clamp_closed_ = clamp_closed;
    down_tap_armed_ = false;
    down_tap_elapsed_s_ = 0.0;
    release_triggered_ = false;
    delay_elapsed_s_ = 0.0;
    return_lift_after_cb_ = false;
    phase_ticks_ = 0;
}

void ScoringSequenceMacro::OnManualOverride(bool up_pressed, bool down_pressed, bool clamp_closed)
{
    phase_ = ScoringPhase::Idle;
    prev_up_ = up_pressed;
    prev_down_ = down_pressed;
    prev_clamp_closed_ = clamp_closed;
    down_tap_armed_ = false;
    down_tap_elapsed_s_ = 0.0;
    release_triggered_ = false;
    delay_elapsed_s_ = 0.0;
    return_lift_after_cb_ = false;
    phase_ticks_ = 0;
}

ScoringCommand ScoringSequenceMacro::Update(double dt, bool up_pressed, bool down_pressed,
                                            bool clamp_closed, bool lift_settled,
                                            bool chainbar_settled, double cb_home_deg,
                                            double cb_score_deg)
{
    const double safe_dt = (std::isfinite(dt) && dt > 0.0) ? dt : 0.0;
    const double safe_cb_home = std::isfinite(cb_home_deg) ? cb_home_deg : 0.0;
    const double safe_cb_score = std::isfinite(cb_score_deg) ? cb_score_deg : 180.0;

    if (down_tap_armed_ && safe_dt > 0.0) {
        down_tap_elapsed_s_ += safe_dt;
        if (down_tap_elapsed_s_ > double_tap_window_s_) {
            down_tap_armed_ = false;
            down_tap_elapsed_s_ = 0.0;
        }
    }

    const bool up_rising = up_pressed && !prev_up_;
    const bool down_rising = down_pressed && !prev_down_;
    const bool clamp_opened = prev_clamp_closed_ && !clamp_closed;
    prev_up_ = up_pressed;
    prev_down_ = down_pressed;
    prev_clamp_closed_ = clamp_closed;

    if (up_rising && down_rising) {
        down_tap_armed_ = false;
        down_tap_elapsed_s_ = 0.0;
        return {false, ScoringStageLiftPreset(current_stage_), false, safe_cb_home,
                current_stage_, phase_, false};
    }

    if (up_rising) {
        down_tap_armed_ = false;
        down_tap_elapsed_s_ = 0.0;
        current_stage_ = ClampScoringStage(current_stage_ + 1);
        phase_ = ScoringPhase::MovingToScore;
        return_lift_after_cb_ = ScoringStageUsesCascade(current_stage_);
        release_triggered_ = false;
        delay_elapsed_s_ = 0.0;
        phase_ticks_ = 0;
        return {true, ScoringStageLiftPreset(current_stage_), true, safe_cb_score,
                current_stage_, phase_, false};
    }

    if (down_rising) {
        const int prev_stage = current_stage_;
        const ScoringPhase prev_phase = phase_;
        bool jumped = false;

        if (down_tap_armed_ && down_tap_elapsed_s_ <= double_tap_window_s_) {
            down_tap_armed_ = false;
            down_tap_elapsed_s_ = 0.0;
            current_stage_ = 0;
            jumped = true;
        } else {
            down_tap_armed_ = true;
            down_tap_elapsed_s_ = 0.0;
            current_stage_ = ClampScoringStage(current_stage_ - 1);
        }

        if (current_stage_ == 0) {
            const bool was_extended =
                (prev_phase == ScoringPhase::MovingToScore ||
                 prev_phase == ScoringPhase::WaitingForRelease ||
                 prev_phase == ScoringPhase::ReleaseDelay ||
                 prev_phase == ScoringPhase::ReturningChainbar);
            if (was_extended && prev_stage >= 3) {
                phase_ = ScoringPhase::ReturningChainbar;
                return_lift_after_cb_ = true;
                release_triggered_ = false;
                delay_elapsed_s_ = 0.0;
                phase_ticks_ = 0;
                return {false, LiftPreset::Stow, true, safe_cb_home,
                        0, phase_, jumped};
            }
            phase_ = ScoringPhase::Idle;
            return_lift_after_cb_ = false;
            release_triggered_ = false;
            delay_elapsed_s_ = 0.0;
            phase_ticks_ = 0;
            return {true, LiftPreset::Stow, true, safe_cb_home,
                    0, phase_, jumped};
        }

        phase_ = ScoringPhase::MovingToScore;
        return_lift_after_cb_ = ScoringStageUsesCascade(current_stage_);
        release_triggered_ = false;
        delay_elapsed_s_ = 0.0;
        phase_ticks_ = 0;
        return {true, ScoringStageLiftPreset(current_stage_), true, safe_cb_score,
                current_stage_, phase_, false};
    }

    switch (phase_) {
        case ScoringPhase::Idle:
            break;

        case ScoringPhase::MovingToScore:
            ++phase_ticks_;
            if (clamp_opened) {
                release_triggered_ = true;
            }
            if (phase_ticks_ > 0 && lift_settled && chainbar_settled) {
                if (release_triggered_) {
                    release_triggered_ = false;
                    delay_elapsed_s_ = 0.0;
                    if (release_delay_s_ <= 0.0) {
                        phase_ = ScoringPhase::ReturningChainbar;
                        phase_ticks_ = 0;
                        return {false, LiftPreset::Stow, true, safe_cb_home,
                                current_stage_, phase_, false};
                    }
                    phase_ = ScoringPhase::ReleaseDelay;
                    phase_ticks_ = 0;
                } else {
                    phase_ = ScoringPhase::WaitingForRelease;
                    phase_ticks_ = 0;
                }
            }
            break;

        case ScoringPhase::WaitingForRelease:
            ++phase_ticks_;
            if (release_triggered_ || clamp_opened) {
                release_triggered_ = false;
                delay_elapsed_s_ = 0.0;
                if (release_delay_s_ <= 0.0) {
                    phase_ = ScoringPhase::ReturningChainbar;
                    phase_ticks_ = 0;
                    return {false, LiftPreset::Stow, true, safe_cb_home,
                            current_stage_, phase_, false};
                }
                phase_ = ScoringPhase::ReleaseDelay;
                phase_ticks_ = 0;
            }
            break;

        case ScoringPhase::ReleaseDelay:
            ++phase_ticks_;
            delay_elapsed_s_ += safe_dt;
            if (delay_elapsed_s_ + 1e-9 >= release_delay_s_) {
                phase_ = ScoringPhase::ReturningChainbar;
                phase_ticks_ = 0;
                return {false, LiftPreset::Stow, true, safe_cb_home,
                        current_stage_, phase_, false};
            }
            break;

        case ScoringPhase::ReturningChainbar:
            ++phase_ticks_;
            if (phase_ticks_ > 0 && chainbar_settled) {
                if (return_lift_after_cb_) {
                    phase_ = ScoringPhase::ReturningLift;
                    phase_ticks_ = 0;
                    return {true, LiftPreset::Stow, false, safe_cb_home,
                            current_stage_, phase_, false};
                }
                phase_ = ScoringPhase::Idle;
                phase_ticks_ = 0;
            }
            break;

        case ScoringPhase::ReturningLift:
            ++phase_ticks_;
            if (phase_ticks_ > 0 && lift_settled) {
                phase_ = ScoringPhase::Idle;
                phase_ticks_ = 0;
            }
            break;
    }

    return {false, ScoringStageLiftPreset(current_stage_), false, safe_cb_home,
            current_stage_, phase_, false};
}

// ============================================================================
// Pure-C++11 Physics-Modeled LADRC Chainbar Controller (ChainbarController)
// ============================================================================

double DefaultChainbarPresetDeg(ChainbarPreset preset)
{
    switch (preset) {
        case ChainbarPreset::Stow:
            return std::isfinite(tuning.chainbar_home_deg) ? tuning.chainbar_home_deg : 0.0;
        case ChainbarPreset::Carry:
            return 45.0;
        case ChainbarPreset::Score:
        case ChainbarPreset::Extended:
            return std::isfinite(tuning.chainbar_score_deg) ? tuning.chainbar_score_deg : 180.0;
        default:
            return 0.0;
    }
}

namespace {

const double kChainbarDegToRad = 3.14159265358979323846 / 180.0;

ChainbarConfig SanitizeChainbarConfig(ChainbarConfig cfg)
{
    if (!std::isfinite(cfg.wc) || cfg.wc <= 0.0) cfg.wc = 4.0 / 0.30;
    if (!std::isfinite(cfg.wo) || cfg.wo <= 0.0) cfg.wo = 4.0 * cfg.wc;
    if (!std::isfinite(cfg.b0) || std::fabs(cfg.b0) <= 1e-6) cfg.b0 = 260.0;
    if (!std::isfinite(cfg.max_disturb) || cfg.max_disturb < 0.0) cfg.max_disturb = 3000.0;
    if (!std::isfinite(cfg.kG)) cfg.kG = 0.0;
    if (!std::isfinite(cfg.kS)) cfg.kS = 0.0;
    if (!std::isfinite(cfg.kV)) cfg.kV = 0.0;
    if (!std::isfinite(cfg.max_vel_deg_s) || cfg.max_vel_deg_s <= 0.0) cfg.max_vel_deg_s = 320.0;
    if (!std::isfinite(cfg.max_accel_deg_s2) || cfg.max_accel_deg_s2 <= 0.0) cfg.max_accel_deg_s2 = 900.0;
    if (!std::isfinite(cfg.min_deg)) cfg.min_deg = -30.0;
    if (!std::isfinite(cfg.max_deg) || cfg.max_deg < cfg.min_deg) cfg.max_deg = cfg.min_deg;
    if (!std::isfinite(cfg.max_voltage) || cfg.max_voltage <= 0.0) cfg.max_voltage = 10.0;
    else if (cfg.max_voltage > 12.0) cfg.max_voltage = 12.0;
    if (!std::isfinite(cfg.pos_tol_deg) || cfg.pos_tol_deg < 0.0) cfg.pos_tol_deg = 3.0;
    if (!std::isfinite(cfg.vel_tol_deg_s) || cfg.vel_tol_deg_s < 0.0) cfg.vel_tol_deg_s = 25.0;
    if (!std::isfinite(cfg.settle_hold_s) || cfg.settle_hold_s < 0.0) cfg.settle_hold_s = 0.06;
    return cfg;
}

} // namespace

ChainbarConfig::ChainbarConfig()
    : wc(4.0 / 0.30),
      wo(4.0 * (4.0 / 0.30)),
      b0(260.0),
      max_disturb(3000.0),
      kG(0.0),
      kS(0.25),
      kV(0.015),
      max_vel_deg_s(320.0),
      max_accel_deg_s2(900.0),
      min_deg(-30.0),
      max_deg(210.0),
      max_voltage(10.0),
      pos_tol_deg(3.0),
      vel_tol_deg_s(25.0),
      settle_hold_s(0.06)
{
}

ChainbarConfig ChainbarConfig::FromTuning()
{
    ChainbarConfig cfg;
    cfg.wc = (std::isfinite(tuning.chainbar_settle_time_s) && tuning.chainbar_settle_time_s > 1e-4)
                 ? tuning.chainbar_wc()
                 : (4.0 / 0.30);
    const double ratio = (std::isfinite(tuning.chainbar_eso_ratio) && tuning.chainbar_eso_ratio > 0.0)
                             ? tuning.chainbar_eso_ratio
                             : 4.0;
    cfg.wo = cfg.wc * ratio;
    cfg.b0 = (std::isfinite(tuning.chainbar_b0) && std::fabs(tuning.chainbar_b0) > 1e-6)
                 ? tuning.chainbar_b0
                 : 260.0;
    cfg.max_disturb = (std::isfinite(tuning.chainbar_max_disturb) && tuning.chainbar_max_disturb >= 0.0)
                          ? tuning.chainbar_max_disturb
                          : 3000.0;
    cfg.kG = std::isfinite(tuning.chainbar_kG) ? tuning.chainbar_kG : 0.0;
    cfg.kS = std::isfinite(tuning.chainbar_kS) ? tuning.chainbar_kS : 0.0;
    cfg.kV = std::isfinite(tuning.chainbar_kV) ? tuning.chainbar_kV : 0.0;
    cfg.max_vel_deg_s = (std::isfinite(tuning.chainbar_max_vel_deg_s) && tuning.chainbar_max_vel_deg_s > 0.0)
                            ? tuning.chainbar_max_vel_deg_s
                            : 320.0;
    cfg.max_accel_deg_s2 = (std::isfinite(tuning.chainbar_max_accel_deg_s2) && tuning.chainbar_max_accel_deg_s2 > 0.0)
                               ? tuning.chainbar_max_accel_deg_s2
                               : 900.0;
    cfg.min_deg = std::isfinite(tuning.chainbar_min_deg) ? tuning.chainbar_min_deg : -30.0;
    cfg.max_deg = (std::isfinite(tuning.chainbar_max_deg) && tuning.chainbar_max_deg >= cfg.min_deg)
                      ? tuning.chainbar_max_deg
                      : cfg.min_deg;
    const double sys_max_v = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                                 ? tuning.max_voltage
                                 : 12.0;
    const double cb_max_v = (std::isfinite(tuning.chainbar_max_voltage) && tuning.chainbar_max_voltage > 0.0)
                                ? tuning.chainbar_max_voltage
                                : 10.0;
    cfg.max_voltage = std::min(cb_max_v, sys_max_v);
    cfg.pos_tol_deg = (std::isfinite(tuning.chainbar_pos_tol_deg) && tuning.chainbar_pos_tol_deg >= 0.0)
                          ? tuning.chainbar_pos_tol_deg
                          : 3.0;
    cfg.vel_tol_deg_s = 25.0;
    cfg.settle_hold_s = 0.06;
    return SanitizeChainbarConfig(cfg);
}

ChainbarController::ChainbarController()
    : cfg_(ChainbarConfig::FromTuning()),
      ladrc_(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb),
      profile_(),
      state_(ChainbarState::IdleHold),
      position_deg_(0.0),
      target_deg_(0.0),
      profile_start_deg_(0.0),
      ref_pos_(0.0),
      ref_vel_(0.0),
      ref_acc_(0.0),
      manual_voltage_(0.0),
      last_voltage_(0.0),
      last_u_ff_(0.0),
      last_v_limit_(cfg_.max_voltage),
      settle_timer_(0.0),
      settled_(true),
      hold_brake_(true),
      initialized_(false),
      pending_target_(false)
{
    ladrc_.Reset(0.0, 0.0);
}

ChainbarController::ChainbarController(const ChainbarConfig& config)
    : cfg_(SanitizeChainbarConfig(config)),
      ladrc_(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb),
      profile_(),
      state_(ChainbarState::IdleHold),
      position_deg_(0.0),
      target_deg_(0.0),
      profile_start_deg_(0.0),
      ref_pos_(0.0),
      ref_vel_(0.0),
      ref_acc_(0.0),
      manual_voltage_(0.0),
      last_voltage_(0.0),
      last_u_ff_(0.0),
      last_v_limit_(cfg_.max_voltage),
      settle_timer_(0.0),
      settled_(true),
      hold_brake_(true),
      initialized_(false),
      pending_target_(false)
{
    ladrc_.Reset(0.0, 0.0);
}

void ChainbarController::Configure(const ChainbarConfig& config)
{
    cfg_ = SanitizeChainbarConfig(config);
    const double prev_vel = initialized_ ? ladrc_.velocity_estimate() : 0.0;
    ladrc_ = Ladrc2(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb);
    ladrc_.Reset(position_deg_, prev_vel);
    target_deg_ = ClampPosition(target_deg_);
    ref_pos_ = ClampPosition(ref_pos_);
    last_v_limit_ = cfg_.max_voltage;
}

void ChainbarController::SyncFromTuning()
{
    Configure(ChainbarConfig::FromTuning());
}

void ChainbarController::Reset(double pos_deg)
{
    const double safe_pos = std::isfinite(pos_deg) ? pos_deg : 0.0;
    position_deg_ = safe_pos;
    target_deg_ = ClampPosition(safe_pos);
    profile_start_deg_ = target_deg_;
    ref_pos_ = target_deg_;
    ref_vel_ = 0.0;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    last_voltage_ = 0.0;
    last_u_ff_ = 0.0;
    last_v_limit_ = cfg_.max_voltage;
    settle_timer_ = cfg_.settle_hold_s;
    settled_ = true;
    hold_brake_ = (std::fabs(target_deg_ - safe_pos) <= 0.5 * cfg_.pos_tol_deg);
    state_ = ChainbarState::IdleHold;
    initialized_ = true;
    pending_target_ = false;
    profile_.Reset();
    ladrc_.Reset(safe_pos, 0.0);
    ladrc_.SetAppliedInput(0.0);
}

void ChainbarController::ResetObserver(double pos_deg)
{
    const double safe_pos = std::isfinite(pos_deg) ? pos_deg : position_deg_;
    position_deg_ = safe_pos;
    last_voltage_ = 0.0;
    last_u_ff_ = 0.0;
    hold_brake_ = false;
    initialized_ = true;
    ladrc_.Reset(safe_pos, 0.0);
    ladrc_.SetAppliedInput(0.0);
    settle_timer_ = 0.0;
    settled_ = false;
}

double ChainbarController::ClampPosition(double deg) const
{
    return ClampVal(deg, cfg_.min_deg, cfg_.max_deg);
}

double ChainbarController::ComputeFeedforward(double pos_deg, double ref_vel_deg_s) const
{
    const double u_g = cfg_.kG * std::sin(pos_deg * kChainbarDegToRad);
    return u_g + ComputeFrictionAndVelFeedforward(cfg_.kS, cfg_.kV, ref_vel_deg_s);
}

bool ChainbarController::StartProfileFrom(double start_pos_deg, double start_vel_deg_s,
                                          double clamped_target)
{
    const double delta = clamped_target - start_pos_deg;
    const double batt_scale = ClampVal(last_v_limit_ / std::max(1.0, cfg_.max_voltage), 0.45, 1.0);
    const double eff_max_vel = cfg_.max_vel_deg_s * batt_scale;
    const double eff_max_accel = cfg_.max_accel_deg_s2 * batt_scale;

    double v_start = 0.0;
    if (delta * start_vel_deg_s > 0.0) {
        v_start = std::min(eff_max_vel, std::fabs(start_vel_deg_s));
    }

    profile_start_deg_ = start_pos_deg;
    target_deg_ = clamped_target;
    if (!profile_.Configure(delta, eff_max_vel, eff_max_accel, v_start, 0.0)) {
        return false;
    }

    ref_pos_ = start_pos_deg;
    ref_vel_ = (delta >= 0.0) ? v_start : -v_start;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    settle_timer_ = 0.0;
    settled_ = false;
    hold_brake_ = false;
    state_ = ChainbarState::Preset;
    pending_target_ = false;
    return true;
}

bool ChainbarController::SetTarget(double target_deg)
{
    if (!std::isfinite(target_deg)) {
        return false;
    }
    const double clamped = ClampPosition(target_deg);
    if (!initialized_) {
        target_deg_ = clamped;
        state_ = ChainbarState::Preset;
        pending_target_ = true;
        settled_ = false;
        hold_brake_ = false;
        settle_timer_ = 0.0;
        return true;
    }
    const double start_pos = (state_ == ChainbarState::Preset) ? ref_pos_ : position_deg_;
    const double start_vel = (state_ == ChainbarState::Preset) ? ref_vel_ : ladrc_.velocity_estimate();
    return StartProfileFrom(start_pos, start_vel, clamped);
}

void ChainbarController::SetManualVoltage(double volts)
{
    if (!std::isfinite(volts) || std::fabs(volts) < 1e-6) {
        StopHold();
        return;
    }
    manual_voltage_ = volts;
    state_ = ChainbarState::Manual;
    hold_brake_ = false;
    pending_target_ = false;
    settled_ = false;
    settle_timer_ = 0.0;
}

void ChainbarController::StopHold()
{
    if (state_ == ChainbarState::IdleHold) {
        manual_voltage_ = 0.0;
        return;
    }
    target_deg_ = ClampPosition(position_deg_);
    profile_start_deg_ = target_deg_;
    ref_pos_ = target_deg_;
    ref_vel_ = 0.0;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    pending_target_ = false;
    settle_timer_ = 0.0;
    settled_ = false;
    hold_brake_ = false;
    state_ = ChainbarState::IdleHold;
}

double ChainbarController::Update(double dt, double pos_deg, double voltage_limit)
{
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0 || !std::isfinite(pos_deg)) {
        last_voltage_ = 0.0;
        last_u_ff_ = 0.0;
        hold_brake_ = false;
        ladrc_.SetAppliedInput(0.0);
        return 0.0;
    }

    position_deg_ = pos_deg;

    // Effective battery-aware voltage ceiling (computed before lazy profile init)
    double v_lim = cfg_.max_voltage;
    if (std::isfinite(voltage_limit) && voltage_limit > 0.0) {
        v_lim = std::min(v_lim, voltage_limit);
    }
    last_v_limit_ = v_lim;

    if (!initialized_) {
        ladrc_.Reset(pos_deg, 0.0);
        initialized_ = true;
        if (pending_target_) {
            StartProfileFrom(pos_deg, 0.0, target_deg_);
        } else if (state_ == ChainbarState::IdleHold) {
            target_deg_ = ClampPosition(pos_deg);
            ref_pos_ = target_deg_;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
        }
    }

    if (state_ == ChainbarState::Manual) {
        settled_ = false;
        settle_timer_ = 0.0;
        hold_brake_ = false;

        // Direct open-loop manual voltage (unrestricted by soft limits so R1/R2 always works
        // even without external rotation sensors or zeroing) while tracking ESO for bumpless StopHold
        const double u = ClampVal(manual_voltage_, -v_lim, v_lim);
        const double v_est = ladrc_.velocity_estimate();
        target_deg_ = ClampPosition(pos_deg);
        ref_pos_ = pos_deg;
        ref_vel_ = v_est;
        ref_acc_ = 0.0;
        const double u_ff = ComputeFeedforward(pos_deg, v_est);
        ladrc_.UpdateWithFeedforward(dt, pos_deg, pos_deg, v_est, 0.0, u_ff);
        ladrc_.SetAppliedInput(u);
        last_u_ff_ = u_ff;
        last_voltage_ = u;
        return u;
    }

    bool profile_done = true;
    if (state_ == ChainbarState::Preset) {
        const QuinticState ps = profile_.Update(dt);
        profile_done = ps.done;
        if (ps.done) {
            ref_pos_ = target_deg_;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
        } else {
            ref_pos_ = ClampPosition(profile_start_deg_ + ps.position);
            ref_vel_ = ps.velocity;
            ref_acc_ = ps.acceleration;
        }
    } else {
        ref_pos_ = target_deg_;
        ref_vel_ = 0.0;
        ref_acc_ = 0.0;
    }

    const double u_ff = ComputeFeedforward(pos_deg, ref_vel_);
    double u = ladrc_.UpdateWithFeedforward(dt, pos_deg, ref_pos_, ref_vel_, ref_acc_, u_ff);
    if (!std::isfinite(u)) {
        u = 0.0;
    }
    u = ClampVal(u, -v_lim, v_lim);
    last_u_ff_ = u_ff;

    const double err = target_deg_ - pos_deg;
    const double vel_mag = std::fabs(ladrc_.velocity_estimate());

    if (profile_done && std::fabs(err) <= cfg_.pos_tol_deg && vel_mag <= cfg_.vel_tol_deg_s) {
        settle_timer_ += dt;
        if (settle_timer_ + 1e-9 >= cfg_.settle_hold_s) {
            settled_ = true;
            if (state_ == ChainbarState::Preset) {
                state_ = ChainbarState::IdleHold;
            }
        }
    } else {
        settle_timer_ = 0.0;
        settled_ = false;
    }

    // Engage zero-buzz passive vex::hold only when settled at unloaded rest (|u| <= 0.35 V);
    // under gravity/payload torque keep active LADRC voltage so loaded positions do not sag.
    if (state_ == ChainbarState::IdleHold &&
        settled_ &&
        std::fabs(err) <= 0.5 * cfg_.pos_tol_deg &&
        vel_mag <= cfg_.vel_tol_deg_s &&
        std::fabs(u) <= 0.35) {
        hold_brake_ = true;
        ladrc_.SetAppliedInput(0.0);
        last_voltage_ = 0.0;
        return 0.0;
    }

    hold_brake_ = false;
    ladrc_.SetAppliedInput(u);
    last_voltage_ = u;
    return u;
}

// ============================================================================
// Pure-C++11 Pneumatic Stack Clamp Helper (PneumaticClamp)
// ============================================================================

PneumaticClamp::PneumaticClamp(bool extended_is_closed)
    : extended_is_closed_(extended_is_closed),
      closed_(false)
{
}

void PneumaticClamp::Configure(bool extended_is_closed)
{
    extended_is_closed_ = extended_is_closed;
}

void PneumaticClamp::SyncFromTuning()
{
    extended_is_closed_ = tuning.clamp_extended_is_closed;
}

void PneumaticClamp::Reset(bool closed)
{
    closed_ = closed;
}

void PneumaticClamp::Close()
{
    closed_ = true;
}

void PneumaticClamp::Open()
{
    closed_ = false;
}

void PneumaticClamp::Toggle()
{
    closed_ = !closed_;
}

void PneumaticClamp::SetClosed(bool closed)
{
    closed_ = closed;
}

// ============================================================================
// V5 Hardware Subsystem Manager (#ifdef VexV5)
// ============================================================================
#ifdef VexV5

namespace {

int LiftPresetIndex(LiftPreset preset)
{
    switch (preset) {
        case LiftPreset::Stow: return 0;
        case LiftPreset::Low:  return 1;
        case LiftPreset::Mid:  return 2;
        case LiftPreset::High: return 3;
        case LiftPreset::Top:  return 4;
        default:               return 0;
    }
}

int ChainbarPresetIndex(ChainbarPreset preset)
{
    switch (preset) {
        case ChainbarPreset::Stow:     return 0;
        case ChainbarPreset::Carry:    return 1;
        case ChainbarPreset::Score:    return 2;
        case ChainbarPreset::Extended: return 3;
        default:                       return 0;
    }
}

class ScopedMutex
{
public:
    explicit ScopedMutex(vex::mutex& m) : mutex_(m) { mutex_.lock(); }
    ~ScopedMutex() { mutex_.unlock(); }
private:
    ScopedMutex(const ScopedMutex&);
    ScopedMutex& operator=(const ScopedMutex&);
    vex::mutex& mutex_;
};

const uint32_t kLoopPeriodMs = 10;
const double kMinDtSec = 0.002;
const double kMaxDtSec = 0.050;

vex::mutex g_subsys_mutex;
LiftAdrcCore g_lift;
ChainbarController g_chainbar;
PneumaticClamp g_clamp;
double g_lift_preset_deg[5] = {0.0, 180.0, 420.0, 680.0, 920.0};
double g_chainbar_preset_deg[4] = {0.0, 45.0, 180.0, 180.0};
bool g_initialized = false;
bool g_enabled = true;

std::atomic<bool> g_running(false);
std::atomic<bool> g_stop_requested(false);
std::atomic<bool> g_task_exited(true);
vex::task g_subsys_task;

double AvailableSubsystemVoltage(double supply_voltage)
{
    if (!std::isfinite(supply_voltage) || supply_voltage <= 0.0) {
        return tuning.max_voltage;
    }
    return std::min(tuning.max_voltage, supply_voltage);
}

double ReadScaledRotation(vex::rotation& rot, bool reversed, double ratio, bool& ok_out)
{
    ok_out = rot.installed();
    if (!ok_out) {
        return 0.0;
    }
    const double raw_deg = rot.position(vex::degrees);
    if (!std::isfinite(raw_deg)) {
        ok_out = false;
        return 0.0;
    }
    const double sign = reversed ? -1.0 : 1.0;
    const double scale = (std::isfinite(ratio) && std::fabs(ratio) > 1e-6) ? ratio : 1.0;
    return sign * raw_deg * scale;
}

double ReadChainbarPositionDeg(bool& has_motor_out, bool& rot_ok_out, double& rot_deg_out)
{
    const bool cb_l_ok = chainbar_left.installed();
    const bool cb_r_ok = chainbar_right.installed();
    has_motor_out = cb_l_ok || cb_r_ok;
    const double raw_cb_l = cb_l_ok ? chainbar_left.position(vex::degrees) : 0.0;
    const double raw_cb_r = cb_r_ok ? chainbar_right.position(vex::degrees) : 0.0;

    rot_deg_out = ReadScaledRotation(
        chainbar_rotation, tuning.chainbar_rotation_reversed,
        tuning.chainbar_rotation_ratio, rot_ok_out);
    if (rot_ok_out) {
        return rot_deg_out;
    }
    if (!has_motor_out) {
        return 0.0;
    }
    const double scale =
        (std::isfinite(tuning.chainbar_rotation_ratio) && std::fabs(tuning.chainbar_rotation_ratio) > 1e-6)
            ? tuning.chainbar_rotation_ratio
            : 1.0;
    return AverageInstalledMotorPair(cb_l_ok, raw_cb_l, cb_r_ok, raw_cb_r) * scale;
}

void StopAllSubsystemMotors(vex::brakeType mode)
{
    if (lift_left.installed()) {
        lift_left.stop(mode);
    }
    if (lift_right.installed()) {
        lift_right.stop(mode);
    }
    if (chainbar_left.installed()) {
        chainbar_left.stop(mode);
    }
    if (chainbar_right.installed()) {
        chainbar_right.stop(mode);
    }
}

int subsystems_task_fn()
{
    vex::timer loop_timer;
    double prev_t = loop_timer.time(vex::sec);

    while (!g_stop_requested.load()) {
        const double now_t = loop_timer.time(vex::sec);
        double dt = now_t - prev_t;
        prev_t = now_t;
        if (!std::isfinite(dt) || dt < kMinDtSec) {
            dt = 0.010;
        } else if (dt > kMaxDtSec) {
            dt = kMaxDtSec;
        }

        // Read hardware sensors outside the mutex lock (safely handling missing devices)
        const bool lift_l_ok = lift_left.installed();
        const bool lift_r_ok = lift_right.installed();
        const double raw_l = lift_l_ok ? lift_left.position(vex::degrees) : 0.0;
        const double raw_r = lift_r_ok ? lift_right.position(vex::degrees) : 0.0;
        double pos_l = 0.0;
        double pos_r = 0.0;
        const bool has_lift_motor = ResolveDualMotorPositions(
            lift_l_ok, raw_l, lift_r_ok, raw_r, pos_l, pos_r);

        bool cascade_rot_ok = false;
        const double cascade_rot_deg = ReadScaledRotation(
            cascade_rotation, tuning.cascade_rotation_reversed,
            tuning.cascade_rotation_ratio, cascade_rot_ok);

        const bool cb_l_ok = chainbar_left.installed();
        const bool cb_r_ok = chainbar_right.installed();
        bool has_cb_motor = false;
        bool chainbar_rot_ok = false;
        double chainbar_rot_deg = 0.0;
        const double chainbar_pos_deg = ReadChainbarPositionDeg(
            has_cb_motor, chainbar_rot_ok, chainbar_rot_deg);

        const double supply_v = Brain.Battery.voltage(vex::volt);
        const double v_limit = AvailableSubsystemVoltage(supply_v);

        bool enabled_now = false;
        bool lift_fault = false;
        double lift_v = 0.0;
        double chainbar_v = 0.0;
        bool chainbar_hold = false;
        bool clamp_level = false;

        {
            ScopedMutex lock(g_subsys_mutex);
            enabled_now = g_enabled;
            clamp_level = g_clamp.solenoid_level();

            if (!enabled_now) {
                const double reset_lift_pos =
                    cascade_rot_ok ? cascade_rot_deg
                                   : (has_lift_motor ? 0.5 * (pos_l + pos_r) : 0.0);
                if (!g_lift.has_desync_fault()) {
                    g_lift.Reset(reset_lift_pos);
                }
                g_chainbar.ResetObserver(chainbar_pos_deg);
            } else {
                if (has_lift_motor) {
                    lift_v = g_lift.Update(dt, pos_l, pos_r, v_limit,
                                           cascade_rot_ok, cascade_rot_deg);
                    lift_fault = g_lift.has_desync_fault();
                } else {
                    g_lift.Reset(cascade_rot_ok ? cascade_rot_deg : 0.0);
                    lift_v = 0.0;
                    lift_fault = false;
                }

                if (has_cb_motor) {
                    chainbar_v = g_chainbar.Update(dt, chainbar_pos_deg, v_limit);
                    chainbar_hold = g_chainbar.should_hold_brake();
                } else {
                    g_chainbar.Reset(chainbar_rot_ok ? chainbar_rot_deg : 0.0);
                    chainbar_v = 0.0;
                    chainbar_hold = false;
                }
            }
        }

        // Write motor & solenoid commands outside the mutex lock
        clamp_solenoid.set(clamp_level);

        if (!enabled_now) {
            StopAllSubsystemMotors(vex::coast);
        } else {
            if (lift_fault) {
                if (lift_l_ok) lift_left.stop(vex::brake);
                if (lift_r_ok) lift_right.stop(vex::brake);
            } else {
                if (lift_l_ok) lift_left.spin(vex::forward, lift_v, vex::volt);
                if (lift_r_ok) lift_right.spin(vex::forward, lift_v, vex::volt);
            }

            if (has_cb_motor) {
                if (chainbar_hold) {
                    if (cb_l_ok) chainbar_left.stop(vex::hold);
                    if (cb_r_ok) chainbar_right.stop(vex::hold);
                } else {
                    if (cb_l_ok) chainbar_left.spin(vex::forward, chainbar_v, vex::volt);
                    if (cb_r_ok) chainbar_right.spin(vex::forward, chainbar_v, vex::volt);
                }
            }
        }

        vex::this_thread::sleep_for(kLoopPeriodMs);
    }

    StopAllSubsystemMotors(vex::brake);
    g_task_exited.store(true);
    return 0;
}

} // namespace

void subsystems_init()
{
    bool cascade_rot_ok = false;
    const double cascade_rot_deg = ReadScaledRotation(
        cascade_rotation, tuning.cascade_rotation_reversed,
        tuning.cascade_rotation_ratio, cascade_rot_ok);
    const bool lift_l_ok = lift_left.installed();
    const bool lift_r_ok = lift_right.installed();
    const double pos_l = lift_l_ok ? lift_left.position(vex::degrees) : 0.0;
    const double pos_r = lift_r_ok ? lift_right.position(vex::degrees) : 0.0;
    const double init_lift_pos = cascade_rot_ok
                                     ? cascade_rot_deg
                                     : AverageInstalledMotorPair(lift_l_ok, pos_l, lift_r_ok, pos_r);

    bool has_cb_motor = false;
    bool chainbar_rot_ok = false;
    double chainbar_rot_deg = 0.0;
    const double init_chainbar_pos = ReadChainbarPositionDeg(
        has_cb_motor, chainbar_rot_ok, chainbar_rot_deg);

    bool clamp_level = false;
    {
        ScopedMutex lock(g_subsys_mutex);
        g_lift.SyncFromTuning();
        g_lift.Reset(init_lift_pos);
        g_chainbar.SyncFromTuning();
        g_chainbar.Reset(init_chainbar_pos);
        g_clamp.SyncFromTuning();
        g_clamp.Reset(false);
        clamp_level = g_clamp.solenoid_level();

        g_lift_preset_deg[0] = DefaultLiftPresetDeg(LiftPreset::Stow);
        g_lift_preset_deg[1] = DefaultLiftPresetDeg(LiftPreset::Low);
        g_lift_preset_deg[2] = DefaultLiftPresetDeg(LiftPreset::Mid);
        g_lift_preset_deg[3] = DefaultLiftPresetDeg(LiftPreset::High);
        g_lift_preset_deg[4] = DefaultLiftPresetDeg(LiftPreset::Top);

        g_chainbar_preset_deg[0] = DefaultChainbarPresetDeg(ChainbarPreset::Stow);
        g_chainbar_preset_deg[1] = DefaultChainbarPresetDeg(ChainbarPreset::Carry);
        g_chainbar_preset_deg[2] = DefaultChainbarPresetDeg(ChainbarPreset::Score);
        g_chainbar_preset_deg[3] = DefaultChainbarPresetDeg(ChainbarPreset::Extended);

        g_enabled = true;
        g_initialized = true;
    }

    clamp_solenoid.set(clamp_level);
}

void subsystems_start()
{
    if (g_running.load()) {
        return;
    }

    bool needs_init = false;
    {
        ScopedMutex lock(g_subsys_mutex);
        needs_init = !g_initialized;
    }
    if (needs_init) {
        subsystems_init();
    }

    g_stop_requested.store(false);
    g_task_exited.store(false);
    g_running.store(true);
    g_subsys_task = vex::task(subsystems_task_fn);
}

void subsystems_stop()
{
    if (!g_running.load()) {
        StopAllSubsystemMotors(vex::brake);
        return;
    }

    g_stop_requested.store(true);
    for (int i = 0; i < 25 && !g_task_exited.load(); ++i) {
        vex::this_thread::sleep_for(10);
    }
    if (!g_task_exited.load()) {
        g_subsys_task.stop();
        g_task_exited.store(true);
    }
    g_running.store(false);
    StopAllSubsystemMotors(vex::brake);
}

void subsystems_set_enabled(bool enabled)
{
    ScopedMutex lock(g_subsys_mutex);
    g_enabled = enabled;
}

bool subsystems_is_enabled()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_enabled;
}

bool subsystems_is_running()
{
    return g_running.load();
}

void subsystems_zero_lift()
{
    ScopedMutex lock(g_subsys_mutex);
    if (lift_left.installed()) {
        lift_left.setPosition(0.0, vex::degrees);
    }
    if (lift_right.installed()) {
        lift_right.setPosition(0.0, vex::degrees);
    }
    if (cascade_rotation.installed()) {
        cascade_rotation.setPosition(0.0, vex::degrees);
    }
    g_lift.Reset(0.0);
}

void subsystems_zero_chainbar()
{
    ScopedMutex lock(g_subsys_mutex);
    if (chainbar_left.installed()) {
        chainbar_left.setPosition(0.0, vex::degrees);
    }
    if (chainbar_right.installed()) {
        chainbar_right.setPosition(0.0, vex::degrees);
    }
    if (chainbar_rotation.installed()) {
        chainbar_rotation.setPosition(0.0, vex::degrees);
    }
    g_chainbar.Reset(0.0);
}

void lift_set_preset_deg(LiftPreset preset, double deg)
{
    if (!std::isfinite(deg)) {
        return;
    }
    ScopedMutex lock(g_subsys_mutex);
    g_lift_preset_deg[LiftPresetIndex(preset)] = ClampVal(deg, tuning.lift_min_deg, tuning.lift_max_deg);
}

double lift_get_preset_deg(LiftPreset preset)
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift_preset_deg[LiftPresetIndex(preset)];
}

bool lift_to(LiftPreset preset)
{
    if (!lift_left.installed() && !lift_right.installed()) {
        return true;
    }
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.SetTarget(g_lift_preset_deg[LiftPresetIndex(preset)]);
}

bool lift_to_stage(int stage)
{
    return lift_to(LiftPresetFromStage(stage));
}

bool lift_to_deg(double deg)
{
    if (!lift_left.installed() && !lift_right.installed()) {
        return std::isfinite(deg);
    }
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.SetTarget(deg);
}

void lift_manual_voltage(double volts)
{
    ScopedMutex lock(g_subsys_mutex);
    g_lift.SetManualVoltage(volts);
}

void lift_stop_hold()
{
    ScopedMutex lock(g_subsys_mutex);
    g_lift.StopHold();
}

double lift_position_deg()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.position_deg();
}

double lift_target_deg()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.target_deg();
}

double lift_last_voltage()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.last_voltage();
}

double lift_disturbance()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.disturbance();
}

double lift_normalized_height()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.normalized_height();
}

LiftState lift_state()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.state();
}

bool lift_is_settled()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.is_settled();
}

bool lift_has_desync_fault()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.has_desync_fault();
}

void lift_clear_fault()
{
    ScopedMutex lock(g_subsys_mutex);
    g_lift.ClearFault();
}

void chainbar_set_preset_deg(ChainbarPreset preset, double deg)
{
    if (!std::isfinite(deg)) {
        return;
    }
    ScopedMutex lock(g_subsys_mutex);
    g_chainbar_preset_deg[ChainbarPresetIndex(preset)] = ClampVal(deg, tuning.chainbar_min_deg, tuning.chainbar_max_deg);
}

double chainbar_get_preset_deg(ChainbarPreset preset)
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar_preset_deg[ChainbarPresetIndex(preset)];
}

bool chainbar_to(ChainbarPreset preset)
{
    if (!chainbar_left.installed() && !chainbar_right.installed()) {
        return true;
    }
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.SetTarget(g_chainbar_preset_deg[ChainbarPresetIndex(preset)]);
}

bool chainbar_to_deg(double deg)
{
    if (!chainbar_left.installed() && !chainbar_right.installed()) {
        return std::isfinite(deg);
    }
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.SetTarget(deg);
}

void chainbar_manual_voltage(double volts)
{
    ScopedMutex lock(g_subsys_mutex);
    g_chainbar.SetManualVoltage(volts);
}

void chainbar_stop_hold()
{
    ScopedMutex lock(g_subsys_mutex);
    g_chainbar.StopHold();
}

void chainbar_spin(double volts)
{
    chainbar_manual_voltage(volts);
}

void chainbar_spin_pct(double pct)
{
    if (!std::isfinite(pct)) {
        chainbar_manual_voltage(0.0);
        return;
    }
    const double clamped_pct = ClampVal(pct, -100.0, 100.0);
    const double max_v = (std::isfinite(tuning.chainbar_max_voltage) && tuning.chainbar_max_voltage > 0.0)
                             ? tuning.chainbar_max_voltage
                             : 10.0;
    chainbar_manual_voltage((clamped_pct / 100.0) * max_v);
}

void chainbar_stop()
{
    chainbar_stop_hold();
}

bool chainbar_to_home()
{
    const double home_deg = std::isfinite(tuning.chainbar_home_deg) ? tuning.chainbar_home_deg : 0.0;
    return chainbar_to_deg(home_deg);
}

bool chainbar_to_score()
{
    const double score_deg = std::isfinite(tuning.chainbar_score_deg) ? tuning.chainbar_score_deg : 180.0;
    return chainbar_to_deg(score_deg);
}

double chainbar_position_deg()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.position_deg();
}

double chainbar_target_deg()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.target_deg();
}

double chainbar_last_voltage()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.last_voltage();
}

double chainbar_disturbance()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.disturbance();
}

ChainbarState chainbar_state()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.state();
}

bool chainbar_is_settled()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.is_settled();
}

void clamp_close()
{
    bool level = false;
    {
        ScopedMutex lock(g_subsys_mutex);
        g_clamp.Close();
        level = g_clamp.solenoid_level();
    }
    clamp_solenoid.set(level);
}

void clamp_open()
{
    bool level = false;
    {
        ScopedMutex lock(g_subsys_mutex);
        g_clamp.Open();
        level = g_clamp.solenoid_level();
    }
    clamp_solenoid.set(level);
}

void clamp_toggle()
{
    bool level = false;
    {
        ScopedMutex lock(g_subsys_mutex);
        g_clamp.Toggle();
        level = g_clamp.solenoid_level();
    }
    clamp_solenoid.set(level);
}

void clamp_set(bool closed)
{
    bool level = false;
    {
        ScopedMutex lock(g_subsys_mutex);
        g_clamp.SetClosed(closed);
        level = g_clamp.solenoid_level();
    }
    clamp_solenoid.set(level);
}

bool clamp_is_closed()
{
    ScopedMutex lock(g_subsys_mutex);
    return g_clamp.is_closed();
}

#endif // VexV5
