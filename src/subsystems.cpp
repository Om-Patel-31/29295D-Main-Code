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

double DefaultLiftPresetDeg(LiftPreset preset)
{
    switch (preset) {
        case LiftPreset::Stow: return 0.0;
        case LiftPreset::Low:  return 180.0;
        case LiftPreset::Mid:  return 420.0;
        case LiftPreset::High: return 680.0;
        default:               return 0.0;
    }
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
      max_deg(720.0),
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
    double v_start = 0.0;
    if (delta * start_vel_deg_s > 0.0) {
        v_start = std::min(cfg_.max_vel_deg_s, std::fabs(start_vel_deg_s));
    }

    profile_start_deg_ = start_pos_deg;
    target_deg_ = clamped_target;
    if (!profile_.Configure(delta, cfg_.max_vel_deg_s, cfg_.max_accel_deg_s2, v_start, 0.0)) {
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

    // Effective battery-aware voltage ceiling
    double v_lim = cfg_.max_voltage;
    if (std::isfinite(voltage_limit) && voltage_limit > 0.0) {
        v_lim = std::min(v_lim, voltage_limit);
    }

    // 3. Manual mode with soft-limit protection and live ESO tracking
    if (state_ == LiftState::Manual) {
        settled_ = false;
        settle_timer_ = 0.0;

        if (pos_deg >= cfg_.max_deg && manual_voltage_ > 0.0) {
            target_deg_ = cfg_.max_deg;
            ref_pos_ = cfg_.max_deg;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
            const double u_ff = ComputeFeedforward(pos_deg, 0.0);
            double u = ladrc_.UpdateWithFeedforward(dt, pos_deg, ref_pos_, 0.0, 0.0, u_ff);
            u = ClampVal(u, -v_lim, v_lim);
            ladrc_.SetAppliedInput(u);
            last_u_ff_ = u_ff;
            last_voltage_ = u;
            return u;
        }

        if (pos_deg <= cfg_.min_deg && manual_voltage_ < 0.0) {
            target_deg_ = cfg_.min_deg;
            ref_pos_ = cfg_.min_deg;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
            ladrc_.UpdateWithFeedforward(dt, pos_deg, ref_pos_, 0.0, 0.0, 0.0);
            ladrc_.SetAppliedInput(0.0);
            last_u_ff_ = 0.0;
            last_voltage_ = 0.0;
            return 0.0;
        }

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
// Pure-C++11 Chainbar ADRC Controller (ChainbarAdrcCore)
// ============================================================================

double DefaultChainbarPresetDeg(ChainbarPreset preset)
{
    switch (preset) {
        case ChainbarPreset::Stow:     return 0.0;
        case ChainbarPreset::Carry:    return 45.0;
        case ChainbarPreset::Score:    return 135.0;
        case ChainbarPreset::Extended: return 180.0;
        default:                       return 0.0;
    }
}

namespace {

ChainbarConfig SanitizeChainbarConfig(ChainbarConfig cfg)
{
    if (!std::isfinite(cfg.wc) || cfg.wc <= 0.0) cfg.wc = 4.0 / 0.30;
    if (!std::isfinite(cfg.wo) || cfg.wo <= 0.0) cfg.wo = 4.0 * cfg.wc;
    if (!std::isfinite(cfg.b0) || std::fabs(cfg.b0) <= 1e-6) cfg.b0 = 260.0;
    if (!std::isfinite(cfg.max_disturb) || cfg.max_disturb < 0.0) cfg.max_disturb = 3000.0;
    if (!std::isfinite(cfg.kG)) cfg.kG = 0.0;
    if (!std::isfinite(cfg.kS)) cfg.kS = 0.0;
    if (!std::isfinite(cfg.kV)) cfg.kV = 0.0;
    if (!std::isfinite(cfg.max_vel_deg_s) || cfg.max_vel_deg_s <= 0.0) cfg.max_vel_deg_s = 300.0;
    if (!std::isfinite(cfg.max_accel_deg_s2) || cfg.max_accel_deg_s2 <= 0.0) cfg.max_accel_deg_s2 = 800.0;
    if (!std::isfinite(cfg.min_deg)) cfg.min_deg = -30.0;
    if (!std::isfinite(cfg.max_deg) || cfg.max_deg < cfg.min_deg) cfg.max_deg = cfg.min_deg;
    if (!std::isfinite(cfg.max_voltage) || cfg.max_voltage <= 0.0) cfg.max_voltage = 12.0;
    else if (cfg.max_voltage > 12.0) cfg.max_voltage = 12.0;
    if (!std::isfinite(cfg.pos_tol_deg) || cfg.pos_tol_deg < 0.0) cfg.pos_tol_deg = 2.0;
    if (!std::isfinite(cfg.vel_tol_deg_s) || cfg.vel_tol_deg_s < 0.0) cfg.vel_tol_deg_s = 15.0;
    if (!std::isfinite(cfg.settle_hold_s) || cfg.settle_hold_s < 0.0) cfg.settle_hold_s = 0.08;
    return cfg;
}

} // namespace

ChainbarConfig::ChainbarConfig()
    : wc(4.0 / 0.30),
      wo(4.0 * (4.0 / 0.30)),
      b0(260.0),
      max_disturb(3000.0),
      kG(0.0),
      kS(0.3),
      kV(0.015),
      max_vel_deg_s(300.0),
      max_accel_deg_s2(800.0),
      min_deg(-30.0),
      max_deg(240.0),
      max_voltage(12.0),
      pos_tol_deg(2.0),
      vel_tol_deg_s(15.0),
      settle_hold_s(0.08)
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
                            : 300.0;
    cfg.max_accel_deg_s2 = (std::isfinite(tuning.chainbar_max_accel_deg_s2) && tuning.chainbar_max_accel_deg_s2 > 0.0)
                               ? tuning.chainbar_max_accel_deg_s2
                               : 800.0;
    cfg.min_deg = std::isfinite(tuning.chainbar_min_deg) ? tuning.chainbar_min_deg : -30.0;
    cfg.max_deg = (std::isfinite(tuning.chainbar_max_deg) && tuning.chainbar_max_deg >= cfg.min_deg)
                      ? tuning.chainbar_max_deg
                      : cfg.min_deg;
    const double sys_max_v = (std::isfinite(tuning.max_voltage) && tuning.max_voltage > 0.0)
                                 ? tuning.max_voltage
                                 : 12.0;
    const double cb_max_v = (std::isfinite(tuning.chainbar_max_voltage) && tuning.chainbar_max_voltage > 0.0)
                                ? tuning.chainbar_max_voltage
                                : 12.0;
    cfg.max_voltage = std::min(cb_max_v, sys_max_v);
    cfg.pos_tol_deg = 2.0;
    cfg.vel_tol_deg_s = 15.0;
    cfg.settle_hold_s = 0.08;
    return SanitizeChainbarConfig(cfg);
}

ChainbarAdrcCore::ChainbarAdrcCore()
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
      settle_timer_(0.0),
      settled_(true),
      initialized_(false),
      pending_target_(false)
{
    ladrc_.Reset(0.0, 0.0);
}

ChainbarAdrcCore::ChainbarAdrcCore(const ChainbarConfig& config)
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
      settle_timer_(0.0),
      settled_(true),
      initialized_(false),
      pending_target_(false)
{
    ladrc_.Reset(0.0, 0.0);
}

void ChainbarAdrcCore::Configure(const ChainbarConfig& config)
{
    cfg_ = SanitizeChainbarConfig(config);
    const double prev_vel = initialized_ ? ladrc_.velocity_estimate() : 0.0;
    ladrc_ = Ladrc2(cfg_.wc, cfg_.b0, cfg_.wo, cfg_.max_disturb);
    ladrc_.Reset(position_deg_, prev_vel);
    target_deg_ = ClampPosition(target_deg_);
    ref_pos_ = ClampPosition(ref_pos_);
}

void ChainbarAdrcCore::SyncFromTuning()
{
    Configure(ChainbarConfig::FromTuning());
}

void ChainbarAdrcCore::Reset(double pos_deg)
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
    settle_timer_ = cfg_.settle_hold_s;
    settled_ = true;
    state_ = ChainbarState::IdleHold;
    initialized_ = true;
    pending_target_ = false;
    profile_.Reset();
    ladrc_.Reset(safe_pos, 0.0);
    ladrc_.SetAppliedInput(0.0);
}

void ChainbarAdrcCore::ResetObserver(double pos_deg)
{
    const double safe_pos = std::isfinite(pos_deg) ? pos_deg : position_deg_;
    position_deg_ = safe_pos;
    last_voltage_ = 0.0;
    last_u_ff_ = 0.0;
    initialized_ = true;
    ladrc_.Reset(safe_pos, 0.0);
    ladrc_.SetAppliedInput(0.0);
    settle_timer_ = 0.0;
    settled_ = false;
}

double ChainbarAdrcCore::ClampPosition(double deg) const
{
    return ClampVal(deg, cfg_.min_deg, cfg_.max_deg);
}

double ChainbarAdrcCore::ComputeFeedforward(double ref_vel_deg_s) const
{
    return cfg_.kG + ComputeFrictionAndVelFeedforward(cfg_.kS, cfg_.kV, ref_vel_deg_s);
}

bool ChainbarAdrcCore::StartProfileFrom(double start_pos_deg, double start_vel_deg_s,
                                        double clamped_target)
{
    const double delta = clamped_target - start_pos_deg;
    double v_start = 0.0;
    if (delta * start_vel_deg_s > 0.0) {
        v_start = std::min(cfg_.max_vel_deg_s, std::fabs(start_vel_deg_s));
    }

    profile_start_deg_ = start_pos_deg;
    target_deg_ = clamped_target;
    if (!profile_.Configure(delta, cfg_.max_vel_deg_s, cfg_.max_accel_deg_s2, v_start, 0.0)) {
        return false;
    }

    ref_pos_ = start_pos_deg;
    ref_vel_ = (delta >= 0.0) ? v_start : -v_start;
    ref_acc_ = 0.0;
    manual_voltage_ = 0.0;
    settle_timer_ = 0.0;
    settled_ = false;
    state_ = ChainbarState::Preset;
    pending_target_ = false;
    return true;
}

bool ChainbarAdrcCore::SetTarget(double target_deg)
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
        settle_timer_ = 0.0;
        return true;
    }
    const double start_pos = (state_ == ChainbarState::Preset) ? ref_pos_ : position_deg_;
    const double start_vel = (state_ == ChainbarState::Preset) ? ref_vel_ : ladrc_.velocity_estimate();
    return StartProfileFrom(start_pos, start_vel, clamped);
}

void ChainbarAdrcCore::SetManualVoltage(double volts)
{
    if (!std::isfinite(volts) || std::fabs(volts) < 1e-6) {
        StopHold();
        return;
    }
    manual_voltage_ = volts;
    state_ = ChainbarState::Manual;
    pending_target_ = false;
    settled_ = false;
    settle_timer_ = 0.0;
}

void ChainbarAdrcCore::StopHold()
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
    state_ = ChainbarState::IdleHold;
}

double ChainbarAdrcCore::Update(double dt, double pos_deg, double voltage_limit)
{
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0 || !std::isfinite(pos_deg)) {
        last_voltage_ = 0.0;
        last_u_ff_ = 0.0;
        ladrc_.SetAppliedInput(0.0);
        return 0.0;
    }

    position_deg_ = pos_deg;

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

    double v_lim = cfg_.max_voltage;
    if (std::isfinite(voltage_limit) && voltage_limit > 0.0) {
        v_lim = std::min(v_lim, voltage_limit);
    }

    if (state_ == ChainbarState::Manual) {
        settled_ = false;
        settle_timer_ = 0.0;

        if ((pos_deg >= cfg_.max_deg && manual_voltage_ > 0.0) ||
            (pos_deg <= cfg_.min_deg && manual_voltage_ < 0.0)) {
            const double limit_pos = (manual_voltage_ > 0.0) ? cfg_.max_deg : cfg_.min_deg;
            target_deg_ = limit_pos;
            ref_pos_ = limit_pos;
            ref_vel_ = 0.0;
            ref_acc_ = 0.0;
            const double u_ff = ComputeFeedforward(0.0);
            double u = ladrc_.UpdateWithFeedforward(dt, pos_deg, ref_pos_, 0.0, 0.0, u_ff);
            u = ClampVal(u, -v_lim, v_lim);
            ladrc_.SetAppliedInput(u);
            last_u_ff_ = u_ff;
            last_voltage_ = u;
            return u;
        }

        const double u = ClampVal(manual_voltage_, -v_lim, v_lim);
        const double v_est = ladrc_.velocity_estimate();
        target_deg_ = ClampPosition(pos_deg);
        ref_pos_ = pos_deg;
        ref_vel_ = v_est;
        ref_acc_ = 0.0;
        const double u_ff = ComputeFeedforward(v_est);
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

    const double u_ff = ComputeFeedforward(ref_vel_);
    double u = ladrc_.UpdateWithFeedforward(dt, pos_deg, ref_pos_, ref_vel_, ref_acc_, u_ff);
    if (!std::isfinite(u)) {
        u = 0.0;
    }
    u = ClampVal(u, -v_lim, v_lim);
    ladrc_.SetAppliedInput(u);
    last_u_ff_ = u_ff;
    last_voltage_ = u;

    if (profile_done) {
        const double pos_err = std::fabs(target_deg_ - pos_deg);
        const double vel_mag = std::fabs(ladrc_.velocity_estimate());
        if (pos_err <= cfg_.pos_tol_deg && vel_mag <= cfg_.vel_tol_deg_s) {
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
    } else {
        settle_timer_ = 0.0;
        settled_ = false;
    }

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
ChainbarAdrcCore g_chainbar;
PneumaticClamp g_clamp;
double g_lift_preset_deg[4] = {0.0, 180.0, 420.0, 680.0};
double g_chainbar_preset_deg[4] = {0.0, 45.0, 135.0, 180.0};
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

void StopAllSubsystemMotors(vex::brakeType mode)
{
    lift_left.stop(mode);
    lift_right.stop(mode);
    chainbar.stop(mode);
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

        // Read hardware sensors outside the mutex lock
        const double pos_l = lift_left.position(vex::degrees);
        const double pos_r = lift_right.position(vex::degrees);
        bool cascade_rot_ok = false;
        const double cascade_rot_deg = ReadScaledRotation(
            cascade_rotation, tuning.cascade_rotation_reversed,
            tuning.cascade_rotation_ratio, cascade_rot_ok);

        bool chainbar_rot_ok = false;
        const double chainbar_rot_deg = ReadScaledRotation(
            chainbar_rotation, tuning.chainbar_rotation_reversed,
            tuning.chainbar_rotation_ratio, chainbar_rot_ok);
        const double chainbar_pos_deg = chainbar_rot_ok
                                            ? chainbar_rot_deg
                                            : chainbar.position(vex::degrees);

        const double supply_v = Brain.Battery.voltage(vex::volt);
        const double v_limit = AvailableSubsystemVoltage(supply_v);

        bool enabled_now = false;
        bool lift_fault = false;
        double lift_v = 0.0;
        double chainbar_v = 0.0;
        bool clamp_level = false;

        {
            ScopedMutex lock(g_subsys_mutex);
            enabled_now = g_enabled;
            clamp_level = g_clamp.solenoid_level();

            if (!enabled_now) {
                const double reset_lift_pos = cascade_rot_ok ? cascade_rot_deg : (0.5 * (pos_l + pos_r));
                if (!g_lift.has_desync_fault()) {
                    g_lift.Reset(reset_lift_pos);
                }
                g_chainbar.ResetObserver(chainbar_pos_deg);
            } else {
                lift_v = g_lift.Update(dt, pos_l, pos_r, v_limit,
                                       cascade_rot_ok, cascade_rot_deg);
                lift_fault = g_lift.has_desync_fault();
                chainbar_v = g_chainbar.Update(dt, chainbar_pos_deg, v_limit);
            }
        }

        // Write motor & solenoid commands outside the mutex lock
        clamp_solenoid.set(clamp_level);

        if (!enabled_now) {
            StopAllSubsystemMotors(vex::coast);
        } else {
            if (lift_fault) {
                lift_left.stop(vex::brake);
                lift_right.stop(vex::brake);
            } else {
                lift_left.spin(vex::forward, lift_v, vex::volt);
                lift_right.spin(vex::forward, lift_v, vex::volt);
            }

            chainbar.spin(vex::forward, chainbar_v, vex::volt);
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
    const double pos_l = lift_left.position(vex::degrees);
    const double pos_r = lift_right.position(vex::degrees);
    const double init_lift_pos = cascade_rot_ok ? cascade_rot_deg : (0.5 * (pos_l + pos_r));

    bool chainbar_rot_ok = false;
    const double chainbar_rot_deg = ReadScaledRotation(
        chainbar_rotation, tuning.chainbar_rotation_reversed,
        tuning.chainbar_rotation_ratio, chainbar_rot_ok);
    const double init_chainbar_pos = chainbar_rot_ok
                                         ? chainbar_rot_deg
                                         : chainbar.position(vex::degrees);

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
    lift_left.setPosition(0.0, vex::degrees);
    lift_right.setPosition(0.0, vex::degrees);
    if (cascade_rotation.installed()) {
        cascade_rotation.setPosition(0.0, vex::degrees);
    }
    g_lift.Reset(0.0);
}

void subsystems_zero_chainbar()
{
    ScopedMutex lock(g_subsys_mutex);
    chainbar.setPosition(0.0, vex::degrees);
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
    ScopedMutex lock(g_subsys_mutex);
    return g_lift.SetTarget(g_lift_preset_deg[LiftPresetIndex(preset)]);
}

bool lift_to_deg(double deg)
{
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
    ScopedMutex lock(g_subsys_mutex);
    return g_chainbar.SetTarget(g_chainbar_preset_deg[ChainbarPresetIndex(preset)]);
}

bool chainbar_to_deg(double deg)
{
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
