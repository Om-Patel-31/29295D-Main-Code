#include "bezier.h"
#include "drive_controller.h"
#include "drivetrain.h"
#include "ladrc2.h"
#include "localization.h"
#include "odometry.h"
#include "quintic.h"
#include "subsystems.h"
#include "telemetry.h"
#include "tuning.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

const double kPi = 3.14159265358979323846;
const double kDegToRad = kPi / 180.0;
const double kMmPerIn = 25.4;

int g_checks_passed = 0;

bool near(double a, double b, double eps)
{
    return std::fabs(a - b) <= eps;
}

void check(bool condition, const char* message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::abort();
    }
    ++g_checks_passed;
}

// Restores global `tuning` on scope exit so tests cannot pollute one another.
struct TuningGuard
{
    RobotTuning saved;
    TuningGuard() : saved(tuning) {}
    ~TuningGuard() { tuning = saved; }
};

// ============================================================================
// 1. Core Safety, Bezier & Trajectory Profile Tests
// ============================================================================

void test_safety()
{
    check(!ValidateQuinticLimits(10.0, 0.0, 4.0, 12.0), "zero b0 rejected");
    check(!ValidateQuinticLimits(10.0, -1.0, 4.0, 12.0), "negative b0 rejected");
    check(ValidateQuinticLimits(50.0, 10.0, 4.0, 12.0), "valid limits accepted");
    check(!ValidateQuinticLimits(100.0, 1.0, 4.0, 12.0), "headroom failure rejected");
}

void test_bezier()
{
    BezierPath path;
    check(path.Configure(600.0, 300.0, 0.4, 300.0), "bezier configuration");
    check(near(path.PointAt(0.0).x, 0.0, 1e-9) &&
          near(path.PointAt(0.0).y, 0.0, 1e-9), "bezier start");
    const Point2 end = path.PointAt(path.length());
    check(near(end.x, 600.0, 1e-9) && near(end.y, 300.0, 1e-9), "bezier end");
    check(near(path.HeadingAt(path.length()), 0.4, 1e-9), "bezier end heading");
    check(path.max_curvature() <= 1.0 / 300.0 + 1e-6, "curvature limit");
    check(std::isfinite(path.HeadingAt(path.length())), "finite end heading");

    BezierPath impossible;
    check(!impossible.Configure(1.0, 1000.0, 0.0, 0.001),
          "infeasible curvature reports failure");
}

void test_quintic_and_trapezoidal_profiles()
{
    QuinticProfile cruise;
    check(cruise.Configure(3000.0, 600.0, 300.0), "quintic profile configuration");
    const double T = cruise.duration();
    check(T > 0.0, "quintic positive duration");

    const QuinticState s_start = cruise.Sample(0.0);
    check(near(s_start.position, 0.0, 1e-9), "quintic start position zero");
    check(near(s_start.velocity, 0.0, 1e-9), "quintic start velocity zero");
    check(near(s_start.acceleration, 0.0, 1e-9), "quintic start acceleration zero");

    double last_pos = 0.0;
    for (int i = 0; i <= 2000; ++i) {
        const double t = T * i / 2000.0;
        const QuinticState q = cruise.Sample(t);
        check(q.position >= last_pos - 1e-8, "quintic position monotonic");
        check(std::fabs(q.velocity) <= 600.0 + 1e-7, "quintic velocity bound");
        check(std::fabs(q.acceleration) <= 300.0 + 1e-7, "quintic acceleration bound");
        last_pos = q.position;
    }

    const QuinticState s_end = cruise.Sample(T + 1.0);
    check(near(s_end.position, 3000.0, 1e-9), "quintic final position exact");
    check(near(s_end.velocity, 0.0, 1e-9), "quintic final velocity zero");
    check(near(s_end.acceleration, 0.0, 1e-9), "quintic final acceleration zero");
    check(s_end.done, "quintic final state marked done");

    // Trapezoidal profile with non-zero boundary velocities (chaining)
    TrapezoidalProfile trap;
    check(trap.Configure(1000.0, 500.0, 400.0, 100.0, 200.0), "trapezoidal chained config");
    check(trap.duration() > 0.0, "trapezoidal positive duration");
    check(near(trap.Sample(0.0).velocity, 100.0, 1e-6), "trapezoidal v_start exact");
    const QuinticState trap_end = trap.Sample(trap.duration());
    check(near(trap_end.position, 1000.0, 1e-6), "trapezoidal final pos exact");
    check(near(trap_end.velocity, 200.0, 1e-6), "trapezoidal v_end exact");
    check(trap_end.done, "trapezoidal done flag");
}

// ============================================================================
// 2. Tier 0 #1 & Tier 1 #1: Odometry vertical_valid & 5225A Arc Compensation
// ============================================================================

void test_odometry_tracking_and_arc_offset()
{
    TuningGuard guard;
    tuning.use_parallel_tracking_wheel = true;
    tuning.parallel_tracking_offset_in = 0.0;

    // Basic forward motion + NaN immunity
    {
        Odometry odom;
        OdometryMeasurement m(0.0, 0.0, 0.0, 0.0, 0.0, true);
        odom.Reset(m, 0.0);
        m.left_mm = 100.0;
        m.right_mm = 100.0;
        m.vertical_mm = 100.0;
        m.inertial_heading = 0.1;
        const Pose2 pose = odom.Update(1.0, m);
        check(std::isfinite(pose.x) && std::isfinite(pose.y), "odometry finite");
        check(pose.x > 95.0 && pose.x < 105.0, "odometry forward motion");

        const Pose2 before_invalid = odom.pose();
        m.vertical_mm = std::numeric_limits<double>::quiet_NaN();
        const Pose2 after_invalid = odom.Update(1.0, m);
        check(after_invalid.x == before_invalid.x &&
              after_invalid.y == before_invalid.y &&
              after_invalid.heading == before_invalid.heading,
              "non-finite odometry leaves pose unchanged");
    }

    // Tier 0 #1: Wall stall (drive wheels spin +200 mm, tracking wheel stays 0)
    {
        Odometry odom;
        OdometryMeasurement m(0.0, 0.0, 0.0, 0.0, 0.0, true);
        odom.Reset(m, 0.0);
        m.left_mm = 200.0;
        m.right_mm = 200.0;
        m.vertical_mm = 0.0;
        m.vertical_valid = true;
        const Pose2 p = odom.Update(0.05, m);
        check(near(p.x, 0.0, 1e-9) && near(p.y, 0.0, 1e-9),
              "wall stall trusts tracking wheel unconditionally");
    }

    // Tier 0 #1: Reverse-push sign-flip immunity (drive +150 mm, tracking pushed -80 mm)
    {
        Odometry odom;
        OdometryMeasurement m(0.0, 0.0, 0.0, 0.0, 0.0, true);
        odom.Reset(m, 0.0);
        m.left_mm = 150.0;
        m.right_mm = 150.0;
        m.vertical_mm = -80.0;
        m.vertical_valid = true;
        const Pose2 p = odom.Update(0.05, m);
        check(near(p.x, -80.0, 1e-9) && near(p.y, 0.0, 1e-9),
              "reverse push does not flip tracking sign or fall back");
    }

    // Tier 0 #1: Unplugged fallback when vertical_valid == false (even if vertical_mm is NaN)
    {
        Odometry odom;
        OdometryMeasurement m(0.0, 0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, false);
        odom.Reset(m, 0.0);
        m.left_mm = 120.0;
        m.right_mm = 120.0;
        const Pose2 p = odom.Update(0.05, m);
        check(near(p.x, 120.0, 1e-9) && near(p.y, 0.0, 1e-9),
              "invalid vertical sensor cleanly falls back to drive encoders");
    }

    // Tier 1 #1: 5225A arc chord offset compensation (pure spin in place with s_V ≠ 0)
    {
        tuning.parallel_tracking_offset_in = 2.0; // s_V = +50.8 mm
        const double s_v_mm = tuning.parallel_tracking_offset_mm();
        const double dtheta = 0.5 * kPi; // 90° CW turn

        // Pure rotation in place: dv + s_V · Δθ = 0 ⇒ dv = −s_V · Δθ
        Odometry spin_odom;
        OdometryMeasurement m(0.0, 0.0, 0.0, 0.0, 0.0, true);
        spin_odom.Reset(m, 0.0);
        m.vertical_mm = -s_v_mm * dtheta;
        m.inertial_heading = dtheta;
        const Pose2 p_spin = spin_odom.Update(0.2, m);
        check(near(p_spin.x, 0.0, 1e-9) && near(p_spin.y, 0.0, 1e-9),
              "5225A offset cancels lateral tracking wheel scrub on pure spin");
        check(near(p_spin.heading, dtheta, 1e-9), "pure spin heading exact");

        // Circular arc of radius R = 500 mm turning by π/2:
        // Tracking wheel arc length dv = (R − s_V)·Δθ → (dv/Δθ + s_V) = R.
        // Exact center displacement: x = R·sin(π/2) = 500, y = R·(1 − cos(π/2)) = 500.
        const double R = 500.0;
        Odometry arc_odom;
        OdometryMeasurement ma(0.0, 0.0, 0.0, 0.0, 0.0, true);
        arc_odom.Reset(ma, 0.0);
        ma.vertical_mm = (R - s_v_mm) * dtheta;
        ma.inertial_heading = dtheta;
        const Pose2 p_arc = arc_odom.Update(0.5, ma);
        check(near(p_arc.x, R, 1e-6) && near(p_arc.y, R, 1e-6),
              "5225A arc chord compensation recovers exact circular arc pose");

        // SetPose keeps heading_bias_ consistent across subsequent updates
        arc_odom.SetPose({100.0, -50.0, 0.0});
        ma.vertical_mm += 50.0; // straight forward along new heading = 0
        const Pose2 p_after_set = arc_odom.Update(0.1, ma);
        check(near(p_after_set.x, 150.0, 1e-6) && near(p_after_set.y, -50.0, 1e-6) &&
              near(p_after_set.heading, 0.0, 1e-9),
              "Odometry::SetPose preserves heading bias consistency");
    }
}

// ============================================================================
// 3. Tier 1 #6: Exact Discrete ZOH LADRC ESO & SPSC TelemetryRingBuffer
// ============================================================================

void test_ladrc_zoh_and_large_dt()
{
    // Disturbance rejection & saturation check
    Ladrc2 controller(4.0, 100.0);
    controller.Reset(0.0);
    double y = 0.0;
    double velocity = 0.0;
    double max_error = 0.0;
    double max_output = 0.0;
    for (int i = 0; i < 6000; ++i) {
        const double disturbance = i < 2500 ? 0.0 : 20.0;
        const double output = controller.Update(0.001, y, 100.0, 0.0, 0.0);
        velocity += 0.001 * (disturbance + 100.0 * output);
        y += 0.001 * velocity;
        if (i > 4500) {
            max_error = std::max(max_error, std::fabs(100.0 - y));
        }
        max_output = std::max(max_output, std::fabs(output));
    }
    check(max_error < 15.0, "LADRC disturbance tracking bound");
    check(max_output <= 12.0 + 1e-9, "LADRC voltage saturation");

    Ladrc2 saturated(4.0, 0.01);
    saturated.Reset(0.0);
    const double first = saturated.Update(0.01, 0.0, 10000.0, 0.0, 0.0);
    const double second = saturated.Update(0.01, 0.0, 10000.0, 0.0, 0.0);
    check(first == 12.0 && second == 12.0, "LADRC saturated output bounded");

    // NaN fault & finite recovery
    Ladrc2 health(4.0, 10.0);
    health.Reset(0.0);
    health.Update(0.01, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0);
    check(!health.valid(), "invalid sample marks LADRC unhealthy");
    health.Update(0.01, 0.0, 0.0, 0.0, 0.0);
    check(health.valid(), "finite sample restores LADRC health");

    // Exact ZOH current-observer SetAppliedInput analytical check
    {
        const double wc = 4.0;
        const double wo = 16.0;
        const double b0 = 10.0;
        const double dt = 0.01;
        const double u_app = 2.4;
        Ladrc2 applied(wc, b0, wo, 0.0);
        applied.Reset(0.0);
        applied.SetAppliedInput(u_app);
        applied.Update(dt, 0.0, 0.0, 0.0, 0.0);

        const double beta = std::exp(-wo * dt);
        const double omb = 1.0 - beta;
        const double l2 = (1.5 / dt) * omb * omb * (1.0 + beta);
        const double z1_pred = 0.5 * dt * dt * (b0 * u_app);
        const double z2_pred = dt * (b0 * u_app);
        const double expected_z2 = z2_pred + l2 * (0.0 - z1_pred);
        check(near(applied.velocity_estimate(), expected_z2, 1e-12),
              "ZOH current-observer ESO matches exact analytical SetAppliedInput update");
    }

    // DriveController feeds post-mixer scaled voltage to longitudinal ESO
    {
        BezierPath mixed_path;
        check(mixed_path.Configure(1000.0, 0.0, 0.0, 0.0), "mixed saturation path");
        DriveController mixed_drive(4.0, 10.0, 4.0, 10.0);
        check(mixed_drive.StartPath(mixed_path, {0.0, 0.0, 0.0}, 300.0, 20.0, 0.0, 0.0, false),
              "mixed saturation start");
        const DriveVoltages first_mixed =
            mixed_drive.Update(0.01, {1000.0, 0.0, 1.0}, 12.0);
        mixed_drive.Update(0.01, {1000.0, 0.0, 1.0}, 12.0);

        Ladrc2 expected_long(4.0, 10.0, 4.0 * tuning.drive_wo_ratio, tuning.drive_max_disturb_mm());
        expected_long.Reset(0.0);
        expected_long.Update(0.01, 1000.0, 0.0, 0.0, 0.0);
        expected_long.SetAppliedInput(0.5 * (first_mixed.left + first_mixed.right));
        expected_long.Update(0.01, 1000.0, 0.0, 0.0, 0.0);
        check(near(mixed_drive.longitudinal_velocity_estimate(),
                   expected_long.velocity_estimate(), 1e-9),
              "DriveController feeds desaturated voltage to longitudinal ESO");
    }

    // Tier 1 #6: Discrete ZOH ESO stability at large dt (ω₀·dt > 2.0, where Euler explodes)
    {
        // (a) Open-loop ESO estimation at extreme ω₀·dt = 12.0 (ω₀ = 48, dt = 0.25)
        const double wo_extreme = 48.0;
        const double dt_extreme = 0.25;
        check(wo_extreme * dt_extreme > 2.0, "extreme ESO test exercises wo*dt > 2");
        Ladrc2 obs(4.0, 50.0, wo_extreme, 5000.0);
        obs.Reset(0.0, 0.0);
        double pos = 0.0;
        double vel = 0.0;
        const double true_u = 1.0;
        const double true_f = -25.0; // residual disturbance acceleration
        const double true_a = 50.0 * true_u + true_f; // +25 units/s²
        for (int step = 0; step < 30; ++step) {
            obs.SetAppliedInput(true_u);
            pos += vel * dt_extreme + 0.5 * true_a * dt_extreme * dt_extreme;
            vel += true_a * dt_extreme;
            obs.Update(dt_extreme, pos, pos, vel, 0.0);
            check(obs.valid(), "extreme wo*dt ZOH ESO stays valid");
            check(std::isfinite(obs.position_estimate()) &&
                  std::isfinite(obs.velocity_estimate()) &&
                  std::isfinite(obs.disturbance()),
                  "extreme wo*dt ZOH ESO stays finite");
        }
        check(near(obs.position_estimate(), pos, 1e-3), "extreme wo*dt ZOH ESO tracks position");
        check(near(obs.velocity_estimate(), vel, 1e-2), "extreme wo*dt ZOH ESO tracks velocity");
        check(near(obs.disturbance(), true_f, 1e-1), "extreme wo*dt ZOH ESO identifies disturbance");

        // (b) Closed-loop LADRC at ω₀·dt = 3.2 > 2.0 (ω_c = 4, ω₀ = 32, dt = 0.10)
        const double wc_cl = 4.0;
        const double wo_cl = 32.0;
        const double dt_cl = 0.10;
        check(wo_cl * dt_cl > 2.0, "closed-loop test exercises wo*dt > 2");
        Ladrc2 cl(wc_cl, 50.0, wo_cl, 5000.0);
        cl.Reset(0.0, 0.0);
        pos = 0.0;
        vel = 0.0;
        for (int step = 0; step < 80; ++step) {
            const double u = cl.Update(dt_cl, pos, 10.0, 0.0, 0.0);
            for (int sub = 0; sub < 20; ++sub) {
                const double sub_dt = dt_cl / 20.0;
                const double acc = 50.0 * u - 2.0 * vel - 25.0;
                vel += acc * sub_dt;
                pos += vel * sub_dt;
            }
            check(cl.valid(), "large-dt closed-loop ZOH LADRC remains valid");
            check(std::fabs(cl.position_estimate()) < 1e4 &&
                  std::fabs(cl.velocity_estimate()) < 1e4,
                  "large-dt closed-loop ZOH LADRC stays bounded");
        }
        check(std::fabs(pos - 10.0) < 0.25,
              "large-dt closed-loop ZOH LADRC converges to setpoint at wo*dt > 2");
    }

    // Physics feedforward cancellation: known disturbance canceled by u_ff leaves residual z₃ ≈ 0
    {
        Ladrc2 ff_ctrl(8.0, 100.0, 32.0, 2000.0);
        ff_ctrl.Reset(0.0, 0.0);
        const double gravity_v = 1.5;
        double pos = 0.0;
        double vel = 0.0;
        for (int i = 0; i < 300; ++i) {
            const double u = ff_ctrl.UpdateWithFeedforward(0.01, pos, 0.0, 0.0, 0.0, gravity_v);
            vel += 0.01 * (100.0 * (u - gravity_v));
            pos += 0.01 * vel;
        }
        check(near(ff_ctrl.output(), gravity_v, 1e-6), "exact feedforward holds gravity voltage");
        check(std::fabs(ff_ctrl.disturbance()) < 1e-3, "exact feedforward keeps residual z3 near zero");
    }
}

void test_telemetry_ring_buffer()
{
    SpscRingBuffer<TelemetrySample, 8> small_buf;
    check(small_buf.empty(), "ring starts empty");
    check(!small_buf.full(), "ring not full initially");
    check(small_buf.size() == 0, "ring initial size 0");
    check(small_buf.capacity() == 8, "ring capacity exact");
    check(small_buf.dropped() == 0u, "ring initial dropped 0");

    TelemetrySample out = {};
    check(!small_buf.pop(out), "pop on empty returns false");

    // Fill all 8 slots
    for (unsigned int i = 0; i < 8; ++i) {
        TelemetrySample s = {};
        s.segment = i + 1u;
        s.actual_dt_s = 0.01 * static_cast<double>(i + 1u);
        check(small_buf.push(s), "push within capacity succeeds");
    }
    check(small_buf.full(), "ring reports full at capacity");
    check(small_buf.size() == 8, "ring size equals capacity");

    // Overflow 5 samples
    for (unsigned int i = 0; i < 5; ++i) {
        TelemetrySample s = {};
        s.segment = 999u + i;
        check(!small_buf.push(s), "overflow push returns false");
    }
    check(small_buf.dropped() == 5u, "dropped counter increments accurately on overflow");

    // Verify original 8 items intact in FIFO order
    for (unsigned int i = 0; i < 8; ++i) {
        check(small_buf.pop(out), "pop recovers buffered item");
        check(out.segment == i + 1u, "FIFO order preserved after overflow");
    }
    check(small_buf.empty(), "ring empty after draining");

    // Heavy wraparound stress test (> 2000 push/pop cycles on capacity 8)
    for (unsigned int cycle = 0; cycle < 2048; ++cycle) {
        TelemetrySample in = {};
        in.segment = cycle;
        in.lift_pos_deg = static_cast<double>(cycle) * 0.25;
        check(small_buf.push(in), "wraparound push succeeds");
        check(small_buf.pop(out), "wraparound pop succeeds");
        check(out.segment == cycle && near(out.lift_pos_deg, in.lift_pos_deg, 1e-12),
              "wraparound preserves payload exactness");
    }

    small_buf.reset();
    check(small_buf.empty() && small_buf.dropped() == 0u, "ring reset clears state and drops");

    // Verify production TelemetryRingBuffer capacity = 512
    TelemetryRingBuffer prod_buf;
    check(prod_buf.capacity() == kTelemetryRingCapacity && prod_buf.capacity() == 512,
          "TelemetryRingBuffer capacity is 512");
    for (unsigned int i = 0; i < 512; ++i) {
        TelemetrySample s = {};
        s.segment = i;
        check(prod_buf.push(s), "prod ring accepts 512 samples");
    }
    TelemetrySample extra = {};
    check(!prod_buf.push(extra) && prod_buf.dropped() == 1u,
          "prod ring rejects 513th sample and counts drop");
}

// ============================================================================
// 4. Physics-Modeled ADRC Cascade Lift, Chainbar & Pneumatic Clamp
// ============================================================================

void test_lift_adrc_core()
{
    LiftConfig cfg = LiftConfig::FromTuning();
    LiftAdrcCore lift(cfg);
    lift.Reset(0.0);

    // 1) Climb to High (680°) on a mismatched physical plant
    const double target_high = DefaultLiftPresetDeg(LiftPreset::High);
    check(lift.SetTarget(target_high), "lift accepts High preset target");
    check(lift.state() == LiftState::Preset, "lift enters Preset state");

    double pos = 0.0;
    double vel = 0.0;
    const double dt = 0.01;
    // Plant intentionally mismatched from nominal tuning (higher gravity, friction, lower b₀)
    const double plant_b0 = 170.0;
    const double plant_kG = 1.6;
    const double plant_kS = 0.55;
    const double plant_kV = 0.028;

    for (int i = 0; i < 450; ++i) {
        const double u = lift.Update(dt, pos, pos, 12.0, true, pos);
        check(std::fabs(u) <= 12.0 + 1e-9, "lift climb voltage bounded");
        for (int s = 0; s < 5; ++s) {
            const double sdt = dt / 5.0;
            const double friction = plant_kS * std::tanh(vel / 10.0) + plant_kV * vel;
            const double acc = plant_b0 * (u - plant_kG - friction);
            vel += acc * sdt;
            pos += vel * sdt;
            if (pos < 0.0) {
                pos = 0.0;
                if (vel < 0.0) vel = 0.0;
            }
        }
    }
    check(std::fabs(pos - target_high) < 2.0, "lift converges accurately to High preset");
    check(lift.is_settled(), "lift reports settled after climb");
    check(lift.state() == LiftState::IdleHold, "lift transitions Preset -> IdleHold when settled");
    check(near(lift.normalized_height(), target_high / cfg.max_deg, 0.01),
          "lift normalized_height matches position/max_deg");

    // 2) Heavy payload disturbance step (+2.0 V extra gravity, -30% b₀, 11.0 V battery sag)
    double max_sag = 0.0;
    for (int i = 0; i < 300; ++i) {
        const double u = lift.Update(dt, pos, pos, 11.0, true, pos);
        check(std::fabs(u) <= 11.0 + 1e-9, "lift respects battery-sagged voltage limit");
        for (int s = 0; s < 5; ++s) {
            const double sdt = dt / 5.0;
            const double friction = plant_kS * std::tanh(vel / 10.0) + plant_kV * vel;
            const double acc = (plant_b0 * 0.70) * (u - (plant_kG + 2.0) - friction);
            vel += acc * sdt;
            pos += vel * sdt;
        }
        max_sag = std::max(max_sag, target_high - pos);
    }
    check(max_sag < 10.0, "lift ADRC limits sag under heavy payload disturbance");
    check(std::fabs(pos - target_high) < 1.0, "lift ADRC rejects heavy payload steady-state error");
    check(lift.disturbance() < -100.0, "lift ESO estimates negative disturbance for extra payload");

    // 3) External cascade rotation sensor priority vs motor encoder fallback
    lift.Reset(250.0);
    lift.Update(dt, 240.0, 240.0, 12.0, true, 255.0);
    check(near(lift.position_deg(), 255.0, 1e-9),
          "lift prioritizes external cascade rotation sensor when valid");
    lift.Update(dt, 240.0, 244.0, 12.0, false, 999.0);
    check(near(lift.position_deg(), 242.0, 1e-9),
          "lift falls back to average motor encoders when external sensor unavailable");

    // 4) Descent to Stow (0°): passive bottom stop suppresses voltage & z₃
    lift.Reset(pos);
    check(lift.SetTarget(DefaultLiftPresetDeg(LiftPreset::Stow)), "lift accepts Stow preset");
    for (int i = 0; i < 400; ++i) {
        const double u = lift.Update(dt, pos, pos, 12.0, true, pos);
        for (int s = 0; s < 5; ++s) {
            const double sdt = dt / 5.0;
            const double friction = plant_kS * std::tanh(vel / 10.0) + plant_kV * vel;
            const double acc = plant_b0 * (u - plant_kG - friction);
            vel += acc * sdt;
            pos += vel * sdt;
            if (pos <= 0.0) {
                pos = 0.0;
                if (vel < 0.0) vel = 0.0;
            }
        }
    }
    check(near(pos, 0.0, 1.0), "lift stows cleanly at 0 deg");
    check(near(lift.last_voltage(), 0.0, 1e-9) &&
          near(lift.last_feedforward_voltage(), 0.0, 1e-9) &&
          near(lift.disturbance(), 0.0, 1e-9),
          "stowed lift zeroes voltage, FF, and ESO disturbance at bottom stop");

    // 5) Direct unrestricted manual control (works even without sensors/zeroing) & bumpless IdleHold handoff
    lift.Reset(cfg.max_deg);
    lift.SetManualVoltage(12.0);
    check(lift.state() == LiftState::Manual, "manual state entered");
    const double u_upper_manual = lift.Update(dt, cfg.max_deg + 1.0, cfg.max_deg + 1.0, 12.0);
    check(near(u_upper_manual, 12.0, 1e-9), "manual lift outputs direct +12V without soft-limit blocking");

    lift.Reset(cfg.min_deg);
    lift.SetManualVoltage(-12.0);
    const double u_lower_manual = lift.Update(dt, cfg.min_deg, cfg.min_deg, 12.0);
    check(near(u_lower_manual, -12.0, 1e-9), "manual lift outputs direct -12V without soft-limit blocking");

    lift.Reset(300.0);
    lift.SetManualVoltage(5.0);
    lift.Update(dt, 300.0, 300.0, 12.0);
    lift.SetManualVoltage(0.0); // hands off to IdleHold
    check(lift.state() == LiftState::IdleHold, "zero manual voltage hands off to IdleHold");
    check(near(lift.target_deg(), 300.0, 1e-9), "IdleHold locks current position");

    // 6) Desync fault latch & clear (checked even with external sensor enabled)
    const double u_fault = lift.Update(dt, 300.0, 300.0 + cfg.desync_deg + 5.0, 12.0, true, 300.0);
    check(lift.has_desync_fault(), "encoder divergence latches FaultDesync");
    check(near(u_fault, 0.0, 1e-9), "FaultDesync outputs 0 V");
    check(!lift.SetTarget(400.0), "FaultDesync rejects new preset targets");

    const double u_still_faulted = lift.Update(dt, 300.0, 300.0, 12.0);
    check(lift.has_desync_fault() && near(u_still_faulted, 0.0, 1e-9),
          "FaultDesync stays latched until explicitly cleared");

    lift.ClearFault();
    check(!lift.has_desync_fault() && lift.state() == LiftState::IdleHold,
          "ClearFault restores IdleHold");
    check(lift.SetTarget(400.0), "SetTarget succeeds after ClearFault");
}

void test_chainbar_controller()
{
    TuningGuard guard;
    ChainbarConfig cfg = ChainbarConfig::FromTuning();
    check(near(cfg.wc, tuning.chainbar_wc(), 1e-9) &&
          near(cfg.wo, tuning.chainbar_wo(), 1e-9) &&
          near(cfg.b0, tuning.chainbar_b0, 1e-9) &&
          near(cfg.kG, tuning.chainbar_kG, 1e-9) &&
          near(cfg.kS, tuning.chainbar_kS, 1e-9) &&
          near(cfg.kV, tuning.chainbar_kV, 1e-9) &&
          near(cfg.max_vel_deg_s, tuning.chainbar_max_vel_deg_s, 1e-9) &&
          near(cfg.max_accel_deg_s2, tuning.chainbar_max_accel_deg_s2, 1e-9) &&
          near(cfg.min_deg, tuning.chainbar_min_deg, 1e-9) &&
          near(cfg.max_deg, tuning.chainbar_max_deg, 1e-9) &&
          near(cfg.max_voltage, tuning.chainbar_max_voltage, 1e-9) &&
          near(cfg.pos_tol_deg, tuning.chainbar_pos_tol_deg, 1e-9),
          "ChainbarConfig::FromTuning aligns with LADRC RobotTuning fields");

    check(near(DefaultChainbarPresetDeg(ChainbarPreset::Stow), 0.0, 1e-9) &&
          near(DefaultChainbarPresetDeg(ChainbarPreset::Carry), 45.0, 1e-9) &&
          near(DefaultChainbarPresetDeg(ChainbarPreset::Score), 180.0, 1e-9) &&
          near(DefaultChainbarPresetDeg(ChainbarPreset::Extended), 180.0, 1e-9),
          "DefaultChainbarPresetDeg matches expected Stow=0 and Score=180 presets");

    ChainbarController cb(cfg);
    cb.Reset(0.0);
    check(cb.state() == ChainbarState::IdleHold && cb.should_hold_brake(),
          "chainbar Reset at 0 deg starts settled in IdleHold with hold brake");

    const double dt = 0.01;
    const double plant_b0 = 220.0;
    const double plant_damping = 3.0;
    const double load_v = 1.4;
    double pos = 0.0;
    double vel = 0.0;

    // 1) LADRC profiled move to Score preset (180 deg) on a mismatched plant under load
    const double target_score = DefaultChainbarPresetDeg(ChainbarPreset::Score);
    check(cb.SetTarget(target_score), "chainbar accepts Score preset (180 deg)");
    check(cb.state() == ChainbarState::Preset && !cb.should_hold_brake(),
          "chainbar enters Preset state and releases hold brake");

    for (int i = 0; i < 300; ++i) {
        const double u = cb.Update(dt, pos, 12.0);
        check(std::fabs(u) <= cfg.max_voltage + 1e-9, "chainbar LADRC voltage bounded by max_voltage");
        for (int s = 0; s < 5; ++s) {
            const double sdt = dt / 5.0;
            const double acc = plant_b0 * (u - load_v) - plant_damping * vel;
            vel += acc * sdt;
            pos += vel * sdt;
        }
    }
    check(std::fabs(pos - target_score) < 1.0 && cb.is_settled(),
          "chainbar LADRC converges and settles at Score preset (180 deg) under load");
    check(cb.state() == ChainbarState::IdleHold && !cb.should_hold_brake(),
          "chainbar transitions Preset -> IdleHold and maintains active torque under external load");
    check(cb.disturbance() < -100.0, "chainbar ESO estimates external load disturbance");

    // 2) Return to Stow (0 deg) unloaded -> settles -> IdleHold & zero-buzz hold brake
    cb.Reset(pos);
    pos = cb.position_deg();
    vel = 0.0;
    const double target_stow = DefaultChainbarPresetDeg(ChainbarPreset::Stow);
    check(cb.SetTarget(target_stow), "chainbar accepts Stow preset (0 deg)");
    for (int i = 0; i < 300; ++i) {
        const double u = cb.Update(dt, pos, 12.0);
        check(std::fabs(u) <= cfg.max_voltage + 1e-9, "chainbar return voltage bounded");
        for (int s = 0; s < 5; ++s) {
            const double sdt = dt / 5.0;
            const double acc = plant_b0 * u - plant_damping * vel;
            vel += acc * sdt;
            pos += vel * sdt;
        }
    }
    check(std::fabs(pos - target_stow) < 1.0 && cb.is_settled(),
          "chainbar LADRC converges and settles at Stow preset (0 deg)");
    check(cb.state() == ChainbarState::IdleHold && cb.should_hold_brake(),
          "chainbar engages zero-buzz hold brake at unloaded Stow (0 deg)");
    check(near(cb.last_voltage(), 0.0, 1e-9),
          "chainbar outputs 0 V while IdleHold brake is engaged");

    // Perturbing outside deadband releases brake and applies restoring LADRC voltage
    const double u_restore = cb.Update(dt, target_stow - (cfg.pos_tol_deg + 3.0), 12.0);
    check(!cb.should_hold_brake() && u_restore > 0.0,
          "chainbar releases brake and restores position if pulled out of deadband");

    // 3) Low-battery (8.5 V) LADRC move to 180 deg under external load (accurate & unsaturated)
    {
        ChainbarController cb_low(cfg);
        double lp = 0.0;
        double lv = 0.0;
        cb_low.Reset(0.0);
        check(cb_low.SetTarget(target_score), "low-battery chainbar accepts 180 deg target");
        for (int i = 0; i < 350; ++i) {
            const double u = cb_low.Update(dt, lp, 8.5);
            check(std::fabs(u) <= 8.5 + 1e-9, "low-battery chainbar voltage strictly bounded by 8.5 V");
            for (int s = 0; s < 5; ++s) {
                const double sdt = dt / 5.0;
                const double acc = plant_b0 * (u - load_v) - plant_damping * lv;
                lv += acc * sdt;
                lp += lv * sdt;
            }
        }
        check(std::fabs(lp - target_score) < 1.5 && cb_low.is_settled() &&
              cb_low.state() == ChainbarState::IdleHold,
              "chainbar LADRC maintains < 1.5 deg accuracy under load at 8.5 V low battery");
    }

    // 4) Direct manual spin without fighting + StopHold() bumpless latching
    cb.Reset(40.0);
    cb.SetManualVoltage(8.0);
    check(cb.state() == ChainbarState::Manual && !cb.should_hold_brake(),
          "chainbar enters Manual state on SetManualVoltage");
    const double u_man1 = cb.Update(dt, 40.0, 12.0);
    const double u_man2 = cb.Update(dt, 45.0, 12.0);
    check(near(u_man1, 8.0, 1e-9) && near(u_man2, 8.0, 1e-9),
          "chainbar manual spin outputs commanded voltage directly without fighting");
    cb.StopHold();
    check(cb.state() == ChainbarState::IdleHold && near(cb.target_deg(), 45.0, 1e-9),
          "StopHold() latches current angle in IdleHold");

    cb.SetManualVoltage(-6.0);
    check(near(cb.Update(dt, 60.0, 12.0), -6.0, 1e-9),
          "chainbar negative manual spin outputs exact voltage");
    cb.SetManualVoltage(0.0);
    check(cb.state() == ChainbarState::IdleHold && near(cb.target_deg(), 60.0, 1e-9),
          "SetManualVoltage(0.0) hands off to IdleHold at current angle");

    // 5) Preset target clamping & unrestricted direct manual spin (works without sensors/zeroing)
    cb.Reset(0.0);
    check(cb.SetTarget(999.0) && near(cb.target_deg(), cfg.max_deg, 1e-9),
          "chainbar clamps Preset target to max_deg");
    check(cb.SetTarget(-999.0) && near(cb.target_deg(), cfg.min_deg, 1e-9),
          "chainbar clamps Preset target to min_deg");

    cb.Reset(cfg.max_deg);
    cb.SetManualVoltage(10.0);
    const double u_upper = cb.Update(dt, cfg.max_deg + 5.0, 12.0);
    check(near(u_upper, 10.0, 1e-9), "chainbar manual spin drives directly even past max_deg");

    cb.Reset(cfg.min_deg);
    cb.SetManualVoltage(-10.0);
    const double u_lower = cb.Update(dt, cfg.min_deg - 5.0, 12.0);
    check(near(u_lower, -10.0, 1e-9), "chainbar manual spin drives directly even below min_deg");

    // 6) ResetObserver preserves target while clearing ESO state & voltage
    cb.SetTarget(90.0);
    cb.ResetObserver(25.0);
    check(near(cb.target_deg(), 90.0, 1e-9) && near(cb.position_deg(), 25.0, 1e-9) &&
          near(cb.last_voltage(), 0.0, 1e-9) && near(cb.disturbance(), 0.0, 1e-9),
          "chainbar ResetObserver preserves target and clears ESO/voltage");

    // 7) Non-finite / dt == 0 guards
    check(!cb.SetTarget(std::numeric_limits<double>::quiet_NaN()), "chainbar rejects NaN target");
    check(!cb.SetTarget(std::numeric_limits<double>::infinity()), "chainbar rejects Inf target");
    check(near(cb.Update(0.0, 10.0, 12.0), 0.0, 1e-9) && !cb.should_hold_brake(),
          "chainbar dt == 0 returns 0 V and clears hold brake");
    check(near(cb.Update(-0.01, 10.0, 12.0), 0.0, 1e-9), "chainbar negative dt returns 0 V");
    check(near(cb.Update(dt, std::numeric_limits<double>::quiet_NaN(), 12.0), 0.0, 1e-9),
          "chainbar NaN position returns 0 V");
}

void test_pneumatic_clamp()
{
    PneumaticClamp clamp(true);
    check(!clamp.is_closed() && !clamp.solenoid_level(),
          "pneumatic clamp starts open with active-high closed polarity");

    clamp.Close();
    check(clamp.is_closed() && clamp.solenoid_level(),
          "pneumatic clamp Close drives solenoid high");

    clamp.Toggle();
    check(!clamp.is_closed() && !clamp.solenoid_level(),
          "pneumatic clamp Toggle opens clamp");

    clamp.Configure(false); // active-low plumbing
    clamp.Close();
    check(clamp.is_closed() && !clamp.solenoid_level(),
          "pneumatic clamp respects inverted solenoid polarity");
    clamp.Open();
    check(!clamp.is_closed() && clamp.solenoid_level(),
          "pneumatic clamp Open drives high when active-low");
}

// ============================================================================
// 5. Tier 0 #3 & Tier 1 #3: Driver Arcade, Anti-Tip Slew, Curvature & Active Brake
// ============================================================================

void test_driver_arcade_ergonomics()
{
    TuningGuard guard;

    // 1) No 83% early saturation: 85% stick < 12.0 V, 100% stick == 12.0 V
    {
        DriverSlewLimiter slew;
        // Disable slew momentarily to inspect static voltage curve cleanly
        RobotTuning cfg = tuning;
        cfg.driver_slew_v_per_s = 0.0;
        const DriverArcadeOutput at_85 = ComputeArcadeDriverVoltages(
            85.0, 0.0, 0.01, 0.0, slew, false, cfg);
        const DriverArcadeOutput at_95 = ComputeArcadeDriverVoltages(
            95.0, 0.0, 0.01, 0.0, slew, false, cfg);
        const DriverArcadeOutput at_100 = ComputeArcadeDriverVoltages(
            100.0, 0.0, 0.01, 0.0, slew, false, cfg);

        check(at_85.left_volts > 0.0 && at_85.left_volts < 12.0,
              "85% throttle does not saturate early at 12V");
        check(at_95.left_volts > at_85.left_volts && at_95.left_volts < 12.0,
              "95% throttle retains headroom below 12V");
        check(near(at_100.left_volts, 12.0, 1e-6) && near(at_100.right_volts, 12.0, 1e-6),
              "100% throttle reaches full 12.0 V");
    }

    // 2) Height-scaled anti-tip slew & speed cap
    {
        DriverSlewLimiter slew_low;
        DriverSlewLimiter slew_high;
        const double dt = 0.02;

        const DriverArcadeOutput low_step = ComputeArcadeDriverVoltages(
            100.0, 0.0, dt, 0.0, slew_low, false, tuning);
        const DriverArcadeOutput high_step = ComputeArcadeDriverVoltages(
            100.0, 0.0, dt, 1.0, slew_high, false, tuning);

        const double expected_slew_low = tuning.driver_slew_v_per_s;
        const double expected_slew_high = tuning.driver_slew_v_per_s * tuning.driver_slew_raised_scale;
        const double expected_max_low = tuning.max_voltage;
        const double expected_max_high = tuning.max_voltage * tuning.driver_speed_raised_scale;

        check(near(low_step.slew_v_per_s, expected_slew_low, 1e-9), "low lift full slew rate");
        check(near(high_step.slew_v_per_s, expected_slew_high, 1e-9), "raised lift scaled slew rate");
        check(near(low_step.max_volts, expected_max_low, 1e-9), "low lift full speed ceiling");
        check(near(high_step.max_volts, expected_max_high, 1e-9), "raised lift scaled speed ceiling");

        check(near(low_step.left_volts, expected_slew_low * dt, 1e-9),
              "low lift first step obeys slew_rate * dt");
        check(near(high_step.left_volts, expected_slew_high * dt, 1e-9),
              "raised lift first step obeys anti-tip reduced slew");
        check(high_step.left_volts < low_step.left_volts,
              "raised lift slews slower than lowered lift");

        // Run raised lift to steady state: capped at expected_max_high
        DriverArcadeOutput steady = high_step;
        for (int i = 0; i < 100; ++i) {
            steady = ComputeArcadeDriverVoltages(
                100.0, 0.0, dt, 1.0, slew_high, false, tuning);
        }
        check(near(steady.left_volts, expected_max_high, 1e-6),
              "raised lift steady voltage capped at anti-tip speed ceiling");
    }

    // 3) Curvature drive vs quick-turn
    {
        RobotTuning cfg = tuning;
        cfg.driver_slew_v_per_s = 0.0;
        DriverSlewLimiter s1, s2;

        // Moderate forward throttle (70%): curvature scales turn by |fwd_norm| < 1
        const DriverArcadeOutput arcade_fwd = ComputeArcadeDriverVoltages(
            70.0, 60.0, 0.01, 0.0, s1, false, cfg);
        const DriverArcadeOutput curv_fwd = ComputeArcadeDriverVoltages(
            70.0, 60.0, 0.01, 0.0, s2, true, cfg);
        const double diff_arcade = arcade_fwd.left_volts - arcade_fwd.right_volts;
        const double diff_curv = curv_fwd.left_volts - curv_fwd.right_volts;
        check(diff_curv > 0.0 && diff_curv < diff_arcade,
              "curvature mode scales turn authority by forward throttle");

        // Zero throttle (quick-turn): curvature equals arcade
        const DriverArcadeOutput arcade_qt = ComputeArcadeDriverVoltages(
            0.0, 60.0, 0.01, 0.0, s1, false, cfg);
        const DriverArcadeOutput curv_qt = ComputeArcadeDriverVoltages(
            0.0, 60.0, 0.01, 0.0, s2, true, cfg);
        check(near(arcade_qt.left_volts, curv_qt.left_volts, 1e-9) &&
              near(arcade_qt.right_volts, curv_qt.right_volts, 1e-9),
              "curvature quick-turn matches arcade at zero throttle");
    }
}

// ============================================================================
// 6. Tier 1 #5 & Tier 2 #3: Mixer, Curvature Profile, dκ/ds, Exit Modes,
//    Jerry Path, Multi-Waypoint Splines & RAMSETE Closed-Loop Convergence
// ============================================================================

void test_angular_priority_and_drive_saturation()
{
    // Direct MixAngularPriority unit checks
    const DriveVoltages unsat = MixAngularPriority(5.0, 3.0, 12.0);
    check(near(unsat.left, 8.0, 1e-9) && near(unsat.right, 2.0, 1e-9),
          "MixAngularPriority exact when unsaturated");

    const DriveVoltages sat = MixAngularPriority(10.0, 8.0, 12.0);
    check(near(0.5 * (sat.left - sat.right), 8.0, 1e-9),
          "MixAngularPriority preserves full heading voltage under saturation");
    check(near(0.5 * (sat.left + sat.right), 4.0, 1e-9),
          "MixAngularPriority allocates leftover budget to longitudinal drive");
    check(std::fabs(sat.left) <= 12.0 + 1e-9 && std::fabs(sat.right) <= 12.0 + 1e-9,
          "MixAngularPriority respects voltage limit");

    const DriveVoltages pure_turn = MixAngularPriority(10.0, -15.0, 12.0);
    check(near(pure_turn.left, -12.0, 1e-9) && near(pure_turn.right, 12.0, 1e-9),
          "MixAngularPriority gives full limit to extreme turn command");

    // DriveController restart safety & saturation voltage bounds
    BezierPath path;
    check(path.Configure(1000.0, 0.0, 0.0, 0.0), "drive saturation path");
    DriveController drive(4.0, 100.0, 4.0, 10.0);
    const Pose2 start_pose = {10.0, 0.0, 0.05};
    check(drive.StartPath(path, start_pose, 300.0, 20.0), "drive controller start");
    check(!drive.StartPath(path, start_pose, 300.0, 10000.0),
          "invalid restart stops active controller");
    check(!drive.active(), "invalid restart clears active state");
    check(drive.StartPath(path, start_pose, 300.0, 20.0), "drive controller restart");

    const Pose2 far_away = {-1000.0, 500.0, 1.0};
    const DriveVoltages out1 = drive.Update(0.01, far_away, 11.5);
    check(std::fabs(out1.left) <= 11.5 + 1e-9 && std::fabs(out1.right) <= 11.5 + 1e-9,
          "drive voltage respects supply voltage limit");
    check(near(drive.longitudinal_output(), 0.5 * (out1.left + out1.right), 1e-9),
          "longitudinal ESO tracks applied desaturated voltage");
    check(near(drive.heading_output(), 0.5 * (out1.left - out1.right), 1e-9),
          "heading ESO tracks applied desaturated voltage");
}

void test_curvature_profile_and_dkappa_ds()
{
    BezierPath path;
    check(path.Configure(600.0, 300.0, 0.4, 300.0), "curvature-limited path");

    // 1) Verify analytic CurvatureDerivativeAt(s) against central finite difference
    const double h = 0.05; // mm
    for (int i = 1; i <= 9; ++i) {
        const double s = path.length() * (static_cast<double>(i) / 10.0);
        const double analytic = path.CurvatureDerivativeAt(s);
        const double numeric = (path.CurvatureAt(s + h) - path.CurvatureAt(s - h)) / (2.0 * h);
        check(near(analytic, numeric, 2e-5),
              "analytic d(kappa)/ds matches central finite difference");
    }

    // 2) Verify per-point curvature velocity profiling & differential wheel speed ceiling
    const double v_max = 1000.0;
    const double a_max = 800.0;
    const double a_lat = tuning.lateral_accel_max_mm();
    const double track_w = tuning.track_width_mm();
    check(path.BuildVelocityProfile(v_max, a_max, a_lat, track_w, 150.0, 200.0),
          "BuildVelocityProfile with chaining boundary speeds");
    check(path.has_velocity_profile() && path.profile_duration() > 0.0,
          "velocity profile populated");

    const PathVelocitySample start_vs = path.SampleProfile(0.0);
    const PathVelocitySample end_vs = path.SampleProfile(path.length());
    check(start_vs.velocity <= 150.0 + 1e-6, "curvature profile honors v_start");
    check(end_vs.velocity <= 200.0 + 1e-6, "curvature profile honors v_end");

    for (int i = 0; i <= 500; ++i) {
        const double t = path.profile_duration() * static_cast<double>(i) / 500.0;
        const PathProfileState st = path.SampleProfileAtTime(t);
        const double k = std::fabs(path.CurvatureAt(st.distance));
        check(st.velocity * st.velocity * k <= a_lat + 25.0,
              "per-point curvature lateral accel bound");
        check(st.velocity * (1.0 + 0.5 * track_w * k) <= v_max + 25.0,
              "differential drive outer-wheel speed ceiling");
    }

    // 3) DriveController curvature profile & fallback quintic profile checks
    DriveController drive(4.0, 100.0, 4.0, 10.0);
    check(drive.StartPath(path, {0.0, 0.0, 0.0}, 600.0, 300.0), "curvature DriveController start");
    const double kappa_max = path.max_curvature();
    double max_lat_q = 0.0;
    for (int i = 0; i <= 1000; ++i) {
        const double t = drive.profile().duration() * i / 1000.0;
        const QuinticState qs = drive.profile().Sample(t);
        max_lat_q = std::max(max_lat_q, qs.velocity * qs.velocity * kappa_max);
    }
    check(max_lat_q <= tuning.lateral_accel_max_mm() + 1e-6,
          "fallback quintic profile respects lateral acceleration limit");

    // 4) Separate softer deceleration pass (50% decel for bdrive)
    BezierPath sym_path;
    BezierPath soft_path;
    check(sym_path.Configure(25.0 * kMmPerIn, 15.0 * kMmPerIn, 60.0 * kDegToRad, 0.0),
          "sym_path configure");
    check(soft_path.Configure(25.0 * kMmPerIn, 15.0 * kMmPerIn, 60.0 * kDegToRad, 0.0),
          "soft_path configure");
    check(sym_path.BuildVelocityProfile(v_max, a_max, a_lat, track_w, 0.0, 0.0, a_max),
          "symmetric decel profile builds");
    check(soft_path.BuildVelocityProfile(v_max, a_max, a_lat, track_w, 0.0, 0.0, 0.5 * a_max),
          "50% softer decel profile builds");
    check(soft_path.profile_duration() > sym_path.profile_duration(),
          "softer decel profile takes strictly longer to stop");
    for (int i = 0; i <= 500; ++i) {
        const double t = soft_path.profile_duration() * static_cast<double>(i) / 500.0;
        const PathProfileState st = soft_path.SampleProfileAtTime(t);
        check(st.acceleration >= -(0.5 * a_max) - 25.0,
              "softer decel profile respects 0.5*a_max deceleration bound");
    }
    check(drive.StartPath(soft_path, {0.0, 0.0, 0.0}, 600.0, 300.0, 0.0, 0.0, true, 150.0),
          "DriveController::StartPath with softer a_dec succeeds");
}

void test_dual_tier_early_and_stall_exits()
{
    // 1) Tier 1 small settle via DriveController (using tuning.settle_hold_time_s)
    {
        BezierPath path;
        check(path.Configure(20.0, 0.0, 0.0, 0.0), "small settle path");
        DriveController drive(4.0, 100.0, 4.0, 10.0);
        MotionExitParams p = MotionExitParams::FromTuning();
        p.enable_stall_exit = false;
        p.settle_speed_mm_s = -1.0;
        p.settle_turn_rate_rad_s = -1.0;
        drive.SetExitParams(p);
        check(drive.StartPath(path, {0.0, 0.0, 0.0}, 100.0, 100.0), "small settle start");

        for (int i = 0; i < 1000 && drive.active() &&
                     drive.elapsed() < drive.planned_duration(); ++i) {
            const QuinticState st = drive.SampleReference(drive.elapsed());
            const Point2 pt = path.PointAt(st.position);
            drive.Update(0.01, {pt.x, pt.y, 0.0}, 12.0);
        }
        check(drive.active(), "remains active before hold timer completes");

        // Outside both small and large tolerances → must remain active indefinitely
        for (int i = 0; i < 100; ++i) {
            drive.Update(0.01, {-100.0, 0.0, 0.0}, 12.0);
        }
        check(drive.active(), "remains active outside tolerances");

        // Inside small tolerance for fewer ticks than small_hold_time_s: must remain active
        const int small_pre_ticks = std::max(1, static_cast<int>(std::floor((p.small_hold_time_s - 1e-6) / 0.01)));
        for (int i = 0; i < small_pre_ticks; ++i) {
            drive.Update(0.01, {20.0, 0.0, 0.0}, 12.0);
            check(drive.active(), "requires full small_hold_time_s");
        }
        // Settles once accumulated hold time reaches small_hold_time_s
        for (int i = 0; i < 3 && drive.active(); ++i) {
            drive.Update(0.01, {20.0, 0.0, 0.0}, 12.0);
        }
        check(!drive.active() && drive.exit_reason() == MotionExitReason::SettledSmall,
              "completes with SettledSmall after small_hold_time_s");
    }

    // 2) Tier 2 large fallback settle (between small_pos_tol and large_pos_tol)
    {
        MotionExitParams p = MotionExitParams::FromTuning();
        p.enable_stall_exit = false;
        p.settle_speed_mm_s = -1.0;
        p.settle_turn_rate_rad_s = -1.0;
        MotionExitMonitor mon;
        mon.Reset(p);

        const double mid_err = 0.5 * (p.small_pos_tol_mm + p.large_pos_tol_mm);
        MotionExitReason r = MotionExitReason::None;
        const int large_pre_ticks = std::max(1, static_cast<int>(std::floor((p.large_hold_time_s - 1e-6) / 0.01)));
        for (int i = 0; i < large_pre_ticks; ++i) {
            r = mon.Update(0.01, true, mid_err, mid_err, 0.0, 0.0, 0.0, 1.0, 0.0);
            check(r == MotionExitReason::None, "Tier 2 waits full large_hold_time_s");
        }
        for (int i = 0; i < 3 && r == MotionExitReason::None; ++i) {
            r = mon.Update(0.01, true, mid_err, mid_err, 0.0, 0.0, 0.0, 1.0, 0.0);
        }
        check(r == MotionExitReason::SettledLarge, "Tier 2 exits with SettledLarge");
    }

    // 3) Early exit chaining triggers before profile finishes
    {
        MotionExitParams p = MotionExitParams::FromTuning();
        p.early_exit_mm = 75.0;
        MotionExitMonitor mon;
        mon.Reset(p);

        check(mon.Update(0.01, false, 100.0, 100.0, 0.0, 400.0, 0.0, 8.0, 400.0) ==
              MotionExitReason::None, "no early exit outside radius");
        check(mon.Update(0.01, false, 70.0, 70.0, 0.0, 400.0, 0.0, 8.0, 400.0) ==
              MotionExitReason::EarlyExit, "EarlyExit fires inside early_exit_mm");
    }

    // 4) Velocity-stall exit triggers after stall_time_s and resets on motion
    {
        MotionExitParams p = MotionExitParams::FromTuning();
        p.enable_stall_exit = true;
        MotionExitMonitor mon;
        mon.Reset(p);

        // High voltage + zero speed accumulates stall timer; motion resets it
        for (int i = 0; i < 15; ++i) {
            check(mon.Update(0.01, false, 200.0, 200.0, 0.0, 0.0, 0.0, 8.0, 0.0) ==
                  MotionExitReason::None, "no stall before stall_time_s");
        }
        check(mon.stall_time() > 0.14, "stall timer accumulated");
        mon.Update(0.01, false, 190.0, 190.0, 0.0, 200.0, 0.0, 8.0, 200.0);
        check(near(mon.stall_time(), 0.0, 1e-9), "stall timer resets when moving");

        MotionExitReason r = MotionExitReason::None;
        for (int i = 0; i < 24; ++i) {
            r = mon.Update(0.01, false, 190.0, 190.0, 0.0, 0.0, 0.0, 8.0, 0.0);
            check(r == MotionExitReason::None, "stall requires full stall_time_s");
        }
        r = mon.Update(0.01, false, 190.0, 190.0, 0.0, 0.0, 0.0, 8.0, 0.0);
        check(r == MotionExitReason::Stalled, "velocity-stall exit triggers with Stalled");
    }
}

void test_heading_wrap_mixer_and_overshoot()
{
    check(near(WrapToNear(kPi - 0.01, -kPi + 0.01) - (-kPi + 0.01), -0.02, 1e-9),
          "heading wrap across negative branch");
    check(near(WrapToNear(-kPi + 0.01, kPi - 0.01) - (kPi - 0.01), 0.02, 1e-9),
          "heading wrap across positive branch");

    // Negative heading error turns clockwise (left > right)
    {
        BezierPath path;
        check(path.Configure(1000.0, 0.0, 0.0, 0.0), "mixer sign path");
        DriveController drive(4.0, 100.0, 4.0, 10.0);
        check(drive.StartPath(path, {0.0, 0.0, 0.0}, 300.0, 20.0), "mixer sign start");
        const DriveVoltages out = drive.Update(0.01, {0.0, 0.0, -0.3}, 12.0);
        check(out.left > out.right, "negative heading error turns clockwise");
    }

    // Overshoot drives backward and does not settle
    {
        BezierPath path;
        check(path.Configure(100.0, 0.0, 0.0, 0.0), "overshoot path");
        DriveController drive(4.0, 100.0, 4.0, 10.0);
        check(drive.StartPath(path, {0.0, 0.0, 0.0}, 100.0, 100.0), "overshoot start");
        for (int i = 0; i < 1000 && drive.elapsed() < drive.planned_duration(); ++i) {
            const QuinticState s = drive.SampleReference(drive.elapsed());
            drive.Update(0.01, {s.position, 0.0, 0.0}, 12.0);
        }
        double sum = 0.0;
        for (int i = 0; i < 50; ++i) {
            const DriveVoltages out = drive.Update(0.01, {160.0, 0.0, 0.0}, 12.0);
            sum += out.left + out.right;
        }
        check(sum < 0.0, "overshoot drives backward");
        check(drive.active(), "overshoot is not treated as settled");
    }
}

void test_jerry_path_and_multi_waypoint_spline()
{
    const std::string jerry =
        "# path.jerryio export\n"
        "// comments and blank lines ignored\n"
        "\n"
        "0, 0, 40\n"
        "24.0, 0.0, 50\n"
        "48.0, 24.0, 45\n"
        "72.0, 24.0\n";

    const std::vector<Waypoint2> wps = ParseJerryPath(jerry, kMmPerIn);
    check(wps.size() == 4, "ParseJerryPath extracts 4 waypoints");
    check(near(wps[1].x, 24.0 * kMmPerIn, 1e-6) && near(wps[1].y, 0.0, 1e-6) &&
          near(wps[1].speed_hint, 50.0, 1e-6), "ParseJerryPath converts units and parses speed");
    check(near(wps[3].x, 72.0 * kMmPerIn, 1e-6) && near(wps[3].y, 24.0 * kMmPerIn, 1e-6),
          "ParseJerryPath parses 2-column line");

    const std::vector<BezierPath> segs = BuildMultiWaypointPath(wps, 0.5, 0.0);
    check(segs.size() == 3, "BuildMultiWaypointPath creates N-1 segments");

    for (std::size_t i = 0; i + 1 < segs.size(); ++i) {
        check(segs[i].valid() && segs[i + 1].valid(), "spline segments valid");
        const Point2 end_prev = segs[i].PointAt(segs[i].length());
        const Point2 start_next = segs[i + 1].PointAt(0.0);
        check(near(end_prev.x, start_next.x, 1e-6) && near(end_prev.y, start_next.y, 1e-6),
              "multi-waypoint spline is C^0 position continuous");

        const double h_prev = segs[i].HeadingAt(segs[i].length());
        const double h_next = segs[i + 1].HeadingAt(0.0);
        const double h_diff = WrapToNear(h_next, h_prev) - h_prev;
        check(std::fabs(h_diff) < 1e-3, "multi-waypoint spline is C^1 tangent continuous");
    }

    // Explicit endpoint heading constraint honored
    std::vector<Waypoint2> constrained;
    constrained.push_back(Waypoint2(0.0, 0.0, 0.0, true));
    constrained.push_back(Waypoint2(500.0, 300.0, 0.5, true));
    const std::vector<BezierPath> c_segs = BuildMultiWaypointPath(constrained, 0.5, 0.0);
    check(c_segs.size() == 1 && c_segs[0].valid(), "heading-constrained spline valid");
    check(near(c_segs[0].HeadingAt(0.0), 0.0, 1e-6), "explicit start heading honored");
    check(near(c_segs[0].HeadingAt(c_segs[0].length()), 0.5, 1e-6), "explicit end heading honored");
}

void test_ramsete_closed_loop_convergence()
{
    BezierPath path;
    check(path.Configure(1200.0, 450.0, 0.35, 200.0), "RAMSETE test path");
    check(path.BuildVelocityProfile(900.0, 900.0, tuning.lateral_accel_max_mm(),
                                    tuning.track_width_mm(), 0.0, 0.0),
          "RAMSETE test velocity profile");

    const RamseteController ramsete = RamseteController::FromTuning();
    // Start with substantial initial lateral, longitudinal, and heading errors
    Pose2 sim = {-80.0, 120.0, -0.25};
    const double dt = 0.01;
    const double duration = path.profile_duration();
    const int steps = static_cast<int>(duration / dt) + 30;

    for (int i = 0; i <= steps; ++i) {
        const double t = std::min(duration, static_cast<double>(i) * dt);
        const PathProfileState ref = path.SampleProfileAtTime(t);
        const Point2 ref_pt = path.PointAt(ref.distance);
        const double ref_h = path.HeadingAt(ref.distance);
        const double kappa = path.CurvatureAt(ref.distance);
        const Pose2 desired = {ref_pt.x, ref_pt.y, ref_h};

        const RamseteOutput cmd = ramsete.Calculate(
            sim, desired, ref.velocity, ref.velocity * kappa,
            tuning.track_width_mm(), tuning.v_max_mm_s(), 12.0);
        check(std::fabs(cmd.volts.left) <= 12.0 + 1e-9 &&
              std::fabs(cmd.volts.right) <= 12.0 + 1e-9,
              "RAMSETE voltages bounded within +/-12 V");

        // Integrate unicycle kinematics using midpoint heading
        const double mid_h = sim.heading + 0.5 * cmd.omega_rad_s * dt;
        sim.x += cmd.v_mm_s * std::cos(mid_h) * dt;
        sim.y += cmd.v_mm_s * std::sin(mid_h) * dt;
        sim.heading += cmd.omega_rad_s * dt;
    }

    const Point2 end_pt = path.PointAt(path.length());
    const double end_h = path.HeadingAt(path.length());
    const double pos_err = std::hypot(sim.x - end_pt.x, sim.y - end_pt.y);
    const double hdg_err = std::fabs(WrapToNear(sim.heading, end_h) - end_h);
    check(pos_err < 15.0, "RAMSETE closed-loop converges position error < 15 mm");
    check(hdg_err < 0.05, "RAMSETE closed-loop converges heading error < 0.05 rad");

    // Verify CalculateInches wrapper matches Calculate
    const RamseteOutput in_cmd = ramsete.CalculateInches(
        0.0, 0.0, 0.0, 10.0, 2.0, 0.1, 30.0, 0.2, 13.5, 50.0, 12.0);
    const RamseteOutput mm_cmd = ramsete.Calculate(
        {0.0, 0.0, 0.0}, {10.0 * kMmPerIn, 2.0 * kMmPerIn, 0.1},
        30.0 * kMmPerIn, 0.2, 13.5 * kMmPerIn, 50.0 * kMmPerIn, 12.0);
    check(near(in_cmd.v_mm_s, mm_cmd.v_mm_s, 1e-9) &&
          near(in_cmd.omega_rad_s, mm_cmd.omega_rad_s, 1e-9),
          "RamseteController::CalculateInches matches mm Calculate");
}

// ============================================================================
// 7. DistanceWallReset (DSR) & MonteCarloLocalizer (MCL)
// ============================================================================

void test_localization_dsr_and_mcl()
{
    // --- 1. Distance-Sensor Wall Reset (DSR) ---
    {
        WallResetConfig cfg = DefaultWallResetConfig();
        // Front sensor mounted 6 in forward, 2 in right, pointing straight ahead (0 rad)
        const DistanceSensorMount front = {6.0, 2.0, 0.0, true};

        // Robot true pose: (42.0 in, 10.0 in), heading = +10° (tilted off +X wall normal)
        const double h_rad = 10.0 * kDegToRad;
        const double true_x = 42.0;
        const double true_y = 10.0;
        const double sx = true_x + front.offset_x_in * std::cos(h_rad) - front.offset_y_in * std::sin(h_rad);
        const double sy = true_y + front.offset_x_in * std::sin(h_rad) + front.offset_y_in * std::cos(h_rad);
        const double true_range = RaycastFieldWallsIn(sx, sy, h_rad, cfg.half_field_in);
        check(true_range > 0.0, "raycast returns valid wall range");

        // Odometry drifted +3.5 in in X
        const Pose2 drifted = PoseFromInches(true_x + 3.5, true_y, h_rad);
        const DistanceReading good_reading = {true_range, 200, true};
        const WallResetResult res = DistanceWallReset(drifted, front, good_reading, cfg);
        check(res.applied && res.wall == WallAxis::kPosX, "DSR applies +X wall reset");
        check(near(PoseXInches(res.pose), true_x, 1e-6),
              "DSR cosine projection recovers exact robot X");
        check(near(PoseYInches(res.pose), true_y, 1e-6) &&
              near(res.pose.heading, h_rad, 1e-9),
              "DSR preserves orthogonal Y and heading");

        // Outlier rejection: game piece 20 in closer than wall (δ > max_delta_in = 10 in)
        const DistanceReading occluded = {true_range - 20.0, 200, true};
        const WallResetResult occ_res = DistanceWallReset(drifted, front, occluded, cfg);
        check(!occ_res.applied && near(occ_res.pose.x, drifted.x, 1e-9),
              "DSR rejects occluded outlier exceeding max_delta_in");

        // Steep angle rejection (30° > 15° max_wall_angle_rad)
        const Pose2 steep = PoseFromInches(true_x, true_y, 30.0 * kDegToRad);
        const WallResetResult steep_res = DistanceWallReset(steep, front, good_reading, cfg);
        check(!steep_res.applied, "DSR rejects beam angle beyond max_wall_angle_rad");

        // Out-of-range rejection
        const DistanceReading too_close = {2.0, 200, true};
        check(!DistanceWallReset(drifted, front, too_close, cfg).applied,
              "DSR rejects reading below min_range_in");

        // Multi-sensor simultaneous X & Y update via DistanceWallResetAll
        const DistanceSensorMount right = {0.0, 5.0, 0.5 * kPi, true};
        const DistanceSensorMount mounts[2] = {front, right};
        const Pose2 drifted_xy = PoseFromInches(40.0 + 3.0, 35.0 - 2.5, 0.0);
        const DistanceReading reads[2] = {
            {72.0 - (40.0 + 6.0), 200, true}, // front → true X = 40.0
            {72.0 - (35.0 + 5.0), 200, true}  // right → true Y = 35.0
        };
        int applied_count = 0;
        const Pose2 fixed_xy = DistanceWallResetAll(drifted_xy, mounts, reads, 2, cfg, &applied_count);
        check(applied_count == 2, "DistanceWallResetAll applies both orthogonal sensors");
        check(near(PoseXInches(fixed_xy), 40.0, 1e-6) && near(PoseYInches(fixed_xy), 35.0, 1e-6),
              "DistanceWallResetAll corrects both X and Y simultaneously");
    }

    // --- 2. Monte Carlo Localization (MCL) Convergence & Occlusion Resistance ---
    {
        MclConfig cfg = DefaultMclConfig();
        cfg.particle_count = 200;
        cfg.rng_seed = 0x29295D99u;
        MonteCarloLocalizer mcl(cfg);

        const DistanceSensorMount mounts[2] = {
            {6.0, 0.0, 0.0, true},        // Front (+X)
            {0.0, 6.0, 0.5 * kPi, true}   // Right (+Y)
        };
        mcl.SetSensors(mounts, 2);

        // True robot starts at (30 in, 25 in, 0 rad), but MCL initialized with +4 in X / -3.5 in Y bias
        double tx = 30.0;
        double ty = 25.0;
        const double th = 0.0;
        mcl.Init(PoseFromInches(tx + 4.0, ty - 3.5, th), 4.0, 4.0, 0.01);

        // 15 steps moving +1 in/step with exact wall raycasts (front & right sensors)
        for (int step = 0; step < 15; ++step) {
            tx += 1.0;
            const double r_front = RaycastFieldWallsIn(tx + 6.0, ty, th, cfg.half_field_in);
            const double r_right = RaycastFieldWallsIn(tx, ty + 6.0, th + 0.5 * kPi, cfg.half_field_in);
            const DistanceReading reads[2] = {
                {r_front, 200, true},
                {r_right, 200, true}
            };
            mcl.Predict(1.0, 0.0, 0.0);
            mcl.AnchorHeading(th, 0.005);
            check(mcl.UpdateSensors(reads, 2), "MCL updates from valid wall readings");
        }

        const MclEstimate conv = mcl.Estimate();
        const double err_conv = std::hypot(PoseXInches(conv.pose) - tx, PoseYInches(conv.pose) - ty);
        check(conv.valid, "MCL estimate valid after convergence");
        check(err_conv < 1.2, "MCL converges within 1.2 inches of true pose");

        // Occlusion resistance: inject 3 ticks of sudden false close reading (10 in) on front sensor
        for (int occ = 0; occ < 3; ++occ) {
            tx += 0.5;
            const double r_right = RaycastFieldWallsIn(tx, ty + 6.0, th + 0.5 * kPi, cfg.half_field_in);
            const DistanceReading occ_reads[2] = {
                {10.0, 200, true}, // occluded by opponent/game piece
                {r_right, 200, true}
            };
            mcl.Predict(0.5, 0.0, 0.0);
            mcl.AnchorHeading(th, 0.005);
            mcl.UpdateSensors(occ_reads, 2);
        }

        const MclEstimate after_occ = mcl.Estimate();
        const double err_occ = std::hypot(PoseXInches(after_occ.pose) - tx,
                                          PoseYInches(after_occ.pose) - ty);
        check(after_occ.valid && err_occ < 2.5,
              "MCL mixture likelihood resists temporary sensor occlusion without diverging");
    }
}

void test_scoring_sequence_macro()
{
    TuningGuard tg;
    const double cb_home = tuning.chainbar_home_deg;
    const double cb_score = tuning.chainbar_score_deg;
    const double dt = 0.01;

    // 1) All 5 LiftPreset defaults, 0..4 conversions, and 7-stage scoring mappings (0..6)
    check(near(DefaultLiftPresetDeg(LiftPreset::Stow), tuning.lift_stage_0_deg, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Stow), 0.0, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Low), tuning.lift_stage_1_deg, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Low), 180.0, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Mid), tuning.lift_stage_2_deg, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Mid), 420.0, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::High), tuning.lift_stage_3_deg, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::High), 680.0, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Top), tuning.lift_stage_4_deg, 1e-9) &&
          near(DefaultLiftPresetDeg(LiftPreset::Top), 920.0, 1e-9),
          "DefaultLiftPresetDeg matches all 5 presets including Top=920");

    check(kLiftPresetCount == 5 && kScoringStageCount == 7,
          "kLiftPresetCount == 5 and kScoringStageCount == 7");

    check(LiftPresetFromStage(-1) == LiftPreset::Stow &&
          LiftPresetFromStage(0) == LiftPreset::Stow &&
          LiftPresetFromStage(1) == LiftPreset::Low &&
          LiftPresetFromStage(2) == LiftPreset::Mid &&
          LiftPresetFromStage(3) == LiftPreset::High &&
          LiftPresetFromStage(4) == LiftPreset::Top &&
          LiftPresetFromStage(9) == LiftPreset::Top,
          "LiftPresetFromStage maps and clamps all 5 presets");
    check(LiftStageFromPreset(LiftPreset::Stow) == 0 &&
          LiftStageFromPreset(LiftPreset::Low) == 1 &&
          LiftStageFromPreset(LiftPreset::Mid) == 2 &&
          LiftStageFromPreset(LiftPreset::High) == 3 &&
          LiftStageFromPreset(LiftPreset::Top) == 4,
          "LiftStageFromPreset round-trips all 5 presets");

    const LiftPreset expected_lift_presets[kScoringStageCount] = {
        LiftPreset::Stow,
        LiftPreset::Stow,
        LiftPreset::Stow,
        LiftPreset::Low,
        LiftPreset::Mid,
        LiftPreset::High,
        LiftPreset::Top
    };
    for (int s = 0; s < kScoringStageCount; ++s) {
        check(ScoringStageLiftPreset(s) == expected_lift_presets[s],
              "ScoringStageLiftPreset maps stage 0..6 correctly");
        check(ScoringStageUsesCascade(s) == (s >= 3),
              "ScoringStageUsesCascade true iff stage in 3..6");
        check(ScoringStageIsScoring(s) == (s >= 1),
              "ScoringStageIsScoring true iff stage in 1..6");
    }
    check(!ScoringStageUsesCascade(-1) && !ScoringStageUsesCascade(7) &&
          !ScoringStageIsScoring(-1) && !ScoringStageIsScoring(7),
          "ScoringStage helpers reject out-of-range stages");

    // 2) Stages 1 & 2: UP -> Lift=Stow + CB=180 -> Wait for solenoid open -> release_delay_s -> CB=0 -> Idle (preserving current_stage)
    ScoringSequenceMacro macro = ScoringSequenceMacro::FromTuning();
    macro.Reset(0, false, false, true);
    check(near(macro.double_tap_window_s(), tuning.lift_down_double_tap_s, 1e-9) &&
          near(macro.release_delay_s(), tuning.scoring_release_delay_s, 1e-9),
          "ScoringSequenceMacro::FromTuning loads double-tap & release delay");

    for (int stage = 1; stage <= 2; ++stage) {
        const ScoringCommand up_cmd = macro.Update(dt, true, false, true, true, true, cb_home, cb_score);
        check(up_cmd.set_lift_target && up_cmd.lift_preset == LiftPreset::Stow &&
              up_cmd.set_chainbar_target && near(up_cmd.chainbar_target_deg, cb_score, 1e-9) &&
              up_cmd.stage == stage && up_cmd.phase == ScoringPhase::MovingToScore &&
              !up_cmd.jumped_to_base,
              "Stage 1/2 UP commands Lift=Stow and CB=180");

        // Held UP does not re-trigger; waiting for CB to settle
        const ScoringCommand moving = macro.Update(dt, true, false, true, true, false, cb_home, cb_score);
        check(moving.phase == ScoringPhase::MovingToScore && !moving.set_chainbar_target,
              "Stage 1/2 stays in MovingToScore while CB is moving");

        // Once settled, transitions to WaitingForRelease and holds CB at 180 while clamp closed
        const ScoringCommand settled = macro.Update(dt, false, false, true, true, true, cb_home, cb_score);
        check(settled.phase == ScoringPhase::WaitingForRelease &&
              !settled.set_chainbar_target && !settled.set_lift_target,
              "Stage 1/2 enters WaitingForRelease once settled");
        for (int i = 0; i < 5; ++i) {
            const ScoringCommand wait_cmd = macro.Update(dt, false, false, true, true, true, cb_home, cb_score);
            check(wait_cmd.phase == ScoringPhase::WaitingForRelease,
                  "Stage 1/2 holds in WaitingForRelease while clamp closed");
        }

        // Open clamp solenoid -> ReleaseDelay
        const ScoringCommand open_cmd = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        check(open_cmd.phase == ScoringPhase::ReleaseDelay && !open_cmd.set_chainbar_target,
              "Solenoid open triggers ReleaseDelay");

        // Respects release_delay_s (0.15s = 15 ticks at 0.01s) before returning CB
        for (int i = 0; i < 14; ++i) {
            const ScoringCommand dly = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
            check(dly.phase == ScoringPhase::ReleaseDelay && !dly.set_chainbar_target,
                  "ReleaseDelay waits full scoring_release_delay_s before retracting CB");
        }
        const ScoringCommand ret_cb = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        check(ret_cb.phase == ScoringPhase::ReturningChainbar &&
              ret_cb.set_chainbar_target && near(ret_cb.chainbar_target_deg, cb_home, 1e-9) &&
              !ret_cb.set_lift_target,
              "Stage 1/2 returns CB -> 0 after release_delay_s without extra lift move");

        // Wait for CB settle -> transitions straight to Idle preserving current_stage
        const ScoringCommand cb_moving = macro.Update(dt, false, false, false, true, false, cb_home, cb_score);
        check(cb_moving.phase == ScoringPhase::ReturningChainbar,
              "ReturningChainbar waits for chainbar_settled");
        const ScoringCommand done_cmd = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        check(done_cmd.phase == ScoringPhase::Idle && macro.current_stage() == stage,
              "Stage 1/2 finishes in Idle keeping current_stage so next UP advances");

        // Re-close clamp before next stage
        macro.Update(dt, false, false, true, true, true, cb_home, cb_score);
    }

    // 3) Stages 3-6: simultaneous Cascade+CB move, CB -> 0 FIRST while lift stays up, then Lift -> Stow -> Idle
    for (int stage = 3; stage < kScoringStageCount; ++stage) {
        const ScoringCommand up_cmd = macro.Update(dt, true, false, true, true, true, cb_home, cb_score);
        check(up_cmd.set_lift_target && up_cmd.lift_preset == expected_lift_presets[stage] &&
              up_cmd.set_chainbar_target && near(up_cmd.chainbar_target_deg, cb_score, 1e-9) &&
              up_cmd.stage == stage && up_cmd.phase == ScoringPhase::MovingToScore,
              "Stage 3-6 UP commands Cascade Lift preset and CB=180 simultaneously");

        // Requires BOTH lift_settled AND chainbar_settled
        check(macro.Update(dt, false, false, true, true, false, cb_home, cb_score).phase == ScoringPhase::MovingToScore,
              "Stage 3-6 waits if only lift settled");
        check(macro.Update(dt, false, false, true, false, true, cb_home, cb_score).phase == ScoringPhase::MovingToScore,
              "Stage 3-6 waits if only chainbar settled");
        check(macro.Update(dt, false, false, true, true, true, cb_home, cb_score).phase == ScoringPhase::WaitingForRelease,
              "Stage 3-6 enters WaitingForRelease once both lift & CB settle");

        // Solenoid open -> ReleaseDelay -> ReturningChainbar (lift NOT commanded yet)
        macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        ScoringCommand ret_cb = {};
        for (int i = 0; i < 15; ++i) {
            ret_cb = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        }
        check(ret_cb.phase == ScoringPhase::ReturningChainbar &&
              ret_cb.set_chainbar_target && near(ret_cb.chainbar_target_deg, cb_home, 1e-9) &&
              !ret_cb.set_lift_target,
              "Stage 3-6 returns CB -> 0 FIRST while lift stays raised");

        // While CB is returning, lift stays raised; once CB settles -> ReturningLift commands Lift -> Stow
        check(macro.Update(dt, false, false, false, true, false, cb_home, cb_score).phase == ScoringPhase::ReturningChainbar,
              "Stage 3-6 holds lift raised until CB settles at 0");
        const ScoringCommand ret_lift = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        check(ret_lift.phase == ScoringPhase::ReturningLift &&
              ret_lift.set_lift_target && ret_lift.lift_preset == LiftPreset::Stow &&
              !ret_lift.set_chainbar_target,
              "Stage 3-6 commands Lift -> Stow only after CB settles at 0");

        // Wait for lift settle -> Idle keeping current_stage
        check(macro.Update(dt, false, false, false, false, true, cb_home, cb_score).phase == ScoringPhase::ReturningLift,
              "Stage 3-6 stays in ReturningLift until lift settles");
        const ScoringCommand done_cmd = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
        check(done_cmd.phase == ScoringPhase::Idle && macro.current_stage() == stage,
              "Stage 3-6 finishes in Idle keeping current_stage");

        macro.Update(dt, false, false, true, true, true, cb_home, cb_score);
    }

    // Extra UP at stage 6 clamps at stage 6
    const ScoringCommand clamp_top = macro.Update(dt, true, false, true, true, true, cb_home, cb_score);
    check(clamp_top.stage == 6 && clamp_top.lift_preset == LiftPreset::Top,
          "extra UP at stage 6 clamps at stage 6 (Top)");
    macro.Update(dt, false, false, true, true, true, cb_home, cb_score);

    // 4) Early solenoid open during MovingToScore skips WaitingForRelease once settled
    macro.Reset(2, false, false, true);
    macro.Update(dt, true, false, true, true, true, cb_home, cb_score); // -> stage 3 MovingToScore
    const ScoringCommand early_open = macro.Update(dt, false, false, false, false, false, cb_home, cb_score);
    check(early_open.phase == ScoringPhase::MovingToScore,
          "early solenoid open during MovingToScore stays in MovingToScore until settled");
    const ScoringCommand after_early = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
    check(after_early.phase == ScoringPhase::ReleaseDelay,
          "early solenoid open transitions straight to ReleaseDelay when settled");

    // 5) Dry-run when clamp starts already open (holds at 180 instead of snapping back)
    macro.Reset(0, false, false, false);
    const ScoringCommand dry_up = macro.Update(dt, true, false, false, true, true, cb_home, cb_score);
    check(dry_up.stage == 1 && dry_up.phase == ScoringPhase::MovingToScore,
          "dry-run UP starts MovingToScore even with clamp open");
    const ScoringCommand dry_wait = macro.Update(dt, false, false, false, true, true, cb_home, cb_score);
    check(dry_wait.phase == ScoringPhase::WaitingForRelease,
          "dry-run with clamp already open holds at 180 in WaitingForRelease");
    for (int i = 0; i < 10; ++i) {
        check(macro.Update(dt, false, false, false, true, true, cb_home, cb_score).phase == ScoringPhase::WaitingForRelease,
              "dry-run keeps holding at 180 until clamp closes and opens");
    }
    macro.Update(dt, false, false, true, true, true, cb_home, cb_score);  // close clamp
    const ScoringCommand dry_rel = macro.Update(dt, false, false, false, true, true, cb_home, cb_score); // open clamp
    check(dry_rel.phase == ScoringPhase::ReleaseDelay,
          "closing then opening clamp triggers release after dry-run");

    // 6) Slow DOWN steps back 1 stage at a time (4 -> 3 -> 2 -> 1 -> 0)
    macro.Reset(4, false, false, true);
    for (int expected = 3; expected >= 0; --expected) {
        const ScoringCommand dn = macro.Update(dt, false, true, true, true, true, cb_home, cb_score);
        check(dn.stage == expected && !dn.jumped_to_base,
              "single DOWN steps back -1 stage");
        if (expected >= 1) {
            check(dn.phase == ScoringPhase::MovingToScore &&
                  dn.set_lift_target && dn.lift_preset == expected_lift_presets[expected] &&
                  dn.set_chainbar_target && near(dn.chainbar_target_deg, cb_score, 1e-9),
                  "DOWN to stage >= 1 targets that stage's preset and CB=180");
        } else {
            check(dn.phase == ScoringPhase::Idle &&
                  dn.set_lift_target && dn.lift_preset == LiftPreset::Stow &&
                  dn.set_chainbar_target && near(dn.chainbar_target_deg, cb_home, 1e-9),
                  "single DOWN to stage 0 commands Lift=Stow & CB=0");
        }
        macro.Update(dt, false, false, true, true, true, cb_home, cb_score);
        macro.Update(0.40, false, false, true, true, true, cb_home, cb_score);
        check(!macro.double_tap_armed(), "double-tap disarms after window expires");
    }

    // 7) Double-tap DOWN resets to Stage 0 Base:
    //    (a) From non-cascade stage 2 -> Idle immediately with Stow & CB=0
    macro.Reset(2, false, false, true);
    const ScoringCommand d2_first = macro.Update(dt, false, true, true, true, true, cb_home, cb_score);
    check(d2_first.stage == 1 && !d2_first.jumped_to_base && macro.double_tap_armed(),
          "1st DOWN from stage 2 steps to stage 1 and arms double-tap");
    macro.Update(0.05, false, false, true, true, true, cb_home, cb_score);
    const ScoringCommand d2_second = macro.Update(0.05, false, true, true, true, true, cb_home, cb_score);
    check(d2_second.stage == 0 && d2_second.jumped_to_base &&
          d2_second.phase == ScoringPhase::Idle &&
          d2_second.set_lift_target && d2_second.lift_preset == LiftPreset::Stow &&
          d2_second.set_chainbar_target && near(d2_second.chainbar_target_deg, cb_home, 1e-9),
          "double-tap DOWN from non-cascade stage jumps straight to Stage 0 Idle");
    check(!macro.double_tap_armed(), "double-tap disarms after jump to base");

    //    (b) Safe CB-before-lift retraction when aborting a cascade stage (stage >= 3)
    macro.Reset(4, false, false, true);
    macro.Update(dt, true, false, true, true, true, cb_home, cb_score); // stage 5 MovingToScore
    macro.Update(dt, false, false, true, false, false, cb_home, cb_score);
    const ScoringCommand dc_first = macro.Update(dt, false, true, true, false, false, cb_home, cb_score);
    check(dc_first.stage == 4 && dc_first.phase == ScoringPhase::MovingToScore && !dc_first.jumped_to_base,
          "1st DOWN during cascade stage 5 steps to stage 4");
    macro.Update(0.05, false, false, true, false, false, cb_home, cb_score);
    const ScoringCommand dc_second = macro.Update(0.05, false, true, true, false, false, cb_home, cb_score);
    check(dc_second.stage == 0 && dc_second.jumped_to_base &&
          dc_second.phase == ScoringPhase::ReturningChainbar &&
          !dc_second.set_lift_target &&
          dc_second.set_chainbar_target && near(dc_second.chainbar_target_deg, cb_home, 1e-9),
          "double-tap DOWN aborting cascade stage retracts CB -> 0 FIRST before Lift -> Stow");
    check(macro.Update(dt, false, false, true, false, false, cb_home, cb_score).phase == ScoringPhase::ReturningChainbar,
          "cascade abort keeps lift up until CB settles at 0");
    const ScoringCommand dc_lift = macro.Update(dt, false, false, true, false, true, cb_home, cb_score);
    check(dc_lift.phase == ScoringPhase::ReturningLift &&
          dc_lift.set_lift_target && dc_lift.lift_preset == LiftPreset::Stow,
          "cascade abort lowers Lift -> Stow once CB settles at 0");
    const ScoringCommand dc_done = macro.Update(dt, false, false, true, true, true, cb_home, cb_score);
    check(dc_done.phase == ScoringPhase::Idle && macro.current_stage() == 0,
          "cascade abort completes in Idle at Stage 0");

    // 8) Simultaneous UP + DOWN ignored cleanly
    macro.Reset(3, false, false, true);
    const ScoringCommand both = macro.Update(dt, true, true, true, true, true, cb_home, cb_score);
    check(!both.set_lift_target && !both.set_chainbar_target &&
          macro.current_stage() == 3 && macro.current_phase() == ScoringPhase::Idle,
          "simultaneous UP+DOWN rising edges ignored safely");
    macro.Update(dt, false, false, true, true, true, cb_home, cb_score);

    // 9) Manual override aborts active phase while preserving current_stage
    macro.Reset(3, false, false, true);
    macro.Update(dt, true, false, true, true, true, cb_home, cb_score); // stage 4 MovingToScore
    macro.Update(dt, false, false, true, true, true, cb_home, cb_score); // WaitingForRelease
    check(macro.current_stage() == 4 && macro.current_phase() == ScoringPhase::WaitingForRelease,
          "macro active in WaitingForRelease at stage 4 before override");
    macro.OnManualOverride(false, false, true);
    check(macro.current_phase() == ScoringPhase::Idle &&
          macro.current_stage() == 4 &&
          !macro.double_tap_armed(),
          "OnManualOverride aborts active phase to Idle while preserving current_stage");
    const ScoringCommand post_ovr = macro.Update(dt, true, false, true, true, true, cb_home, cb_score);
    check(post_ovr.stage == 5 && post_ovr.phase == ScoringPhase::MovingToScore,
          "UP after manual override advances from preserved stage 4 -> 5");

    // 10) Full closed-loop physics simulation: LiftAdrcCore + ChainbarController + PneumaticClamp + ScoringSequenceMacro (0 -> 1 -> 2 -> 3 -> 4 -> 5 -> 6)
    LiftAdrcCore lift(LiftConfig::FromTuning());
    ChainbarController cb(ChainbarConfig::FromTuning());
    PneumaticClamp clamp(tuning.clamp_extended_is_closed);
    ScoringSequenceMacro sim_macro = ScoringSequenceMacro::FromTuning();

    lift.Reset(0.0);
    cb.Reset(0.0);
    clamp.Reset(true);
    sim_macro.Reset(0, false, false, clamp.is_closed());

    double lift_pos = 0.0;
    double lift_vel = 0.0;
    double cb_pos = 0.0;
    double cb_vel = 0.0;

    auto step_plants = [&](const ScoringCommand& cmd) {
        if (cmd.set_lift_target) {
            check(lift.SetTarget(DefaultLiftPresetDeg(cmd.lift_preset)),
                  "closed-loop macro lift target accepted");
        }
        if (cmd.set_chainbar_target) {
            check(cb.SetTarget(cmd.chainbar_target_deg),
                  "closed-loop macro chainbar target accepted");
        }
        const double u_lift = lift.Update(dt, lift_pos, lift_pos, 12.0, true, lift_pos);
        const double u_cb = cb.Update(dt, cb_pos, 12.0);
        for (int sub = 0; sub < 5; ++sub) {
            const double sdt = dt / 5.0;
            const double lift_fric = tuning.lift_kS * std::tanh(lift_vel / 15.0) + tuning.lift_kV * lift_vel;
            const double lift_acc = tuning.lift_b0 * (u_lift - tuning.lift_kG - lift_fric);
            lift_vel += lift_acc * sdt;
            lift_pos += lift_vel * sdt;
            if (lift_pos < 0.0) {
                lift_pos = 0.0;
                if (lift_vel < 0.0) lift_vel = 0.0;
            }

            const double cb_acc = 260.0 * u_cb - 14.0 * cb_vel;
            cb_vel += cb_acc * sdt;
            cb_pos += cb_vel * sdt;
        }
    };

    for (int stage = 1; stage < kScoringStageCount; ++stage) {
        clamp.Close();
        // Sync previous clamp state if needed before pressing UP
        ScoringCommand pre = sim_macro.Update(dt, false, false, clamp.is_closed(),
                                              lift.is_settled(), cb.is_settled(), cb_home, cb_score);
        step_plants(pre);

        // Rising edge UP starts stage
        ScoringCommand cmd = sim_macro.Update(dt, true, false, clamp.is_closed(),
                                              lift.is_settled(), cb.is_settled(), cb_home, cb_score);
        check(cmd.stage == stage && cmd.phase == ScoringPhase::MovingToScore,
              "closed-loop simulation enters MovingToScore for stage");
        step_plants(cmd);

        // Run until WaitingForRelease
        for (int tick = 0; tick < 600 && sim_macro.current_phase() != ScoringPhase::WaitingForRelease; ++tick) {
            cmd = sim_macro.Update(dt, false, false, clamp.is_closed(),
                                   lift.is_settled(), cb.is_settled(), cb_home, cb_score);
            step_plants(cmd);
        }
        check(sim_macro.current_phase() == ScoringPhase::WaitingForRelease,
              "closed-loop simulation reaches WaitingForRelease");

        const double expected_lift_deg = DefaultLiftPresetDeg(expected_lift_presets[stage]);
        check(std::fabs(lift_pos - expected_lift_deg) < 6.0 &&
              std::fabs(cb_pos - cb_score) <= tuning.chainbar_pos_tol_deg + 1.0,
              "closed-loop simulation reaches exact Lift & CB targets at WaitingForRelease");

        // Open pneumatic clamp to score game piece
        clamp.Open();
        bool saw_returning_cb = false;
        bool saw_returning_lift = false;
        for (int tick = 0; tick < 600 && sim_macro.current_phase() != ScoringPhase::Idle; ++tick) {
            cmd = sim_macro.Update(dt, false, false, clamp.is_closed(),
                                   lift.is_settled(), cb.is_settled(), cb_home, cb_score);
            if (cmd.phase == ScoringPhase::ReturningChainbar) {
                saw_returning_cb = true;
                if (stage >= 3) {
                    check(lift_pos > expected_lift_deg - 15.0,
                          "closed-loop cascade stage holds lift up while CB returns");
                }
            }
            if (cmd.phase == ScoringPhase::ReturningLift) {
                saw_returning_lift = true;
                check(std::fabs(cb_pos - cb_home) <= tuning.chainbar_pos_tol_deg + 1.0,
                      "closed-loop cascade stage only lowers lift after CB settles at 0");
            }
            step_plants(cmd);
        }
        check(saw_returning_cb, "closed-loop simulation executed ReturningChainbar");
        check(saw_returning_lift == (stage >= 3),
              "closed-loop simulation executed ReturningLift iff cascade stage >= 3");
        check(sim_macro.current_phase() == ScoringPhase::Idle &&
              sim_macro.current_stage() == stage,
              "closed-loop simulation finishes stage in Idle preserving current_stage");
        check(std::fabs(cb_pos - cb_home) <= tuning.chainbar_pos_tol_deg + 1.0 &&
              std::fabs(lift_pos - 0.0) < 3.0,
              "closed-loop simulation stows both CB and Lift cleanly at 0 deg");
    }
}

void test_missing_hardware_fallbacks()
{
    // 1) AverageInstalledMotorPair handles 2, 1, 0 installed motors and non-finite readings
    check(near(AverageInstalledMotorPair(true, 100.0, true, 120.0), 110.0, 1e-9),
          "AverageInstalledMotorPair averages when both motors installed");
    check(near(AverageInstalledMotorPair(true, 100.0, false, 999.0), 100.0, 1e-9),
          "AverageInstalledMotorPair uses first motor when second missing");
    check(near(AverageInstalledMotorPair(false, 999.0, true, 120.0), 120.0, 1e-9),
          "AverageInstalledMotorPair uses second motor when first missing");
    check(near(AverageInstalledMotorPair(false, 100.0, false, 120.0), 0.0, 1e-9),
          "AverageInstalledMotorPair returns 0.0 when both missing");
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double inf_val = std::numeric_limits<double>::infinity();
    check(near(AverageInstalledMotorPair(true, nan_val, true, 85.0), 85.0, 1e-9),
          "AverageInstalledMotorPair ignores NaN reading when other is valid");
    check(near(AverageInstalledMotorPair(true, inf_val, false, 0.0), 0.0, 1e-9),
          "AverageInstalledMotorPair returns 0.0 when only installed reading is Inf");

    // 2) ResolveDualMotorPositions mirrors single installed motor to prevent false FaultDesync
    double l_out = -1.0;
    double r_out = -1.0;
    check(ResolveDualMotorPositions(true, 200.0, true, 210.0, l_out, r_out) &&
          near(l_out, 200.0, 1e-9) && near(r_out, 210.0, 1e-9),
          "ResolveDualMotorPositions preserves distinct readings when both motors installed");
    check(ResolveDualMotorPositions(true, 315.0, false, 0.0, l_out, r_out) &&
          near(l_out, 315.0, 1e-9) && near(r_out, 315.0, 1e-9),
          "ResolveDualMotorPositions mirrors left motor when right is missing");
    check(ResolveDualMotorPositions(false, 0.0, true, 425.0, l_out, r_out) &&
          near(l_out, 425.0, 1e-9) && near(r_out, 425.0, 1e-9),
          "ResolveDualMotorPositions mirrors right motor when left is missing");
    check(!ResolveDualMotorPositions(false, 50.0, false, 60.0, l_out, r_out) &&
          near(l_out, 0.0, 1e-9) && near(r_out, 0.0, 1e-9),
          "ResolveDualMotorPositions returns false and zeroes when both motors missing");
    check(!ResolveDualMotorPositions(true, nan_val, true, inf_val, l_out, r_out) &&
          near(l_out, 0.0, 1e-9) && near(r_out, 0.0, 1e-9),
          "ResolveDualMotorPositions rejects all-non-finite readings");

    // 3) LiftAdrcCore with 1 missing lift motor climbs to 680° without tripping FaultDesync
    LiftConfig cfg = LiftConfig::FromTuning();
    LiftAdrcCore lift(cfg);
    lift.Reset(0.0);
    const double target_high = DefaultLiftPresetDeg(LiftPreset::High);
    check(lift.SetTarget(target_high), "single-motor lift accepts High target");
    double pos = 0.0;
    double vel = 0.0;
    const double dt = 0.01;
    for (int i = 0; i < 450; ++i) {
        double p_l = 0.0;
        double p_r = 0.0;
        const bool ok = ResolveDualMotorPositions(true, pos, false, 0.0, p_l, p_r);
        check(ok, "ResolveDualMotorPositions stays valid during single-motor lift run");
        const double u = lift.Update(dt, p_l, p_r, 12.0, false, 0.0);
        check(!lift.has_desync_fault(), "single-motor lift never trips FaultDesync");
        const double acc = cfg.b0 * (u - cfg.kG - cfg.kS * std::tanh(vel / 15.0) - cfg.kV * vel);
        vel += acc * dt;
        pos += vel * dt;
        if (pos < 0.0) { pos = 0.0; if (vel < 0.0) vel = 0.0; }
    }
    check(near(pos, target_high, 2.0), "single-motor lift converges to 680 deg without FaultDesync");
}

void test_auton_telemetry_default_and_static_drive_controller_reuse()
{
    // 1) Auton SD-card telemetry must default to disabled
    check(!tuning.enable_auton_telemetry, "enable_auton_telemetry defaults to false");

    TuningGuard tg;

    // 2) Reuse static BSS-style DriveController and BezierPath across multiple runs
    static BezierPath path;
    static DriveController ctrl;
    const DriveController* const ctrl_addr = &ctrl;

    auto run_closed_loop = [&](double dx_mm, double dy_mm, double end_heading_rad,
                               const char* label) {
        check(path.Configure(dx_mm, dy_mm, end_heading_rad, tuning.min_turn_radius_mm()),
              label);
        ctrl.SyncFromTuning();
        check(!ctrl.active() && !ctrl.faulted() &&
              ctrl.mode() == DriveMode::Idle &&
              ctrl.exit_reason() == MotionExitReason::None &&
              near(ctrl.elapsed(), 0.0, 1e-12),
              "SyncFromTuning resets DriveController state to Idle");

        MotionExitParams exit_params = MotionExitParams::FromTuning();
        exit_params.enable_stall_exit = true;
        ctrl.SetExitParams(exit_params);
        check(ctrl.StartPath(path, {0.0, 0.0, 0.0},
                             tuning.v_max_mm_s(), tuning.a_max_mm_s2(),
                             0.0, 0.0, true),
              "static DriveController StartPath succeeds");

        Pose2 pose = {0.0, 0.0, 0.0};
        double v_long = 0.0;
        double omega = 0.0;
        const double dt = 0.01;
        const double drive_b0 = tuning.drive_b0_mm();
        const double turn_b0 = tuning.turn_b0_rad();

        for (int step = 0; step < 800 && ctrl.active(); ++step) {
            const DriveVoltages out = ctrl.Update(dt, pose, tuning.max_voltage);
            const double applied_long = 0.5 * (out.left + out.right);
            const double applied_turn = 0.5 * (out.left - out.right);
            v_long += drive_b0 * applied_long * dt;
            omega += turn_b0 * applied_turn * dt;
            pose.x += v_long * std::cos(pose.heading) * dt;
            pose.y += v_long * std::sin(pose.heading) * dt;
            pose.heading += omega * dt;
        }

        check(!ctrl.active() && !ctrl.faulted(), "reused DriveController finishes without fault");
        check(ctrl.exit_reason() == MotionExitReason::SettledSmall ||
              ctrl.exit_reason() == MotionExitReason::SettledLarge,
              "reused DriveController converges to settle exit");
        const double pos_err = std::hypot(pose.x - dx_mm, pose.y - dy_mm);
        const double head_err = std::fabs(WrapToNear(pose.heading, end_heading_rad) - end_heading_rad);
        check(pos_err <= tuning.large_pos_tol_mm(),
              "reused DriveController reaches target position within tolerance");
        check(head_err <= tuning.large_heading_tol_rad(),
              "reused DriveController reaches target heading within tolerance");
    };

    // Run 1: straight drive with default tuning
    run_closed_loop(400.0, 0.0, 0.0, "static DriveController run 1 straight config");

    // Run 2: modify tuning.drive_settle_time, resync in-place, and run curved Bezier path
    tuning.drive_settle_time = 0.35;
    run_closed_loop(500.0, 200.0, 0.3, "static DriveController run 2 curved config");

    // Run 3: modify tuning.drive_settle_time again, resync in-place, and run reverse-heading curve
    tuning.drive_settle_time = 0.65;
    run_closed_loop(350.0, -150.0, -0.25, "static DriveController run 3 curved config");

    // Confirm SyncFromTuning() actually updates internal longitudinal LADRC gains in-place
    check(path.Configure(300.0, 0.0, 0.0, tuning.min_turn_radius_mm()), "gain-check path config");
    tuning.drive_settle_time = 0.25;
    ctrl.SyncFromTuning();
    check(ctrl.StartPath(path, {0.0, 0.0, 0.0},
                         tuning.v_max_mm_s(), tuning.a_max_mm_s2(),
                         0.0, 0.0, true),
          "gain-check StartPath fast settle");
    const DriveVoltages fast_v = ctrl.Update(0.01, {-20.0, 0.0, 0.0}, tuning.max_voltage);

    tuning.drive_settle_time = 0.80;
    ctrl.SyncFromTuning();
    check(ctrl.StartPath(path, {0.0, 0.0, 0.0},
                         tuning.v_max_mm_s(), tuning.a_max_mm_s2(),
                         0.0, 0.0, true),
          "gain-check StartPath slow settle");
    const DriveVoltages slow_v = ctrl.Update(0.01, {-20.0, 0.0, 0.0}, tuning.max_voltage);

    check(fast_v.left > slow_v.left + 0.1,
          "SyncFromTuning reloads drive_settle_time into longitudinal LADRC gains");
    check(&ctrl == ctrl_addr, "static DriveController address unchanged across all runs");
}

void test_low_battery_invariance()
{
    TuningGuard tg;

    // 1) BatteryHeadroomScale bounds and nominal behavior
    check(near(BatteryHeadroomScale(12.0, 12.0), 1.0, 1e-9),
          "BatteryHeadroomScale returns 1.0 at nominal 12 V");
    check(near(BatteryHeadroomScale(9.0, 12.0), 0.75, 1e-9),
          "BatteryHeadroomScale scales linearly to 0.75 at 9 V");
    check(near(BatteryHeadroomScale(3.0, 12.0), 0.45, 1e-9),
          "BatteryHeadroomScale clamps at min_scale 0.45");
    check(near(BatteryHeadroomScale(14.0, 12.0), 1.0, 1e-9),
          "BatteryHeadroomScale clamps at 1.0 above nominal");
    check(near(BatteryHeadroomScale(-1.0, 12.0), 1.0, 1e-9),
          "BatteryHeadroomScale returns 1.0 on invalid supply");

    // 2) RAMSETE voltage invariance under low battery (9.5 V vs 12.0 V for sub-ceiling speeds)
    const RamseteController ramsete = RamseteController::FromTuning();
    const Pose2 cur = {0.0, 0.0, 0.0};
    const Pose2 des = {20.0, 5.0, 0.02};
    const RamseteOutput out_12v = ramsete.Calculate(
        cur, des, 600.0, 0.2, tuning.track_width_mm(), tuning.v_max_mm_s(), 12.0);
    const RamseteOutput out_9v = ramsete.Calculate(
        cur, des, 600.0, 0.2, tuning.track_width_mm(), tuning.v_max_mm_s(), 9.5);
    check(near(out_12v.volts.left, out_9v.volts.left, 1e-9) &&
          near(out_12v.volts.right, out_9v.volts.right, 1e-9),
          "RAMSETE outputs identical calibrated voltages at 9.5 V and 12.0 V below ceiling");

    const RamseteOutput out_sat = ramsete.Calculate(
        cur, des, tuning.v_max_mm_s(), 0.0, tuning.track_width_mm(), tuning.v_max_mm_s(), 9.5);
    check(std::fabs(out_sat.volts.left) <= 9.5 + 1e-9 &&
          std::fabs(out_sat.volts.right) <= 9.5 + 1e-9,
          "RAMSETE still clamps cleanly to 9.5 V supply limit when above headroom");

    // 3) DriveController straight & curved Bezier tracking at 9.0 V low battery
    auto run_low_batt_drive = [&](double dx_mm, double dy_mm, double end_h, const char* label) {
        BezierPath path;
        check(path.Configure(dx_mm, dy_mm, end_h, tuning.min_turn_radius_mm()), label);
        DriveController ctrl;
        ctrl.SyncFromTuning();
        MotionExitParams exit_params = MotionExitParams::FromTuning();
        exit_params.enable_stall_exit = true;
        ctrl.SetExitParams(exit_params);
        check(ctrl.StartPath(path, {0.0, 0.0, 0.0},
                             tuning.v_max_mm_s(), tuning.a_max_mm_s2(),
                             0.0, 0.0, true, -1.0, 9.0),
              "DriveController StartPath succeeds at 9.0 V low battery");

        Pose2 pose = {0.0, 0.0, 0.0};
        double v_long = 0.0;
        double omega = 0.0;
        const double dt = 0.01;
        const double drive_b0 = tuning.drive_b0_mm();
        const double turn_b0 = tuning.turn_b0_rad();

        for (int step = 0; step < 900 && ctrl.active(); ++step) {
            const DriveVoltages out = ctrl.Update(dt, pose, 9.0);
            check(std::fabs(out.left) <= 9.0 + 1e-9 && std::fabs(out.right) <= 9.0 + 1e-9,
                  "low-battery DriveController outputs bounded by 9.0 V");
            const double applied_long = 0.5 * (out.left + out.right);
            const double applied_turn = 0.5 * (out.left - out.right);
            v_long += drive_b0 * applied_long * dt;
            omega += turn_b0 * applied_turn * dt;
            pose.x += v_long * std::cos(pose.heading) * dt;
            pose.y += v_long * std::sin(pose.heading) * dt;
            pose.heading += omega * dt;
        }

        check(!ctrl.active() && !ctrl.faulted(), "low-battery DriveController settles without fault");
        check(ctrl.exit_reason() == MotionExitReason::SettledSmall ||
              ctrl.exit_reason() == MotionExitReason::SettledLarge,
              "low-battery DriveController exits via settle criterion");
        const double pos_err = std::hypot(pose.x - dx_mm, pose.y - dy_mm);
        const double head_err = std::fabs(WrapToNear(pose.heading, end_h) - end_h);
        check(pos_err <= tuning.large_pos_tol_mm(),
              "low-battery DriveController converges within position tolerance");
        check(head_err <= tuning.large_heading_tol_rad(),
              "low-battery DriveController converges within heading tolerance");
    };

    run_low_batt_drive(600.0, 0.0, 0.0, "9.0 V straight Bezier config");
    run_low_batt_drive(500.0, 200.0, 0.30, "9.0 V curved Bezier config");

    // 4) LiftAdrcCore climb to High (680 deg) and Top (920 deg) at 9.0 V low battery
    LiftConfig lcfg = LiftConfig::FromTuning();
    LiftAdrcCore lift(lcfg);
    lift.Reset(0.0);
    double pos = 0.0;
    double vel = 0.0;
    const double dt = 0.01;
    const double targets[2] = {
        DefaultLiftPresetDeg(LiftPreset::High),
        DefaultLiftPresetDeg(LiftPreset::Top)
    };
    for (int t = 0; t < 2; ++t) {
        check(lift.SetTarget(targets[t]), "low-battery lift accepts High/Top target");
        for (int i = 0; i < 450; ++i) {
            const double u = lift.Update(dt, pos, pos, 9.0, true, pos);
            check(std::fabs(u) <= 9.0 + 1e-9, "low-battery lift voltage bounded by 9.0 V");
            const double fric = lcfg.kS * std::tanh(vel / 15.0) + lcfg.kV * vel;
            const double acc = lcfg.b0 * (u - lcfg.kG - fric);
            vel += acc * dt;
            pos += vel * dt;
            if (pos < 0.0) { pos = 0.0; if (vel < 0.0) vel = 0.0; }
        }
        check(near(pos, targets[t], 2.0) && lift.is_settled(),
              "low-battery LiftAdrcCore reaches High/Top within 2.0 deg at 9.0 V");
    }
}

} // namespace

int main()
{
    test_safety();
    test_bezier();
    test_quintic_and_trapezoidal_profiles();
    test_odometry_tracking_and_arc_offset();
    test_ladrc_zoh_and_large_dt();
    test_telemetry_ring_buffer();
    test_lift_adrc_core();
    test_scoring_sequence_macro();
    test_missing_hardware_fallbacks();
    test_chainbar_controller();
    test_pneumatic_clamp();
    test_driver_arcade_ergonomics();
    test_angular_priority_and_drive_saturation();
    test_curvature_profile_and_dkappa_ds();
    test_dual_tier_early_and_stall_exits();
    test_heading_wrap_mixer_and_overshoot();
    test_jerry_path_and_multi_waypoint_spline();
    test_ramsete_closed_loop_convergence();
    test_localization_dsr_and_mcl();
    test_auton_telemetry_default_and_static_drive_controller_reuse();
    test_low_battery_invariance();

    std::cout << "ALL CONTROL TESTS PASSED (" << g_checks_passed << " checks)\n";
    return 0;
}
