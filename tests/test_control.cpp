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

    // 5) Manual soft limits & bumpless IdleHold handoff
    lift.Reset(cfg.max_deg);
    lift.SetManualVoltage(12.0);
    check(lift.state() == LiftState::Manual, "manual state entered");
    const double u_upper_limit = lift.Update(dt, cfg.max_deg + 1.0, cfg.max_deg + 1.0, 12.0);
    check(u_upper_limit < 4.0, "upper soft limit prevents driving +12V above max_deg");

    lift.Reset(cfg.min_deg);
    lift.SetManualVoltage(-12.0);
    const double u_lower_limit = lift.Update(dt, cfg.min_deg, cfg.min_deg, 12.0);
    check(near(u_lower_limit, 0.0, 1e-9), "lower soft limit blocks downward drive at min_deg");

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

void test_chainbar_adrc_core()
{
    TuningGuard guard;
    ChainbarConfig cfg = ChainbarConfig::FromTuning();
    ChainbarAdrcCore cb(cfg);
    cb.Reset(0.0);

    // 1) Profiled move to Score preset (135°) on a mismatched plant with gravity torque
    const double target_score = DefaultChainbarPresetDeg(ChainbarPreset::Score);
    check(cb.SetTarget(target_score), "chainbar accepts Score preset");
    check(cb.state() == ChainbarState::Preset, "chainbar enters Preset state");

    double pos = 0.0;
    double vel = 0.0;
    const double dt = 0.01;
    const double plant_b0 = 220.0;
    const double plant_damping = 3.0;
    const double load_v = 1.4;

    for (int i = 0; i < 300; ++i) {
        const double u = cb.Update(dt, pos, 12.0);
        check(std::fabs(u) <= cfg.max_voltage + 1e-9, "chainbar voltage bounded");
        for (int s = 0; s < 5; ++s) {
            const double sdt = dt / 5.0;
            const double acc = plant_b0 * (u - load_v) - plant_damping * vel;
            vel += acc * sdt;
            pos += vel * sdt;
        }
    }
    check(std::fabs(pos - target_score) < 1.0 && cb.is_settled(),
          "chainbar ADRC converges and settles at Score preset under load");
    check(cb.state() == ChainbarState::IdleHold,
          "chainbar transitions Preset -> IdleHold when settled");
    check(cb.disturbance() < -100.0, "chainbar ESO estimates external load disturbance");

    // 2) Manual control + soft limits + StopHold bumpless handoff
    cb.Reset(100.0);
    cb.SetManualVoltage(8.0);
    check(cb.state() == ChainbarState::Manual, "chainbar enters Manual state");
    const double u_man = cb.Update(dt, 100.0, 12.0);
    check(near(u_man, 8.0, 1e-9), "chainbar manual drives at commanded voltage");
    cb.SetManualVoltage(0.0);
    check(cb.state() == ChainbarState::IdleHold && near(cb.target_deg(), 100.0, 1e-9),
          "chainbar zero manual voltage hands off to IdleHold at current angle");

    cb.Reset(cfg.max_deg);
    cb.SetManualVoltage(10.0);
    const double u_upper = cb.Update(dt, cfg.max_deg + 1.0, 12.0);
    check(u_upper < 2.0, "chainbar upper soft limit prevents driving past max_deg");

    // 3) ResetObserver preserves target while clearing ESO state
    cb.SetTarget(45.0);
    cb.ResetObserver(20.0);
    check(near(cb.target_deg(), 45.0, 1e-9) && near(cb.position_deg(), 20.0, 1e-9),
          "chainbar ResetObserver preserves target and tracks shaft angle");
    check(near(cb.last_voltage(), 0.0, 1e-9) && near(cb.disturbance(), 0.0, 1e-9),
          "chainbar ResetObserver clears voltage and disturbance");

    // 4) Non-finite / invalid dt & NaN position guards
    check(!cb.SetTarget(std::numeric_limits<double>::quiet_NaN()), "chainbar rejects NaN target");
    check(near(cb.Update(0.0, 10.0, 12.0), 0.0, 1e-9), "chainbar dt == 0 returns 0 V");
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

    // 4) True LADRC DriverActiveBrake (position hold + ESO disturbance rejection)
    {
        DriverActiveBrake brake;
        double lv = 0.0;
        double rv = 0.0;
        brake.Update(0.01, 10.0, 10.0, lv, rv, 3.0, tuning);
        check(brake.latched && near(lv, 0.0, 1e-9) && near(rv, 0.0, 1e-9),
              "LADRC active brake latches on first deadband tick with 0 V");

        brake.Update(0.01, 10.75, 9.5, lv, rv, 3.0, tuning);
        check(lv < 0.0 && rv > 0.0,
              "LADRC active brake opposes coast drift on each side");

        brake.Update(0.01, 25.0, -5.0, lv, rv, 3.0, tuning);
        check(near(lv, -3.0, 1e-9) && near(rv, 3.0, 1e-9),
              "LADRC active brake clamps holding voltage to +/-max_brake_v");

        // Disturbance rejection: robot pushed at constant external acceleration returns to latch
        brake.Release();
        check(!brake.latched, "active brake Release clears latch");
        double pos_l = 0.0;
        double vel_l = 0.0;
        double pos_r = 0.0;
        double vel_r = 0.0;
        brake.Update(0.01, pos_l, pos_r, lv, rv, 3.0, tuning);
        for (int i = 0; i < 200; ++i) {
            brake.Update(0.01, pos_l, pos_r, lv, rv, 3.0, tuning);
            vel_l += 0.01 * (tuning.drive_b0 * (lv + 1.0));
            pos_l += 0.01 * vel_l;
            vel_r += 0.01 * (tuning.drive_b0 * (rv - 1.0));
            pos_r += 0.01 * vel_r;
        }
        check(std::fabs(pos_l) < 0.15 && std::fabs(pos_r) < 0.15,
              "LADRC active brake rejects sustained pushing disturbance back to latch");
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
}

void test_dual_tier_early_and_stall_exits()
{
    // 1) Tier 1 small settle via DriveController (tuning.settle_hold_time_s = 0.10 s)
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

        // Inside small tolerance for 9 ticks (0.09 s < 0.10 s): must remain active
        for (int i = 0; i < 9; ++i) {
            drive.Update(0.01, {20.0, 0.0, 0.0}, 12.0);
            check(drive.active(), "requires full small_hold_time_s");
        }
        // Settles once accumulated hold time reaches small_hold_time_s (0.10 s;
        // allow 1 extra 10 ms tick for IEEE-754 10·0.01 = 0.09999999999999999 < 0.10)
        for (int i = 0; i < 2 && drive.active(); ++i) {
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
        for (int i = 0; i < 34; ++i) {
            r = mon.Update(0.01, true, mid_err, mid_err, 0.0, 0.0, 0.0, 1.0, 0.0);
            check(r == MotionExitReason::None, "Tier 2 waits full large_hold_time_s");
        }
        for (int i = 0; i < 2 && r == MotionExitReason::None; ++i) {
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
    test_chainbar_adrc_core();
    test_pneumatic_clamp();
    test_driver_arcade_ergonomics();
    test_angular_priority_and_drive_saturation();
    test_curvature_profile_and_dkappa_ds();
    test_dual_tier_early_and_stall_exits();
    test_heading_wrap_mixer_and_overshoot();
    test_jerry_path_and_multi_waypoint_spline();
    test_ramsete_closed_loop_convergence();
    test_localization_dsr_and_mcl();

    std::cout << "ALL CONTROL TESTS PASSED (" << g_checks_passed << " checks)\n";
    return 0;
}
