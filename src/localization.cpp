#include "localization.h"

#include <algorithm>
#include <cmath>

// ============================================================================
// Field Localization Implementation: DSR & Monte Carlo Localization (MCL)
// ============================================================================

namespace {

const double kTwoPi = 2.0 * kLocalizationPi;
const double kHalfPi = 0.5 * kLocalizationPi;
const double kSqrtTwoPi = 2.50662827463100050242;
const uint32_t kDefaultSeed = 0x29295D01u;

double ClampDouble(double v, double lo, double hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

bool IsPoseFinite(const Pose2& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.heading);
}

bool IsMountValid(const DistanceSensorMount& m)
{
    return m.enabled &&
           std::isfinite(m.offset_x_in) &&
           std::isfinite(m.offset_y_in) &&
           std::isfinite(m.mount_angle_rad);
}

} // namespace

double NormalizeAngleRad(double angle_rad)
{
    if (!std::isfinite(angle_rad)) {
        return 0.0;
    }
    double a = std::remainder(angle_rad, kTwoPi);
    if (a <= -kLocalizationPi) {
        a += kTwoPi;
    }
    return a;
}

double RaycastFieldWallsIn(double sx_in, double sy_in,
                           double beam_angle_rad, double half_field_in)
{
    if (!std::isfinite(sx_in) || !std::isfinite(sy_in) ||
        !std::isfinite(beam_angle_rad) || !std::isfinite(half_field_in) ||
        half_field_in <= 0.0) {
        return -1.0;
    }

    if (sx_in < -half_field_in || sx_in > half_field_in ||
        sy_in < -half_field_in || sy_in > half_field_in) {
        return -1.0;
    }

    const double dx = std::cos(beam_angle_rad);
    const double dy = std::sin(beam_angle_rad);
    const double eps = 1e-9;

    double t_min = 1e12;
    bool hit = false;

    if (dx > eps) {
        const double t = (half_field_in - sx_in) / dx;
        if (t >= 0.0 && t < t_min) {
            t_min = t;
            hit = true;
        }
    } else if (dx < -eps) {
        const double t = (-half_field_in - sx_in) / dx;
        if (t >= 0.0 && t < t_min) {
            t_min = t;
            hit = true;
        }
    }

    if (dy > eps) {
        const double t = (half_field_in - sy_in) / dy;
        if (t >= 0.0 && t < t_min) {
            t_min = t;
            hit = true;
        }
    } else if (dy < -eps) {
        const double t = (-half_field_in - sy_in) / dy;
        if (t >= 0.0 && t < t_min) {
            t_min = t;
            hit = true;
        }
    }

    return hit ? t_min : -1.0;
}

// ============================================================================
// 1. Distance-Sensor Wall Reset (DSR)
// ============================================================================

WallResetConfig DefaultWallResetConfig()
{
    WallResetConfig cfg;
    cfg.half_field_in = 72.0;
    cfg.max_wall_angle_rad = 15.0 * (kLocalizationPi / 180.0);
    cfg.min_range_in = 4.0;
    cfg.max_range_in = 55.0;
    cfg.min_object_size = 0;
    cfg.max_delta_in = 10.0;
    cfg.blend_alpha = 1.0;
    return cfg;
}

WallResetResult DistanceWallReset(const Pose2& current_pose,
                                  const DistanceSensorMount& mount,
                                  const DistanceReading& reading,
                                  const WallResetConfig& cfg)
{
    WallResetResult result;
    result.pose = current_pose;
    result.wall = WallAxis::kNone;
    result.applied = false;
    result.measured_pos_in = 0.0;
    result.delta_in = 0.0;
    result.angle_err_rad = 0.0;

    // Validate inputs and configuration
    if (!IsPoseFinite(current_pose) || !IsMountValid(mount) ||
        !reading.valid || !std::isfinite(reading.distance_in)) {
        return result;
    }

    if (!std::isfinite(cfg.half_field_in) || cfg.half_field_in <= 0.0 ||
        !std::isfinite(cfg.max_wall_angle_rad) || cfg.max_wall_angle_rad <= 0.0 ||
        cfg.max_wall_angle_rad >= kHalfPi ||
        !std::isfinite(cfg.min_range_in) || !std::isfinite(cfg.max_range_in) ||
        cfg.min_range_in < 0.0 || cfg.max_range_in <= cfg.min_range_in ||
        !std::isfinite(cfg.max_delta_in) || cfg.max_delta_in < 0.0 ||
        !std::isfinite(cfg.blend_alpha) || cfg.blend_alpha <= 0.0) {
        return result;
    }

    // Gate on trusted sensor range and optional object size
    if (reading.distance_in < cfg.min_range_in || reading.distance_in > cfg.max_range_in) {
        return result;
    }
    if (cfg.min_object_size > 0 && reading.object_size < cfg.min_object_size) {
        return result;
    }

    // Determine nearest perimeter wall normal for the beam direction
    const double beam_angle = NormalizeAngleRad(current_pose.heading + mount.mount_angle_rad);
    const double wall_normals[4] = {0.0, kLocalizationPi, kHalfPi, -kHalfPi};
    const WallAxis wall_axes[4] = {
        WallAxis::kPosX, WallAxis::kNegX, WallAxis::kPosY, WallAxis::kNegY
    };

    int best_idx = 0;
    double best_err = NormalizeAngleRad(beam_angle - wall_normals[0]);
    double best_abs_err = std::fabs(best_err);
    for (int i = 1; i < 4; ++i) {
        const double err = NormalizeAngleRad(beam_angle - wall_normals[i]);
        const double abs_err = std::fabs(err);
        if (abs_err < best_abs_err) {
            best_idx = i;
            best_err = err;
            best_abs_err = abs_err;
        }
    }

    result.wall = wall_axes[best_idx];
    result.angle_err_rad = best_err;

    if (best_abs_err > cfg.max_wall_angle_rad) {
        return result;
    }

    // Rotate sensor mounting offset into field frame (inches)
    const double c = std::cos(current_pose.heading);
    const double s = std::sin(current_pose.heading);
    const double sensor_dx_in = mount.offset_x_in * c - mount.offset_y_in * s;
    const double sensor_dy_in = mount.offset_x_in * s + mount.offset_y_in * c;

    // Cosine-projected perpendicular distance from sensor to matched wall
    const double d_perp_in = reading.distance_in * std::cos(best_err);

    const double cur_x_in = current_pose.x / kLocalizationMmPerIn;
    const double cur_y_in = current_pose.y / kLocalizationMmPerIn;

    double measured_in = 0.0;
    double current_in = 0.0;
    bool updates_x = false;

    switch (result.wall) {
        case WallAxis::kPosX:
            measured_in = cfg.half_field_in - d_perp_in - sensor_dx_in;
            current_in = cur_x_in;
            updates_x = true;
            break;
        case WallAxis::kNegX:
            measured_in = -cfg.half_field_in + d_perp_in - sensor_dx_in;
            current_in = cur_x_in;
            updates_x = true;
            break;
        case WallAxis::kPosY:
            measured_in = cfg.half_field_in - d_perp_in - sensor_dy_in;
            current_in = cur_y_in;
            updates_x = false;
            break;
        case WallAxis::kNegY:
            measured_in = -cfg.half_field_in + d_perp_in - sensor_dy_in;
            current_in = cur_y_in;
            updates_x = false;
            break;
        default:
            return result;
    }

    const double delta_in = measured_in - current_in;
    result.measured_pos_in = measured_in;
    result.delta_in = delta_in;

    // Reject occluded readings (game pieces / other robots) that disagree too far
    if (std::fabs(delta_in) > cfg.max_delta_in) {
        return result;
    }

    const double alpha = ClampDouble(cfg.blend_alpha, 0.0, 1.0);
    const double updated_in = current_in + alpha * delta_in;
    if (updates_x) {
        result.pose.x = updated_in * kLocalizationMmPerIn;
    } else {
        result.pose.y = updated_in * kLocalizationMmPerIn;
    }
    result.applied = true;
    return result;
}

Pose2 DistanceWallResetAll(const Pose2& current_pose,
                           const DistanceSensorMount* mounts,
                           const DistanceReading* readings,
                           int count,
                           const WallResetConfig& cfg,
                           int* applied_count)
{
    if (applied_count != nullptr) {
        *applied_count = 0;
    }
    if (!IsPoseFinite(current_pose) || mounts == nullptr || readings == nullptr || count <= 0) {
        return current_pose;
    }

    const int n = std::min(count, kMaxDistanceSensors);
    double sum_x_in = 0.0;
    double sum_y_in = 0.0;
    int count_x = 0;
    int count_y = 0;

    for (int i = 0; i < n; ++i) {
        const WallResetResult r = DistanceWallReset(current_pose, mounts[i], readings[i], cfg);
        if (!r.applied) {
            continue;
        }
        if (r.wall == WallAxis::kPosX || r.wall == WallAxis::kNegX) {
            sum_x_in += r.measured_pos_in;
            ++count_x;
        } else if (r.wall == WallAxis::kPosY || r.wall == WallAxis::kNegY) {
            sum_y_in += r.measured_pos_in;
            ++count_y;
        }
    }

    Pose2 out = current_pose;
    const double alpha = ClampDouble(std::isfinite(cfg.blend_alpha) ? cfg.blend_alpha : 1.0, 0.0, 1.0);
    if (count_x > 0) {
        const double cur_x_in = current_pose.x / kLocalizationMmPerIn;
        const double avg_x_in = sum_x_in / static_cast<double>(count_x);
        out.x = (cur_x_in + alpha * (avg_x_in - cur_x_in)) * kLocalizationMmPerIn;
    }
    if (count_y > 0) {
        const double cur_y_in = current_pose.y / kLocalizationMmPerIn;
        const double avg_y_in = sum_y_in / static_cast<double>(count_y);
        out.y = (cur_y_in + alpha * (avg_y_in - cur_y_in)) * kLocalizationMmPerIn;
    }

    if (applied_count != nullptr) {
        *applied_count = count_x + count_y;
    }
    return out;
}

// ============================================================================
// 2. Monte Carlo Localization (MCL / Particle Filter)
// ============================================================================

MclConfig DefaultMclConfig()
{
    MclConfig cfg;
    cfg.particle_count = kDefaultMclParticles;
    cfg.half_field_in = 72.0;
    cfg.robot_margin_in = 0.0;

    cfg.linear_noise_per_in = 0.05;
    cfg.lateral_noise_per_in = 0.03;
    cfg.linear_noise_min_in = 0.02;
    cfg.angular_noise_per_rad = 0.03;
    cfg.angular_noise_per_in = 0.002;
    cfg.angular_noise_min_rad = 0.002;

    cfg.sensor_sigma_in = 1.5;
    cfg.p_hit = 0.85;
    cfg.p_random = 0.15;
    cfg.min_range_in = 4.0;
    cfg.max_range_in = 55.0;
    cfg.min_object_size = 0;

    cfg.resample_neff_ratio = 0.5;
    cfg.resample_jitter_xy_in = 0.10;
    cfg.resample_jitter_theta_rad = 0.004;

    cfg.rng_seed = kDefaultSeed;
    return cfg;
}

MclConfig MonteCarloLocalizer::SanitizeConfig(const MclConfig& in)
{
    MclConfig cfg = in;
    if (cfg.particle_count < 1) cfg.particle_count = 1;
    if (cfg.particle_count > kMaxMclParticles) cfg.particle_count = kMaxMclParticles;

    if (!std::isfinite(cfg.half_field_in) || cfg.half_field_in <= 1.0) cfg.half_field_in = 72.0;
    if (!std::isfinite(cfg.robot_margin_in) || cfg.robot_margin_in < 0.0) cfg.robot_margin_in = 0.0;
    if (cfg.robot_margin_in >= cfg.half_field_in) cfg.robot_margin_in = 0.0;

    if (!std::isfinite(cfg.linear_noise_per_in) || cfg.linear_noise_per_in < 0.0) cfg.linear_noise_per_in = 0.05;
    if (!std::isfinite(cfg.lateral_noise_per_in) || cfg.lateral_noise_per_in < 0.0) cfg.lateral_noise_per_in = 0.03;
    if (!std::isfinite(cfg.linear_noise_min_in) || cfg.linear_noise_min_in < 0.0) cfg.linear_noise_min_in = 0.02;
    if (!std::isfinite(cfg.angular_noise_per_rad) || cfg.angular_noise_per_rad < 0.0) cfg.angular_noise_per_rad = 0.03;
    if (!std::isfinite(cfg.angular_noise_per_in) || cfg.angular_noise_per_in < 0.0) cfg.angular_noise_per_in = 0.002;
    if (!std::isfinite(cfg.angular_noise_min_rad) || cfg.angular_noise_min_rad < 0.0) cfg.angular_noise_min_rad = 0.002;

    if (!std::isfinite(cfg.sensor_sigma_in) || cfg.sensor_sigma_in <= 1e-3) cfg.sensor_sigma_in = 1.5;
    if (!std::isfinite(cfg.p_hit) || cfg.p_hit < 0.0) cfg.p_hit = 0.85;
    if (!std::isfinite(cfg.p_random) || cfg.p_random < 0.0) cfg.p_random = 0.15;
    if (cfg.p_hit + cfg.p_random <= 1e-9) {
        cfg.p_hit = 0.85;
        cfg.p_random = 0.15;
    }

    if (!std::isfinite(cfg.min_range_in) || cfg.min_range_in < 0.0) cfg.min_range_in = 4.0;
    if (!std::isfinite(cfg.max_range_in) || cfg.max_range_in <= cfg.min_range_in) cfg.max_range_in = 55.0;

    if (!std::isfinite(cfg.resample_neff_ratio)) cfg.resample_neff_ratio = 0.5;
    cfg.resample_neff_ratio = ClampDouble(cfg.resample_neff_ratio, 0.0, 1.0);
    if (!std::isfinite(cfg.resample_jitter_xy_in) || cfg.resample_jitter_xy_in < 0.0) cfg.resample_jitter_xy_in = 0.10;
    if (!std::isfinite(cfg.resample_jitter_theta_rad) || cfg.resample_jitter_theta_rad < 0.0) cfg.resample_jitter_theta_rad = 0.004;

    if (cfg.rng_seed == 0u) cfg.rng_seed = kDefaultSeed;
    return cfg;
}

MonteCarloLocalizer::MonteCarloLocalizer()
    : cfg_(DefaultMclConfig()),
      sensor_count_(0),
      particle_count_(kDefaultMclParticles),
      rng_state_(kDefaultSeed),
      has_spare_(false),
      spare_(0.0),
      neff_(0.0),
      resample_count_(0),
      initialized_(false)
{
    ClearSensors();
}

MonteCarloLocalizer::MonteCarloLocalizer(const MclConfig& cfg)
    : cfg_(SanitizeConfig(cfg)),
      sensor_count_(0),
      particle_count_(0),
      rng_state_(kDefaultSeed),
      has_spare_(false),
      spare_(0.0),
      neff_(0.0),
      resample_count_(0),
      initialized_(false)
{
    particle_count_ = cfg_.particle_count;
    rng_state_ = cfg_.rng_seed;
    ClearSensors();
}

void MonteCarloLocalizer::SetConfig(const MclConfig& cfg)
{
    const int old_n = particle_count_;
    cfg_ = SanitizeConfig(cfg);
    particle_count_ = cfg_.particle_count;
    if (initialized_ && particle_count_ != old_n) {
        // Re-initialize cleanly around current estimate if particle count changed
        const Pose2 est = EstimatePose();
        Init(est, 0.5, 0.5, 0.02);
    }
}

void MonteCarloLocalizer::SetSeed(uint32_t seed)
{
    rng_state_ = (seed != 0u) ? seed : kDefaultSeed;
    has_spare_ = false;
    spare_ = 0.0;
}

void MonteCarloLocalizer::ClearSensors()
{
    for (int i = 0; i < kMaxDistanceSensors; ++i) {
        mounts_[i].offset_x_in = 0.0;
        mounts_[i].offset_y_in = 0.0;
        mounts_[i].mount_angle_rad = 0.0;
        mounts_[i].enabled = false;
    }
    sensor_count_ = 0;
}

bool MonteCarloLocalizer::SetSensor(int index, const DistanceSensorMount& mount)
{
    if (index < 0 || index >= kMaxDistanceSensors) {
        return false;
    }
    mounts_[index] = mount;
    if (index + 1 > sensor_count_) {
        sensor_count_ = index + 1;
    }
    return true;
}

void MonteCarloLocalizer::SetSensors(const DistanceSensorMount* mounts, int count)
{
    ClearSensors();
    if (mounts == nullptr || count <= 0) {
        return;
    }
    const int n = std::min(count, kMaxDistanceSensors);
    for (int i = 0; i < n; ++i) {
        mounts_[i] = mounts[i];
    }
    sensor_count_ = n;
}

DistanceSensorMount MonteCarloLocalizer::sensor(int index) const
{
    if (index < 0 || index >= kMaxDistanceSensors) {
        return {0.0, 0.0, 0.0, false};
    }
    return mounts_[index];
}

uint32_t MonteCarloLocalizer::NextU32()
{
    uint32_t x = rng_state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state_ = x;
    return x;
}

double MonteCarloLocalizer::NextUniform01()
{
    // Strictly ∈ (0.0, 1.0) so std::log() in Box-Muller is always finite.
    return (static_cast<double>(NextU32()) + 0.5) / 4294967296.0;
}

double MonteCarloLocalizer::NextGaussian()
{
    if (has_spare_) {
        has_spare_ = false;
        return spare_;
    }
    const double u1 = NextUniform01();
    const double u2 = NextUniform01();
    const double mag = std::sqrt(-2.0 * std::log(u1));
    const double angle = kTwoPi * u2;
    spare_ = mag * std::sin(angle);
    has_spare_ = true;
    return mag * std::cos(angle);
}

double MonteCarloLocalizer::ClampFieldCoord(double coord_in) const
{
    const double limit = cfg_.half_field_in - cfg_.robot_margin_in;
    return ClampDouble(coord_in, -limit, limit);
}

void MonteCarloLocalizer::Init(const Pose2& initial_pose,
                               double sigma_x_in,
                               double sigma_y_in,
                               double sigma_theta_rad)
{
    if (!IsPoseFinite(initial_pose)) {
        return;
    }
    const double sx = (std::isfinite(sigma_x_in) && sigma_x_in >= 0.0) ? sigma_x_in : 0.0;
    const double sy = (std::isfinite(sigma_y_in) && sigma_y_in >= 0.0) ? sigma_y_in : 0.0;
    const double st = (std::isfinite(sigma_theta_rad) && sigma_theta_rad >= 0.0) ? sigma_theta_rad : 0.0;

    const double cx = initial_pose.x / kLocalizationMmPerIn;
    const double cy = initial_pose.y / kLocalizationMmPerIn;
    const double ch = NormalizeAngleRad(initial_pose.heading);
    const double inv_n = 1.0 / static_cast<double>(particle_count_);

    for (int i = 0; i < particle_count_; ++i) {
        particles_[i].x_in = ClampFieldCoord(cx + NextGaussian() * sx);
        particles_[i].y_in = ClampFieldCoord(cy + NextGaussian() * sy);
        particles_[i].heading_rad = NormalizeAngleRad(ch + NextGaussian() * st);
        particles_[i].weight = inv_n;
    }

    neff_ = static_cast<double>(particle_count_);
    resample_count_ = 0;
    initialized_ = true;
}

void MonteCarloLocalizer::Predict(double dx_local_in, double dy_local_in, double dtheta_rad)
{
    if (!initialized_ ||
        !std::isfinite(dx_local_in) ||
        !std::isfinite(dy_local_in) ||
        !std::isfinite(dtheta_rad)) {
        return;
    }

    if (std::fabs(dx_local_in) < 1e-9 &&
        std::fabs(dy_local_in) < 1e-9 &&
        std::fabs(dtheta_rad) < 1e-9) {
        return;
    }

    const double ds = std::hypot(dx_local_in, dy_local_in);
    const double sigma_fwd = cfg_.linear_noise_min_in + cfg_.linear_noise_per_in * ds;
    const double sigma_lat = 0.5 * cfg_.linear_noise_min_in + cfg_.lateral_noise_per_in * ds;
    const double sigma_ang = cfg_.angular_noise_min_rad +
                             cfg_.angular_noise_per_rad * std::fabs(dtheta_rad) +
                             cfg_.angular_noise_per_in * ds;

    for (int i = 0; i < particle_count_; ++i) {
        MclParticle& p = particles_[i];
        const double ndx = dx_local_in + NextGaussian() * sigma_fwd;
        const double ndy = dy_local_in + NextGaussian() * sigma_lat;
        const double ndt = dtheta_rad + NextGaussian() * sigma_ang;

        // Midpoint heading integration (consistent with Odometry::Update)
        const double mid_h = p.heading_rad + 0.5 * ndt;
        const double c = std::cos(mid_h);
        const double s = std::sin(mid_h);

        p.x_in = ClampFieldCoord(p.x_in + ndx * c - ndy * s);
        p.y_in = ClampFieldCoord(p.y_in + ndx * s + ndy * c);
        p.heading_rad = NormalizeAngleRad(p.heading_rad + ndt);
    }
}

void MonteCarloLocalizer::PredictMm(double dx_local_mm, double dy_local_mm, double dtheta_rad)
{
    Predict(dx_local_mm / kLocalizationMmPerIn, dy_local_mm / kLocalizationMmPerIn, dtheta_rad);
}

void MonteCarloLocalizer::PredictFromPoseDelta(const Pose2& prev_odom, const Pose2& curr_odom)
{
    if (!IsPoseFinite(prev_odom) || !IsPoseFinite(curr_odom)) {
        return;
    }
    const double gx_mm = curr_odom.x - prev_odom.x;
    const double gy_mm = curr_odom.y - prev_odom.y;
    const double dtheta = NormalizeAngleRad(curr_odom.heading - prev_odom.heading);
    const double mid_h = prev_odom.heading + 0.5 * dtheta;
    const double c = std::cos(mid_h);
    const double s = std::sin(mid_h);

    // Inverse 2D rotation from field frame into midpoint robot-local frame
    const double dx_local_mm = gx_mm * c + gy_mm * s;
    const double dy_local_mm = -gx_mm * s + gy_mm * c;
    PredictMm(dx_local_mm, dy_local_mm, dtheta);
}

void MonteCarloLocalizer::AnchorHeading(double heading_rad, double sigma_theta_rad)
{
    if (!initialized_ || !std::isfinite(heading_rad)) {
        return;
    }
    const double st = (std::isfinite(sigma_theta_rad) && sigma_theta_rad >= 0.0) ? sigma_theta_rad : 0.0;
    const double h = NormalizeAngleRad(heading_rad);
    for (int i = 0; i < particle_count_; ++i) {
        particles_[i].heading_rad = NormalizeAngleRad(h + NextGaussian() * st);
    }
}

bool MonteCarloLocalizer::UpdateSensors(const DistanceReading* readings, int count)
{
    if (!initialized_ || readings == nullptr || count <= 0 || sensor_count_ <= 0) {
        return false;
    }

    const int max_s = std::min(count, std::min(sensor_count_, kMaxDistanceSensors));

    // Pre-filter active, valid sensor readings so invalid/occluded channels are skipped cleanly
    int active_indices[kMaxDistanceSensors];
    int active_count = 0;
    for (int s = 0; s < max_s; ++s) {
        if (!IsMountValid(mounts_[s])) continue;
        const DistanceReading& r = readings[s];
        if (!r.valid || !std::isfinite(r.distance_in)) continue;
        if (r.distance_in < cfg_.min_range_in || r.distance_in > cfg_.max_range_in) continue;
        if (cfg_.min_object_size > 0 && r.object_size < cfg_.min_object_size) continue;
        active_indices[active_count++] = s;
    }

    if (active_count == 0) {
        return false;
    }

    const double sigma = cfg_.sensor_sigma_in;
    const double inv_two_var = 0.5 / (sigma * sigma);
    const double gauss_norm = 1.0 / (sigma * kSqrtTwoPi);
    const double rand_floor = cfg_.p_random / std::max(1.0, cfg_.max_range_in);
    const double oob_floor = std::max(1e-12, 1e-6 * rand_floor);

    double max_log_w = -1e300;
    for (int i = 0; i < particle_count_; ++i) {
        const MclParticle& p = particles_[i];
        const double ch = std::cos(p.heading_rad);
        const double sh = std::sin(p.heading_rad);

        double log_w = std::log(std::max(1e-300, p.weight));

        for (int k = 0; k < active_count; ++k) {
            const int s_idx = active_indices[k];
            const DistanceSensorMount& m = mounts_[s_idx];
            const DistanceReading& r = readings[s_idx];

            const double sx = p.x_in + m.offset_x_in * ch - m.offset_y_in * sh;
            const double sy = p.y_in + m.offset_x_in * sh + m.offset_y_in * ch;
            const double beam_angle = p.heading_rad + m.mount_angle_rad;

            const double expected = RaycastFieldWallsIn(sx, sy, beam_angle, cfg_.half_field_in);
            double likelihood = oob_floor;
            if (expected >= 0.0) {
                const double err = r.distance_in - expected;
                const double gauss = gauss_norm * std::exp(-(err * err) * inv_two_var);
                likelihood = cfg_.p_hit * gauss + rand_floor;
                if (likelihood < 1e-300) {
                    likelihood = 1e-300;
                }
            }
            log_w += std::log(likelihood);
        }

        log_weights_[i] = log_w;
        if (log_w > max_log_w) {
            max_log_w = log_w;
        }
    }

    // Log-sum-exp normalization for numerical stability
    double weight_sum = 0.0;
    for (int i = 0; i < particle_count_; ++i) {
        const double w = std::exp(log_weights_[i] - max_log_w);
        particles_[i].weight = w;
        weight_sum += w;
    }

    if (!(weight_sum > 0.0) || !std::isfinite(weight_sum)) {
        const double inv_n = 1.0 / static_cast<double>(particle_count_);
        for (int i = 0; i < particle_count_; ++i) {
            particles_[i].weight = inv_n;
        }
        neff_ = static_cast<double>(particle_count_);
        return true;
    }

    const double inv_sum = 1.0 / weight_sum;
    double sum_w2 = 0.0;
    for (int i = 0; i < particle_count_; ++i) {
        particles_[i].weight *= inv_sum;
        sum_w2 += particles_[i].weight * particles_[i].weight;
    }

    neff_ = (sum_w2 > 0.0) ? (1.0 / sum_w2) : 0.0;
    if (neff_ < cfg_.resample_neff_ratio * static_cast<double>(particle_count_)) {
        ResampleSystematic();
    }

    return true;
}

void MonteCarloLocalizer::ResampleSystematic()
{
    const double inv_n = 1.0 / static_cast<double>(particle_count_);
    const double r = NextUniform01() * inv_n;
    double c = particles_[0].weight;
    int i = 0;

    for (int m = 0; m < particle_count_; ++m) {
        const double u = r + static_cast<double>(m) * inv_n;
        while (u > c && i < particle_count_ - 1) {
            ++i;
            c += particles_[i].weight;
        }
        MclParticle chosen = particles_[i];
        if (cfg_.resample_jitter_xy_in > 0.0) {
            chosen.x_in = ClampFieldCoord(chosen.x_in + NextGaussian() * cfg_.resample_jitter_xy_in);
            chosen.y_in = ClampFieldCoord(chosen.y_in + NextGaussian() * cfg_.resample_jitter_xy_in);
        }
        if (cfg_.resample_jitter_theta_rad > 0.0) {
            chosen.heading_rad = NormalizeAngleRad(
                chosen.heading_rad + NextGaussian() * cfg_.resample_jitter_theta_rad);
        }
        chosen.weight = inv_n;
        scratch_[m] = chosen;
    }

    for (int m = 0; m < particle_count_; ++m) {
        particles_[m] = scratch_[m];
    }

    neff_ = static_cast<double>(particle_count_);
    ++resample_count_;
}

Pose2 MonteCarloLocalizer::Update(double dx_local_in, double dy_local_in, double dtheta_rad,
                                  const DistanceReading* readings, int count)
{
    Predict(dx_local_in, dy_local_in, dtheta_rad);
    UpdateSensors(readings, count);
    return EstimatePose();
}

Pose2 MonteCarloLocalizer::EstimatePose() const
{
    return Estimate().pose;
}

MclEstimate MonteCarloLocalizer::Estimate() const
{
    MclEstimate est;
    est.pose = {0.0, 0.0, 0.0};
    est.std_x_in = 0.0;
    est.std_y_in = 0.0;
    est.std_theta_rad = 0.0;
    est.neff = 0.0;
    est.confidence = 0.0;
    est.valid = false;

    if (!initialized_ || particle_count_ <= 0) {
        return est;
    }

    double w_sum = 0.0;
    double mean_x = 0.0;
    double mean_y = 0.0;
    double sum_sin = 0.0;
    double sum_cos = 0.0;

    for (int i = 0; i < particle_count_; ++i) {
        const MclParticle& p = particles_[i];
        w_sum += p.weight;
        mean_x += p.weight * p.x_in;
        mean_y += p.weight * p.y_in;
        sum_sin += p.weight * std::sin(p.heading_rad);
        sum_cos += p.weight * std::cos(p.heading_rad);
    }

    if (!(w_sum > 0.0) || !std::isfinite(w_sum)) {
        return est;
    }

    const double inv_w = 1.0 / w_sum;
    mean_x *= inv_w;
    mean_y *= inv_w;
    sum_sin *= inv_w;
    sum_cos *= inv_w;

    double var_x = 0.0;
    double var_y = 0.0;
    double sum_w2 = 0.0;
    for (int i = 0; i < particle_count_; ++i) {
        const double wn = particles_[i].weight * inv_w;
        const double dx = particles_[i].x_in - mean_x;
        const double dy = particles_[i].y_in - mean_y;
        var_x += wn * dx * dx;
        var_y += wn * dy * dy;
        sum_w2 += wn * wn;
    }

    const double r_len = ClampDouble(std::hypot(sum_sin, sum_cos), 1e-12, 1.0);
    const double std_x = std::sqrt(std::max(0.0, var_x));
    const double std_y = std::sqrt(std::max(0.0, var_y));
    const double std_theta = std::sqrt(std::max(0.0, -2.0 * std::log(r_len)));

    // Smooth convergence confidence ∈ [0, 1]: drops as XY spread grows or heading disperses
    const double pos_spread = std::hypot(std_x, std_y);
    const double pos_conf = std::exp(-0.5 * (pos_spread / 6.0) * (pos_spread / 6.0));
    const double confidence = ClampDouble(pos_conf * r_len, 0.0, 1.0);

    est.pose.x = mean_x * kLocalizationMmPerIn;
    est.pose.y = mean_y * kLocalizationMmPerIn;
    est.pose.heading = std::atan2(sum_sin, sum_cos);
    est.std_x_in = std_x;
    est.std_y_in = std_y;
    est.std_theta_rad = std_theta;
    est.neff = (sum_w2 > 0.0) ? (1.0 / sum_w2) : 0.0;
    est.confidence = confidence;
    est.valid = IsPoseFinite(est.pose);
    return est;
}
