#ifndef LOCALIZATION_H
#define LOCALIZATION_H

// ============================================================================
// Field Localization: Distance-Sensor Wall Resets (DSR) & Monte Carlo (MCL)
// ============================================================================
// Pure C++11 localization module with zero VEX SDK header dependencies so core
// math compiles identically on the V5 Brain and host unit test harnesses.
//
// Coordinate & Unit Conventions (matching include/odometry.h):
//   - Pose2 stores (x, y) in millimeters and heading in radians.
//   - Field center is (0, 0) with axis-aligned perimeter walls at
//     x = ±half_field_in, y = ±half_field_in (default ±72.0 in = 144" field).
//   - Heading = 0 faces +X; heading = +π/2 faces +Y (standard 2D rotation
//     matching Odometry::Update: dx = forward·cos(h), dy = forward·sin(h)).
//   - Sensor local offsets (offset_x_in, offset_y_in) are in the robot frame
//     (+offset_x_in forward, +offset_y_in along +Y_robot / right) in inches,
//     and mount_angle_rad is relative to robot forward (0 = front, +π/2 = right,
//     π = rear, −π/2 = left).
//   - All parameters/fields ending in _in are inches (1 in = 25.4 mm);
//     _mm are millimeters; _rad are radians.
//
// Example feeding a V5 Distance Sensor reading from robot/motion code:
//   DistanceReading r = {
//       dist_sensor.objectDistance(vex::inches),
//       dist_sensor.objectRawSize(),
//       dist_sensor.installed() && dist_sensor.isObjectDetected()
//   };
// ============================================================================

#include "odometry.h"
#include <cstdint>

static const double kLocalizationPi = 3.14159265358979323846;
static const double kLocalizationMmPerIn = 25.4;
static const int kMaxDistanceSensors = 4;
static const int kMaxMclParticles = 300;
static const int kDefaultMclParticles = 200;

// Wraps an angle in radians into (−π, π].
double NormalizeAngleRad(double angle_rad);

// Convenience helpers for converting between Pose2 (mm, rad) and inches.
inline Pose2 PoseFromInches(double x_in, double y_in, double heading_rad)
{
    return {x_in * kLocalizationMmPerIn, y_in * kLocalizationMmPerIn, heading_rad};
}

inline double PoseXInches(const Pose2& pose)
{
    return pose.x / kLocalizationMmPerIn;
}

inline double PoseYInches(const Pose2& pose)
{
    return pose.y / kLocalizationMmPerIn;
}

// Identifies which of the four perimeter walls a distance sensor ray observes.
enum class WallAxis
{
    kNone = 0,
    kPosX,
    kNegX,
    kPosY,
    kNegY
};

// Physical mounting pose of one distance sensor relative to robot center.
struct DistanceSensorMount
{
    double offset_x_in;     // Forward offset from robot center (inches)
    double offset_y_in;     // Lateral (+Y_robot) offset from robot center (inches)
    double mount_angle_rad; // Beam angle relative to robot forward (radians)
    bool enabled;           // False ignores this sensor slot
};

// Numeric snapshot from one distance sensor (decoupled from vex::distance).
struct DistanceReading
{
    double distance_in; // Measured range to object/wall (inches)
    int object_size;    // V5 objectRawSize() (0..400); ignored if min_object_size ≤ 0
    bool valid;         // True if sensor is connected and reports a valid detection
};

// Exact O(1) raycast from a sensor point (sx_in, sy_in) along beam_angle_rad
// to the four axis-aligned perimeter walls at ±half_field_in.
// Returns distance in inches (≥ 0.0), or −1.0 if the sensor origin is outside
// the field bounds or inputs are non-finite.
double RaycastFieldWallsIn(double sx_in, double sy_in,
                           double beam_angle_rad, double half_field_in);

// ============================================================================
// 1. Distance-Sensor Wall Reset (DSR)
// ============================================================================

struct WallResetConfig
{
    double half_field_in;      // Half field size in inches (default 72.0)
    double max_wall_angle_rad; // Max beam angle off wall normal (default ≈15°)
    double min_range_in;       // Min trusted range in inches (default 4.0)
    double max_range_in;       // Max trusted range in inches (default 55.0)
    int min_object_size;       // Min V5 objectRawSize() (0 disables size gate)
    double max_delta_in;       // Max allowed correction vs current pose (default 10.0)
    double blend_alpha;        // Correction blend α ∈ (0, 1] (1.0 = full snap)
};

WallResetConfig DefaultWallResetConfig();

struct WallResetResult
{
    Pose2 pose;             // Resulting pose (mm, rad); unchanged if applied == false
    WallAxis wall;          // Matched perimeter wall (or WallAxis::kNone)
    bool applied;           // True if reading passed all gates and updated pose
    double measured_pos_in; // Implied robot X or Y coordinate in inches
    double delta_in;        // Signed innovation (measured_pos_in - current_pos_in)
    double angle_err_rad;   // Signed angle error relative to wall normal (rad)
};

// Attempts a single-sensor wall reset on the observed X or Y axis.
// Updates only the observed axis (blended by cfg.blend_alpha) and preserves
// the orthogonal axis and heading.
WallResetResult DistanceWallReset(const Pose2& current_pose,
                                  const DistanceSensorMount& mount,
                                  const DistanceReading& reading,
                                  const WallResetConfig& cfg);

// Applies wall resets across 1..kMaxDistanceSensors simultaneously.
// If multiple valid sensors observe the same axis, their implied coordinates
// are averaged before blending. Optionally writes the number of accepted
// sensor readings to applied_count.
Pose2 DistanceWallResetAll(const Pose2& current_pose,
                           const DistanceSensorMount* mounts,
                           const DistanceReading* readings,
                           int count,
                           const WallResetConfig& cfg,
                           int* applied_count = nullptr);

// ============================================================================
// 2. Monte Carlo Localization (MCL / Particle Filter)
// ============================================================================

struct MclConfig
{
    int particle_count;               // Active particles ∈ [1, kMaxMclParticles] (default 200)
    double half_field_in;             // Half field dimension in inches (default 72.0)
    double robot_margin_in;           // Optional wall margin for particle clamping (default 0.0)

    // Odometry motion noise model (Gaussian standard deviations)
    double linear_noise_per_in;       // Forward noise per inch traveled (default 0.05)
    double lateral_noise_per_in;      // Lateral slip noise per inch traveled (default 0.03)
    double linear_noise_min_in;       // Baseline linear jitter on moving steps (default 0.02)
    double angular_noise_per_rad;     // Heading noise per rad turned (default 0.03)
    double angular_noise_per_in;      // Heading drift per inch traveled (default 0.002)
    double angular_noise_min_rad;     // Baseline heading jitter on moving steps (default 0.002)

    // Distance sensor likelihood mixture model: p_hit · N(err; σ) + p_random / max_range
    double sensor_sigma_in;           // Distance measurement std dev in inches (default 1.5)
    double p_hit;                     // Weight of Gaussian wall-hit model (default 0.85)
    double p_random;                  // Weight of uniform outlier/occlusion floor (default 0.15)
    double min_range_in;              // Min trusted sensor range in inches (default 4.0)
    double max_range_in;              // Max trusted sensor range in inches (default 55.0)
    int min_object_size;              // Min V5 objectRawSize() (0 disables size gate)

    // Resampling parameters
    double resample_neff_ratio;       // Resample when N_eff < ratio · N (default 0.5)
    double resample_jitter_xy_in;     // Post-resample XY roughening std dev (default 0.10)
    double resample_jitter_theta_rad; // Post-resample heading roughening std dev (default 0.004)

    uint32_t rng_seed;                // Deterministic xorshift32 PRNG seed
};

MclConfig DefaultMclConfig();

struct MclParticle
{
    double x_in;
    double y_in;
    double heading_rad;
    double weight;
};

struct MclEstimate
{
    Pose2 pose;           // Weighted mean pose (x_mm, y_mm, circular mean heading_rad)
    double std_x_in;      // Weighted standard deviation of X (inches)
    double std_y_in;      // Weighted standard deviation of Y (inches)
    double std_theta_rad; // Circular standard deviation of heading (radians)
    double neff;          // Effective sample size (1 / ∑ wᵢ²)
    double confidence;    // Combined convergence confidence ∈ [0.0, 1.0]
    bool valid;           // True if initialized with finite particles
};

// Fixed-capacity, zero-heap-allocation particle filter for real-time V5 use.
// Note: sizeof(MonteCarloLocalizer) is ≈22 KB; declare as static/global or a
// long-lived object rather than on a small V5 background task stack.
class MonteCarloLocalizer
{
public:
    MonteCarloLocalizer();
    explicit MonteCarloLocalizer(const MclConfig& cfg);

    // Configuration and deterministic PRNG control
    void SetConfig(const MclConfig& cfg);
    const MclConfig& config() const { return cfg_; }
    void SetSeed(uint32_t seed);

    // Distance sensor mount configuration (1..kMaxDistanceSensors)
    void ClearSensors();
    bool SetSensor(int index, const DistanceSensorMount& mount);
    void SetSensors(const DistanceSensorMount* mounts, int count);
    int sensor_count() const { return sensor_count_; }
    DistanceSensorMount sensor(int index) const;

    // Initializes Gaussian particle cloud around initial_pose (mm, rad).
    // σ_x_in and σ_y_in are standard deviations in inches; σ_theta_rad in radians.
    void Init(const Pose2& initial_pose,
              double sigma_x_in = 1.0,
              double sigma_y_in = 1.0,
              double sigma_theta_rad = 0.05);

    // Propagates particles using robot-local odometry deltas (inches, rad) + motion noise.
    void Predict(double dx_local_in, double dy_local_in, double dtheta_rad);

    // Propagates particles using robot-local odometry deltas in millimeters and radians.
    void PredictMm(double dx_local_mm, double dy_local_mm, double dtheta_rad);

    // Computes local odometry delta from two consecutive Odometry Pose2 snapshots (mm, rad)
    // and propagates the particle cloud.
    void PredictFromPoseDelta(const Pose2& prev_odom, const Pose2& curr_odom);

    // Anchors particle headings to an external heading reference (e.g., calibrated V5 IMU)
    // with small Gaussian spread, preserving particle (x, y) positions and weights.
    void AnchorHeading(double heading_rad, double sigma_theta_rad = 0.01);

    // Updates particle weights from 1..kMaxDistanceSensors readings, normalizes weights,
    // and performs systematic low-variance resampling when N_eff < resample_neff_ratio · N.
    // Returns true if at least one valid sensor reading updated the filter.
    bool UpdateSensors(const DistanceReading* readings, int count);

    // Convenience combined step: Predict + UpdateSensors + EstimatePose (zero heap allocations).
    Pose2 Update(double dx_local_in, double dy_local_in, double dtheta_rad,
                 const DistanceReading* readings, int count);

    // Weighted mean (x_mm, y_mm) and circular mean heading_rad.
    Pose2 EstimatePose() const;

    // Full pose estimate with spread, N_eff, and confidence metrics.
    MclEstimate Estimate() const;

    bool initialized() const { return initialized_; }
    int particle_count() const { return particle_count_; }
    double neff() const { return neff_; }
    int resample_count() const { return resample_count_; }
    const MclParticle* particles() const { return particles_; }

private:
    MclConfig cfg_;
    DistanceSensorMount mounts_[kMaxDistanceSensors];
    int sensor_count_;

    MclParticle particles_[kMaxMclParticles];
    MclParticle scratch_[kMaxMclParticles];
    double log_weights_[kMaxMclParticles];
    int particle_count_;

    uint32_t rng_state_;
    bool has_spare_;
    double spare_;

    double neff_;
    int resample_count_;
    bool initialized_;

    uint32_t NextU32();
    double NextUniform01();
    double NextGaussian();
    double ClampFieldCoord(double coord_in) const;
    void ResampleSystematic();
    static MclConfig SanitizeConfig(const MclConfig& cfg);
};

#endif // LOCALIZATION_H
