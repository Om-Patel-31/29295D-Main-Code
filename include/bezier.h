#ifndef BEZIER_H
#define BEZIER_H

#include <string>
#include <vector>

// ============================================================================
// Cubic Bezier Path Geometry, Curvature-Limited Velocity Profiling & Splines
// ============================================================================
// All linear coordinates, lengths, velocities, and accelerations use mm,
// mm/s, mm/s²; headings use radians; curvature uses 1/mm; curvature
// derivative uses 1/mm².
// ============================================================================

struct Point2
{
    // Coordinates in path or field frame (mm).
    double x;
    double y;
    Point2 operator+(const Point2& p) const { return {x + p.x, y + p.y}; }
    Point2 operator-(const Point2& p) const { return {x - p.x, y - p.y}; }
    Point2 operator*(double k) const { return {x * k, y * k}; }
};

// Velocity and tangential acceleration sampled from a curvature-limited path profile
struct PathVelocitySample
{
    double velocity;     // Linear velocity v(s) (mm/s)
    double acceleration; // Tangential acceleration a(s) (mm/s²)
};

// Time-indexed state sampled from a curvature-limited path profile
struct PathProfileState
{
    double distance;     // Arc-length position s(t) (mm)
    double velocity;     // Linear velocity v(t) (mm/s)
    double acceleration; // Tangential acceleration a(t) (mm/s²)
    bool done;           // True once t ≥ profile_duration()
};

// Waypoint descriptor for multi-segment Hermite / Catmull-Rom spline building
struct Waypoint2
{
    double x;          // Field X coordinate (mm)
    double y;          // Field Y coordinate (mm)
    double heading;    // Optional tangent heading (rad, active when has_heading == true)
    bool has_heading;  // true = constrain tangent to heading, false = Catmull-Rom auto tangent
    double speed_hint; // Optional speed metadata parsed from path.jerryio (0 = unspecified)

    Waypoint2()
        : x(0.0), y(0.0), heading(0.0), has_heading(false), speed_hint(0.0) {}
    Waypoint2(double px, double py, double h = 0.0, bool use_h = false, double spd = 0.0)
        : x(px), y(py), heading(h), has_heading(use_h), speed_hint(spd) {}
};

class BezierPath
{
public:
    // Fixed lookup-table resolution. Arc-length queries use O(log N) std::lower_bound.
    static const int samples = 200;

    BezierPath();

    // Builds a single cubic Bezier starting at (0,0) facing +X to (dx,dy) with end_heading (rad)
    bool Configure(double dx, double dy, double end_heading = 0.0,
                   double minimum_radius = 0.0);

    // Builds a cubic Bezier directly from 4 control points (used by multi-waypoint splines)
    bool ConfigureFromControlPoints(const Point2 p[4], double minimum_radius = 0.0);

    // O(N) forward/backward curvature-limited velocity profile generator.
    // All linear arguments are in mm, mm/s, mm/s²:
    //   vᵢ = min(v_max, √(a_lat_max / |κᵢ|), v_max / (1 + ½·track_width_mm·|κᵢ|))
    bool BuildVelocityProfile(double v_max, double a_max, double a_lat_max,
                              double track_width_mm,
                              double v_start = 0.0, double v_end = 0.0,
                              double a_dec = -1.0);

    // Samples curvature-limited {velocity, acceleration} at arc distance s (mm)
    PathVelocitySample SampleProfile(double distance) const;

    // Samples curvature-limited {distance, velocity, acceleration, done} at elapsed time t (s)
    PathProfileState SampleProfileAtTime(double time) const;

    Point2 PointAt(double distance) const;
    double HeadingAt(double distance) const;
    double CurvatureAt(double distance) const;

    // Exact analytic curvature derivative dκ/ds in 1/mm² for angular accel feedforward
    double CurvatureDerivativeAt(double distance) const;

    double ProjectDistance(Point2 point) const;

    double length() const { return length_; }
    double max_curvature() const { return max_curvature_; }
    bool valid() const { return valid_; }
    bool has_velocity_profile() const { return has_profile_; }
    double profile_duration() const { return profile_duration_; }

private:
    Point2 p_[4];
    double table_[samples + 1];       // Cumulative arc length sᵢ (mm)
    double vel_profile_[samples + 1]; // Per-sample velocity limit vᵢ (mm/s)
    double time_table_[samples + 1];  // Cumulative timestamp tᵢ (s)
    double length_;
    double max_curvature_;
    double profile_duration_;
    bool valid_;
    bool has_profile_;

    double ParameterAt(double distance) const;
    void BuildTable();
    double CurvatureAtParameter(double t) const;
    double CurvatureDerivativeAtParameter(double t) const;
    static Point2 Eval(const Point2 p[4], double t);
    static Point2 Derivative(const Point2 p[4], double t);
    static Point2 SecondDerivative(const Point2 p[4], double t);
    static Point2 ThirdDerivative(const Point2 p[4]);
};

// Builds a C¹-continuous sequence of cubic Bezier segments through waypoints
// using Catmull-Rom tangents (or explicit waypoint headings when has_heading == true).
std::vector<BezierPath> BuildMultiWaypointPath(const std::vector<Waypoint2>& waypoints,
                                               double tension = 0.5,
                                               double minimum_radius = 0.0);

// Parses path.jerryio / CSV waypoint text (`x,y[,speed]`, ignoring `#` / `//` comments)
// into a list of Waypoint2 converted to mm via `unit_to_mm` (default 25.4 mm/in).
std::vector<Waypoint2> ParseJerryPath(const std::string& text, double unit_to_mm = 25.4);

#endif // BEZIER_H
