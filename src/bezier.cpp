#include "bezier.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

// ============================================================================
// Cubic Bezier Path Geometry, Velocity Profiling & Multi-Waypoint Splines
// ============================================================================

static double norm(Point2 p)
{
    return std::sqrt(p.x * p.x + p.y * p.y);
}

static double cross(Point2 a, Point2 b)
{
    return a.x * b.y - a.y * b.x;
}

static double dot(Point2 a, Point2 b)
{
    return a.x * b.x + a.y * b.y;
}

BezierPath::BezierPath()
    : length_(0.0),
      max_curvature_(0.0),
      profile_duration_(0.0),
      valid_(false),
      has_profile_(false)
{
    for (int i = 0; i < 4; ++i) {
        p_[i] = {0.0, 0.0};
    }
    for (int i = 0; i <= samples; ++i) {
        table_[i] = 0.0;
        vel_profile_[i] = 0.0;
        time_table_[i] = 0.0;
    }
}

Point2 BezierPath::Eval(const Point2 p[4], double t)
{
    const double u = 1.0 - t;
    return p[0] * (u * u * u) +
           p[1] * (3.0 * u * u * t) +
           p[2] * (3.0 * u * t * t) +
           p[3] * (t * t * t);
}

Point2 BezierPath::Derivative(const Point2 p[4], double t)
{
    const double u = 1.0 - t;
    return (p[1] - p[0]) * (3.0 * u * u) +
           (p[2] - p[1]) * (6.0 * u * t) +
           (p[3] - p[2]) * (3.0 * t * t);
}

Point2 BezierPath::SecondDerivative(const Point2 p[4], double t)
{
    return (p[2] - p[1] * 2.0 + p[0]) * (6.0 * (1.0 - t)) +
           (p[3] - p[2] * 2.0 + p[1]) * (6.0 * t);
}

Point2 BezierPath::ThirdDerivative(const Point2 p[4])
{
    return (p[3] - p[2] * 3.0 + p[1] * 3.0 - p[0]) * 6.0;
}

double BezierPath::CurvatureAtParameter(double t) const
{
    const Point2 d = Derivative(p_, t);
    const Point2 dd = SecondDerivative(p_, t);
    const double n = norm(d);
    return n < 1e-9 ? 0.0 : cross(d, dd) / (n * n * n);
}

double BezierPath::CurvatureDerivativeAtParameter(double t) const
{
    // dκ/ds = (d × ddd) / |d|⁴ − 3 · (d × dd) · (d · dd) / |d|⁶
    const Point2 d = Derivative(p_, t);
    const Point2 dd = SecondDerivative(p_, t);
    const Point2 ddd = ThirdDerivative(p_);
    const double n2 = dot(d, d);
    if (n2 < 1e-12) {
        return 0.0;
    }
    const double n4 = n2 * n2;
    const double n6 = n4 * n2;
    return (cross(d, ddd) / n4) - (3.0 * cross(d, dd) * dot(d, dd) / n6);
}

void BezierPath::BuildTable()
{
    table_[0] = 0.0;
    Point2 last = Eval(p_, 0.0);

    for (int i = 1; i <= samples; ++i) {
        const Point2 q = Eval(p_, static_cast<double>(i) / samples);
        table_[i] = table_[i - 1] + norm(q - last);
        last = q;
    }

    length_ = table_[samples];
    max_curvature_ = 0.0;

    for (int i = 0; i <= samples; ++i) {
        const double k = std::fabs(CurvatureAtParameter(static_cast<double>(i) / samples));
        max_curvature_ = std::max(max_curvature_, k);
    }

    has_profile_ = false;
    profile_duration_ = 0.0;
}

bool BezierPath::Configure(double dx, double dy, double end_heading, double min_radius)
{
    valid_ = false;
    has_profile_ = false;
    profile_duration_ = 0.0;
    if (!std::isfinite(dx) || !std::isfinite(dy) ||
        !std::isfinite(end_heading) || !std::isfinite(min_radius)) {
        return false;
    }
    const double chord = std::sqrt(dx * dx + dy * dy);
    if (chord < 1e-9) return false;
    if (min_radius > 0.0 && min_radius < 0.01) return false;

    double d = 0.4 * chord;
    double scale = 1.0;
    const Point2 end = {dx, dy};

    for (int iteration = 0; iteration < 30; ++iteration) {
        p_[0] = {0.0, 0.0};
        p_[1] = {d, 0.0};
        p_[2] = {dx - d * std::cos(end_heading), dy - d * std::sin(end_heading)};
        p_[3] = end;

        BuildTable();

        if (min_radius <= 0.0 || max_curvature_ <= (1.0 / min_radius)) {
            valid_ = true;
            return true;
        }

        scale *= 1.15;
        d = 0.4 * chord * scale;
    }

    valid_ = false;
    return false;
}

bool BezierPath::ConfigureFromControlPoints(const Point2 p[4], double min_radius)
{
    valid_ = false;
    has_profile_ = false;
    profile_duration_ = 0.0;
    if (!std::isfinite(min_radius)) return false;
    if (min_radius > 0.0 && min_radius < 0.01) return false;

    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(p[i].x) || !std::isfinite(p[i].y)) {
            return false;
        }
        p_[i] = p[i];
    }

    BuildTable();
    if (length_ < 1e-9) {
        return false;
    }
    if (min_radius > 0.0 && max_curvature_ > (1.0 / min_radius)) {
        return false;
    }

    valid_ = true;
    return true;
}

double BezierPath::ParameterAt(double distance) const
{
    // O(log N) binary search over monotonic arc-length table
    if (length_ <= 1e-9 || distance <= 0.0) return 0.0;
    if (distance >= length_) return 1.0;

    const double* it = std::lower_bound(table_, table_ + samples + 1, distance);
    const int i = static_cast<int>(it - table_);
    if (i <= 0) return 0.0;
    if (i > samples) return 1.0;

    const double span = std::max(1e-9, table_[i] - table_[i - 1]);
    const double f = (distance - table_[i - 1]) / span;
    return (static_cast<double>(i - 1) + f) / static_cast<double>(samples);
}

Point2 BezierPath::PointAt(double distance) const
{
    return Eval(p_, ParameterAt(distance));
}

double BezierPath::HeadingAt(double distance) const
{
    const Point2 d = Derivative(p_, ParameterAt(distance));
    return std::atan2(d.y, d.x);
}

double BezierPath::CurvatureAt(double distance) const
{
    return CurvatureAtParameter(ParameterAt(distance));
}

double BezierPath::CurvatureDerivativeAt(double distance) const
{
    return CurvatureDerivativeAtParameter(ParameterAt(distance));
}

double BezierPath::ProjectDistance(Point2 point) const
{
    double best = 0.0;
    double best_error = 1e300;

    for (int i = 0; i <= samples; ++i) {
        const Point2 d = Eval(p_, static_cast<double>(i) / samples) - point;
        const double e = d.x * d.x + d.y * d.y;
        if (e < best_error) {
            best_error = e;
            best = table_[i];
        }
    }
    return best;
}

bool BezierPath::BuildVelocityProfile(double v_max, double a_max, double a_lat_max,
                                      double track_width_mm,
                                      double v_start, double v_end,
                                      double a_dec)
{
    has_profile_ = false;
    profile_duration_ = 0.0;
    if (!valid_ || length_ <= 1e-9 ||
        !std::isfinite(v_max) || v_max <= 0.0 ||
        !std::isfinite(a_max) || a_max <= 0.0 ||
        !std::isfinite(a_lat_max) || a_lat_max <= 0.0 ||
        !std::isfinite(track_width_mm) || track_width_mm < 0.0 ||
        !std::isfinite(v_start) || v_start < 0.0 ||
        !std::isfinite(v_end) || v_end < 0.0 ||
        !std::isfinite(a_dec)) {
        return false;
    }

    const double decel = (a_dec > 0.0) ? a_dec : a_max;

    // 1. Curvature & differential-drive kinematic velocity ceiling at each sample
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(samples);
        const double abs_k = std::fabs(CurvatureAtParameter(t));
        const double v_lat = (abs_k > 1e-9) ? std::sqrt(a_lat_max / abs_k) : v_max;
        const double v_kin = v_max / (1.0 + 0.5 * track_width_mm * abs_k);
        vel_profile_[i] = std::min(v_max, std::min(v_lat, v_kin));
    }

    // Apply entry/exit chaining velocities
    vel_profile_[0] = std::min(vel_profile_[0], v_start);
    vel_profile_[samples] = std::min(vel_profile_[samples], v_end);

    // 2. Forward acceleration pass: vᵢ ≤ √(v_{i−1}² + 2·a_max·ds)
    for (int i = 1; i <= samples; ++i) {
        const double ds = std::max(0.0, table_[i] - table_[i - 1]);
        const double v_prev = vel_profile_[i - 1];
        const double v_reach = std::sqrt(v_prev * v_prev + 2.0 * a_max * ds);
        if (v_reach < vel_profile_[i]) {
            vel_profile_[i] = v_reach;
        }
    }

    // 3. Backward deceleration pass: vᵢ ≤ √(v_{i+1}² + 2·decel·ds)
    for (int i = samples - 1; i >= 0; --i) {
        const double ds = std::max(0.0, table_[i + 1] - table_[i]);
        const double v_next = vel_profile_[i + 1];
        const double v_reach = std::sqrt(v_next * v_next + 2.0 * decel * ds);
        if (v_reach < vel_profile_[i]) {
            vel_profile_[i] = v_reach;
        }
    }

    // 4. Integrate segment travel times for time-based trajectory sampling
    time_table_[0] = 0.0;
    for (int i = 1; i <= samples; ++i) {
        const double ds = std::max(0.0, table_[i] - table_[i - 1]);
        const double v_avg = 0.5 * (vel_profile_[i - 1] + vel_profile_[i]);
        double dt_seg = 0.0;
        if (v_avg > 1e-6) {
            dt_seg = ds / v_avg;
        } else if (ds > 1e-9) {
            dt_seg = std::sqrt(2.0 * ds / std::min(a_max, decel));
        }
        time_table_[i] = time_table_[i - 1] + dt_seg;
    }

    profile_duration_ = time_table_[samples];
    has_profile_ = true;
    return true;
}

PathVelocitySample BezierPath::SampleProfile(double distance) const
{
    if (!has_profile_ || !valid_ || length_ <= 1e-9) {
        return {0.0, 0.0};
    }

    const double s = std::max(0.0, std::min(length_, distance));
    const double* it = std::lower_bound(table_, table_ + samples + 1, s);
    int i = static_cast<int>(it - table_);
    if (i <= 0) i = 1;
    if (i > samples) i = samples;

    const double s0 = table_[i - 1];
    const double ds = table_[i] - s0;
    const double v0 = vel_profile_[i - 1];
    const double v1 = vel_profile_[i];

    if (ds <= 1e-9) {
        return {v0, 0.0};
    }

    const double a = (v1 * v1 - v0 * v0) / (2.0 * ds);
    const double v2 = std::max(0.0, v0 * v0 + 2.0 * a * (s - s0));
    return {std::sqrt(v2), a};
}

PathProfileState BezierPath::SampleProfileAtTime(double time) const
{
    if (!has_profile_ || !valid_ || profile_duration_ <= 0.0) {
        return {length_, 0.0, 0.0, true};
    }
    if (time >= profile_duration_) {
        return {length_, vel_profile_[samples], 0.0, true};
    }
    if (time <= 0.0) {
        const double dt0 = time_table_[1] - time_table_[0];
        const double a0 = (dt0 > 1e-9) ? ((vel_profile_[1] - vel_profile_[0]) / dt0) : 0.0;
        return {0.0, vel_profile_[0], a0, false};
    }

    const double* it = std::lower_bound(time_table_, time_table_ + samples + 1, time);
    int i = static_cast<int>(it - time_table_);
    if (i <= 0) i = 1;
    if (i > samples) i = samples;

    const double t0 = time_table_[i - 1];
    const double dt_seg = time_table_[i] - t0;
    const double v0 = vel_profile_[i - 1];
    const double v1 = vel_profile_[i];

    if (dt_seg <= 1e-9) {
        return {table_[i], v1, 0.0, false};
    }

    const double tau = time - t0;
    const double a = (v1 - v0) / dt_seg;
    const double v = std::max(0.0, v0 + a * tau);
    const double s_raw = table_[i - 1] + v0 * tau + 0.5 * a * tau * tau;
    const double s = std::max(table_[i - 1], std::min(table_[i], s_raw));
    return {s, v, a, false};
}

// ============================================================================
// Multi-Waypoint Cubic Hermite / Catmull-Rom Spline Builder
// ============================================================================

std::vector<BezierPath> BuildMultiWaypointPath(const std::vector<Waypoint2>& waypoints,
                                               double tension,
                                               double minimum_radius)
{
    std::vector<BezierPath> segments;
    const size_t n = waypoints.size();
    if (n < 2 || !std::isfinite(tension)) {
        return segments;
    }

    std::vector<Point2> pts(n);
    for (size_t i = 0; i < n; ++i) {
        pts[i] = {waypoints[i].x, waypoints[i].y};
    }

    // Compute per-waypoint tangent vectors (Hermite derivative dP/du)
    std::vector<Point2> tangents(n, {0.0, 0.0});
    for (size_t i = 0; i < n; ++i) {
        if (waypoints[i].has_heading) {
            double scale = 0.0;
            if (i == 0) {
                scale = norm(pts[1] - pts[0]);
            } else if (i == n - 1) {
                scale = norm(pts[n - 1] - pts[n - 2]);
            } else {
                scale = 0.5 * (norm(pts[i] - pts[i - 1]) + norm(pts[i + 1] - pts[i]));
            }
            tangents[i] = {scale * std::cos(waypoints[i].heading),
                           scale * std::sin(waypoints[i].heading)};
        } else if (i == 0) {
            tangents[i] = pts[1] - pts[0];
        } else if (i == n - 1) {
            tangents[i] = pts[n - 1] - pts[n - 2];
        } else {
            tangents[i] = (pts[i + 1] - pts[i - 1]) * tension;
        }
    }

    segments.reserve(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) {
        const Point2 chord = pts[i + 1] - pts[i];
        if (norm(chord) < 1e-6) {
            continue;
        }
        // Cubic Hermite (P₀, T₀, P₁, T₁) → Cubic Bezier control points
        const Point2 ctrl[4] = {
            pts[i],
            pts[i] + tangents[i] * (1.0 / 3.0),
            pts[i + 1] - tangents[i + 1] * (1.0 / 3.0),
            pts[i + 1]
        };
        BezierPath seg;
        if (!seg.ConfigureFromControlPoints(ctrl, minimum_radius)) {
            segments.clear();
            return segments;
        }
        segments.push_back(seg);
    }

    return segments;
}

// ============================================================================
// path.jerryio / CSV Waypoint Text Parser (No Exceptions, C++11)
// ============================================================================

std::vector<Waypoint2> ParseJerryPath(const std::string& text, double unit_to_mm)
{
    std::vector<Waypoint2> result;
    if (!std::isfinite(unit_to_mm) || unit_to_mm <= 0.0) {
        return result;
    }

    size_t pos = 0;
    const size_t len = text.size();
    while (pos < len) {
        size_t eol = text.find('\n', pos);
        if (eol == std::string::npos) {
            eol = len;
        }

        // Trim leading spaces/tabs and trailing \r
        size_t start = pos;
        while (start < eol && (text[start] == ' ' || text[start] == '\t' || text[start] == '\r')) {
            ++start;
        }
        size_t end = eol;
        while (end > start && (text[end - 1] == ' ' || text[end - 1] == '\t' || text[end - 1] == '\r')) {
            --end;
        }

        pos = (eol < len) ? (eol + 1) : len;

        if (start >= end) continue;
        if (text[start] == '#') continue;
        if (end - start >= 2 && text[start] == '/' && text[start + 1] == '/') continue;

        const std::string line = text.substr(start, end - start);
        const char* cur = line.c_str();
        char* next = 0;

        // Parse x
        const double x_raw = std::strtod(cur, &next);
        if (next == cur || !std::isfinite(x_raw)) continue;
        while (*next == ' ' || *next == '\t') ++next;
        if (*next != ',') continue;
        cur = next + 1;

        // Parse y
        const double y_raw = std::strtod(cur, &next);
        if (next == cur || !std::isfinite(y_raw)) continue;

        // Optional 3rd column (speed hint in path.jerryio format)
        double speed_hint = 0.0;
        while (*next == ' ' || *next == '\t') ++next;
        if (*next == ',') {
            cur = next + 1;
            const double s_raw = std::strtod(cur, &next);
            if (next != cur && std::isfinite(s_raw)) {
                speed_hint = s_raw;
            }
        }

        const double x_mm = x_raw * unit_to_mm;
        const double y_mm = y_raw * unit_to_mm;

        // Skip duplicate consecutive points to avoid zero-length spline segments
        if (!result.empty()) {
            const double dx = x_mm - result.back().x;
            const double dy = y_mm - result.back().y;
            if (dx * dx + dy * dy < 1e-6) {
                continue;
            }
        }

        result.push_back(Waypoint2(x_mm, y_mm, 0.0, false, speed_hint));
    }

    return result;
}
