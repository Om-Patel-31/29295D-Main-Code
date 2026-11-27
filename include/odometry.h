#ifndef ODOMETRY_H
#define ODOMETRY_H

// Midpoint arc-chord differential-drive odometry with 5225A tracking-wheel
// offset compensation. Pose coordinates are mm and heading is rad; wheel
// distances are cumulative mm and inertial rate is rad/s.

struct Pose2
{
    // x and y use the fixed field frame (mm); heading is clockwise-positive rad
    // after subtracting the startup bias.
    double x;
    double y;
    double heading;
};

struct OdometryMeasurement
{
    // left/right/vertical are cumulative distances in mm.
    // inertial_heading is rad and inertial_rate is rad/s.
    // vertical_valid indicates whether the parallel tracking wheel is installed
    // and producing trustworthy readings.
    double left_mm;
    double right_mm;
    double vertical_mm;
    double inertial_heading;
    double inertial_rate;
    bool vertical_valid;

    OdometryMeasurement()
        : left_mm(0.0),
          right_mm(0.0),
          vertical_mm(0.0),
          inertial_heading(0.0),
          inertial_rate(0.0),
          vertical_valid(true)
    {
    }

    OdometryMeasurement(double left, double right, double vertical,
                        double heading, double rate, bool vert_valid = true)
        : left_mm(left),
          right_mm(right),
          vertical_mm(vertical),
          inertial_heading(heading),
          inertial_rate(rate),
          vertical_valid(vert_valid)
    {
    }
};

class Odometry
{
public:
    Odometry();
    void Reset(const OdometryMeasurement& measurement, double heading_bias = 0.0);
    Pose2 Update(double dt, const OdometryMeasurement& measurement);

    // Overwrites the current field pose (e.g., from distance-sensor wall reset or MCL)
    // while keeping heading_bias_ consistent with the latest IMU reading.
    void SetPose(const Pose2& pose);

    Pose2 pose() const { return pose_; }
    double velocity() const { return velocity_; }
    double turn_rate() const { return turn_rate_; }

private:
    Pose2 pose_;
    OdometryMeasurement previous_;
    double heading_bias_;
    double velocity_;
    double turn_rate_;
    bool initialized_;
};

#endif // ODOMETRY_H
