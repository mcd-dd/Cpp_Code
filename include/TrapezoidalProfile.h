#pragma once

#include <cmath>
#include <algorithm>

class TrapezoidalProfile
{
public:
    TrapezoidalProfile(double max_speed, double accel);

    double update_dynamic(
        double target_speed,
        double dt,
        double err,
        double slow_th,
        double mid_th,
        double A_min,
        double A_max
    );

    void reset();

    double getSpeed() const { return speed; }

private:
    double max_speed;
    double speed;
    double accel;
};

// Utility equivalent of Python desired_speed_from_err()
double desired_speed_from_err(
    double err,
    double slow_th,
    double mid_th,
    double far_th,
    double max_speed,
    double slow_speed
);
