#include "TrapezoidalProfile.h"

TrapezoidalProfile::TrapezoidalProfile(double max_speed_, double accel_)
    : max_speed(max_speed_), speed(0.0), accel(accel_)
{
}

double TrapezoidalProfile::update_dynamic(
    double target_speed,
    double dt,
    double err,
    double slow_th,
    double mid_th,
    double A_min,
    double A_max
)
{
    if (dt <= 0.0)
        return speed;

    double a = std::abs(err);
    double accel_used;

    if (a < slow_th)
    {
        accel_used = A_min;
    }
    else if (a < mid_th)
    {
        double frac = (a - slow_th) / (mid_th - slow_th);
        accel_used = A_min + frac * (A_max - A_min);
    }
    else
    {
        accel_used = A_max;
    }

    double max_delta = accel_used * dt;
    double delta = target_speed - speed;

    if (std::abs(delta) <= max_delta)
    {
        speed = target_speed;
    }
    else
    {
        speed += (delta > 0 ? 1.0 : -1.0) * max_delta;
    }

    speed = std::clamp(speed, -max_speed, max_speed);
    return speed;
}

void TrapezoidalProfile::reset()
{
    speed = 0.0;
}

double desired_speed_from_err(
    double err,
    double slow_th,
    double mid_th,
    double far_th,
    double max_speed,
    double slow_speed
)
{
    double a = std::abs(err);
    double sgn = (err > 0) - (err < 0);

    if (a < slow_th)
    {
        return sgn * slow_speed;
    }
    else if (a < mid_th)
    {
        double frac = (a - slow_th) / (mid_th - slow_th);
        return sgn * (slow_speed + frac * (max_speed - slow_speed));
    }
    else
    {
        double frac_far = std::min(1.0, (a - mid_th) / std::max(1e-6, far_th - mid_th));
        return sgn * (max_speed * (0.8 + 0.2 * frac_far));
    }
}
