#include "Walking_Speed_Estimate.h"

#include <cmath>

double WalkingSpeedEstimate::get_speed(float theta_max, float theta_min, float length_leg, float stride_frequency)
{
    theta_max = (pi/180)*theta_max; 
    theta_min = (pi/180)*theta_min; 
    const double continuous_estimate = continuousEstimate(theta_max, theta_min, length_leg, stride_frequency);
    const double walking_speed = updateEstimate(continuous_estimate, theta_max, theta_min);

    return walking_speed;
}

double WalkingSpeedEstimate::continuousEstimate(float theta_max, float theta_min, float length_leg, float stride_frequency)
{
    const double s_max = std::sin(std::abs(theta_max));
    const double s_min = std::sin(std::abs(theta_min));
    const double step_length = length_leg * (s_max + s_min);
    const double stride_length = 2.0 * step_length;

    return stride_length * stride_frequency;
}

double WalkingSpeedEstimate::updateEstimate(double continuous_estimate, float theta_max, float theta_min)
{
    const bool new_max = (theta_max != prev_theta_max_);
    const bool amp_ok = (theta_max - theta_min) > 0.2;
    const bool update_trigger = new_max && amp_ok;

    if (update_trigger) {
        held_speed_ = continuous_estimate;  // [m/s]
    }

    prev_theta_max_ = theta_max;

    return held_speed_ * 3.6;
}