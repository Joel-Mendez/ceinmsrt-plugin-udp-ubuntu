#ifndef WALKING_SPEED_ESTIMATE_HPP
#define WALKING_SPEED_ESTIMATE_HPP


class WalkingSpeedEstimate {
public:
    // double theta_max;         // [deg] (deg2rad happens inside)
    // double theta_min;         // [deg] (deg2rad happens inside)
    // double length_leg;        // [m]
    // double stride_frequency;  // [strides/s]

    double get_speed(float theta_max, float theta_min, float length_leg, float stride_frequency);

private:
    double continuousEstimate(float theta_max, float theta_min, float length_leg, float stride_frequency);
    double updateEstimate(double continuous_estimate, float theta_max, float theta_min);
    float prev_theta_max_ = 0.0f;  // [rad] New Max Check delay
    double held_speed_ = 0.0;  // [m/s] update-or-hold / prev_estimate delay
    double pi = 3.14159265358979323846;
};

#endif // WALKING_SPEED_ESTIMATE_HPP


