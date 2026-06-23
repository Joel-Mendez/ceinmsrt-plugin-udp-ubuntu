#ifndef WALKING_SPEED_ESTIMATE_HPP
#define WALKING_SPEED_ESTIMATE_HPP


class WalkingSpeedEstimate {
public:
    float get_speed(float theta_max, float theta_min, float length_leg, float stride_frequency);

private:
    float continuousEstimate(float theta_max, float theta_min, float length_leg, float stride_frequency);
    float updateEstimate(float continuous_estimate, float theta_max, float theta_min);
    float prev_theta_max_ = 0.0f;  // [rad]
    float held_speed_ = 0.0f;      // [m/s]
    float pi = 3.14159265358979323846f;
};

#endif // WALKING_SPEED_ESTIMATE_HPP


