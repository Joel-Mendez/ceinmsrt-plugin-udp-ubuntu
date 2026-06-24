#ifndef GAIT_PHASE_HPP
#define GAIT_PHASE_HPP

#include <deque>
#include <utility>

class GaitPhaseEstimate {
public:
    float theta_max; 
    float theta_min; 
    float prev_pos = 0; 
    float prev_vel = 0; 
    float max_hip_pos; 
    float min_hip_pos;
    float max_hip_vel; 
    float min_hip_vel; 
    float hs_time = 0; 
    float to_time = 0; 
    float stride_time;
    float stride_frequency;
    float angle_range; 
    float center_angle; 
    float center_vel; 
    float scaling_factor; 
    bool after_first_stride = 0; 
    bool stride_detect = 0;
    bool swing_detect = 0;
    bool stance_detect = 0;
    bool mid_swing_detect = 0;
    bool mid_stance_detect = 0;
    bool center_update_detect = 0;
    float gait_phase = 0;
    void updateWindows(float angle);
    void calcExtrema(float pos, float vel, float time);
    void calcCenterValues(float max_pos, float min_pos, float max_vel, float min_vel);
    void calcScalingFactor(float max_pos, float min_pos, float max_vel, float min_vel);
    void calcGaitPhase(float pos, float vel);
    void updateGaitPhase(float pos, float vel, float time, float pos_max, float pos_min, float vel_max, float vel_min);
    void reset_stride_events();
private:

    // Moving window parameters for Theta Max and Theta Min
    int window_length = 135;
    double max_floor = 5.0;
    double min_ceiling = -5.0;
    int sample_index = 0;
    float center_update_time_ = 0.0f;
    std::deque<std::pair<float, int>> maxWindow;
    std::deque<std::pair<float, int>> minWindow;
    
};

#endif
