#include "Gait_Phase.h"
#include <algorithm>
#include <cmath>

void GaitPhaseEstimate::updateWindows(float angle){
    angle = angle * 180.0f / M_PI;
    // Max Window Update
    while (!maxWindow.empty() && maxWindow.back().first <= angle)
    {
        maxWindow.pop_back();
    }
    maxWindow.push_back({angle, sample_index});

    while (maxWindow.front().second <= sample_index - window_length)
    {
        maxWindow.pop_front();
    }

    // Min Window Update
    while (!minWindow.empty() && minWindow.back().first >= angle)
    {
        minWindow.pop_back();
    }
    minWindow.push_back({angle, sample_index});

    while (minWindow.front().second <= sample_index - window_length)
    {
        minWindow.pop_front();
    }

    // Update Values
    theta_max = std::max((float)maxWindow.front().first, (float)max_floor);
    theta_min = std::min((float)minWindow.front().first, (float)min_ceiling);
    angle_range = theta_max - theta_min; 

    // Increment Index
    ++sample_index;
}

void GaitPhaseEstimate::calcExtrema(float pos, float vel, float time){
    // Mid Stance
    if(prev_pos >= 0.0 && pos < 0){ 
        min_hip_vel = vel;
    }

    // Mid Swing
    if(prev_pos <= 0.0 && pos > 0){
        max_hip_vel = vel;
    }

    // End of  Flexion (~Heel Strike)
    if(prev_vel >= 0.0 && vel < 0 && (time-hs_time)>= 0.8){
        max_hip_pos = pos; 
        stride_time = time-hs_time; 
        stride_frequency = 1/stride_time; 
        hs_time = time; 
        stance_detect = 1; 
    }

    // End of Extension (~Toe off)
    if(prev_vel <= 0.0 && vel > 0 && (time-to_time)>= 0.8){
        min_hip_pos = pos; 
        to_time = time; 
        swing_detect = 1; 
        stride_detect = 1; 
    }

    // Center/scaling update trigger (0.03s debounce)
    if(prev_vel <= 0.0 && vel > 0 && (time - center_update_time_) >= 0.03){
        center_update_detect = 1;
        center_update_time_ = time;
    }

    prev_pos = pos;
    prev_vel = vel;  
}

void GaitPhaseEstimate::calcCenterValues(float max_pos, float min_pos, float max_vel, float min_vel){
    center_angle = .5*(max_pos + min_pos);
    center_vel = .5*(max_vel + min_vel);
}

void GaitPhaseEstimate::calcScalingFactor(float max_pos, float min_pos, float max_vel, float min_vel){
    float pos_range = abs(max_pos-min_pos);
    float vel_range = abs(max_vel-min_vel);

    if (pos_range == 0) {
        scaling_factor = 0;
    }
    else {
        scaling_factor = vel_range/pos_range;
    }

}

void GaitPhaseEstimate::calcGaitPhase(float pos, float vel){
    if (scaling_factor == 0) {
        gait_phase = 0;
        return;
    }
    float y = (vel - center_vel);
    float x = -1*(pos - center_angle)*scaling_factor;
    gait_phase = std::atan2(y,x);
}

void GaitPhaseEstimate::updateGaitPhase(float pos, float vel, float time, float pos_max, float pos_min, float vel_max, float vel_min){
    updateWindows(pos);
    pos = pos * 180.0f / M_PI;
    calcExtrema(pos, vel, time);

    if (center_update_detect) {
        after_first_stride = 1;
        calcCenterValues(pos_max, pos_min, vel_max, vel_min);
        calcScalingFactor(pos_max, pos_min, vel_max, vel_min);
    }

    if (after_first_stride == 1) {
        calcGaitPhase(pos, vel);
    }

    reset_stride_events();
}

void GaitPhaseEstimate::reset_stride_events(){
    stride_detect = 0;
    swing_detect = 0;
    stance_detect = 0;
    center_update_detect = 0;
}