#ifndef GAIT_PHASE_HPP
#define GAIT_PHASE_HPP

#include <deque>
#include <utility>

class GaitPhaseEstimate {
public:
    float theta_max; 
    float theta_min; 
    float angle_range; 
    void update(float angle);
private:

    // Moving window parameters for Theta Max and Theta Min
    int window_length = 135;
    double max_floor = 5.0; 
    double min_ceiling = -5.0;
    int sample_index = 0; 
    std::deque<std::pair<float, int>> maxWindow;
    std::deque<std::pair<float, int>> minWindow;
    
};

#endif
