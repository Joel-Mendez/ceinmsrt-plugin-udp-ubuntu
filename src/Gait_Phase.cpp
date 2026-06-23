#include "Gait_Phase.h"
#include <algorithm>
#include <cmath>

void GaitPhaseEstimate::update(float angle){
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


