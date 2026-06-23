#include "GetJointAngleRangeBlock.h"
#include <algorithm>

GetJointAngleRangeBlock::GetJointAngleRangeBlock(int windowLength,
                                                  double maxFloor,
                                                  double minCeiling)
    : windowLength_(windowLength)
    , maxFloor_(maxFloor)
    , minCeiling_(minCeiling)
{
}

void GetJointAngleRangeBlock::step(double angle,
                                    double& thetaMax,
                                    double& thetaMin,
                                    double& range)
{
    // -----------------------------------------------------------------
    // Moving Maximum (monotonic deque, O(1) amortized per step):
    // Keep the deque in decreasing order of value. Before inserting the
    // new sample, pop from the back any stored values that are <= the
    // new sample (they can never be the max again while the new, newer
    // and larger-or-equal sample is still in the window). Then pop from
    // the front any entries that have fallen outside the window.
    // The front of the deque is always the current moving maximum.
    // -----------------------------------------------------------------
    while (!maxWindow_.empty() && maxWindow_.back().first <= angle)
    {
        maxWindow_.pop_back();
    }
    maxWindow_.push_back({angle, sampleIndex_});

    while (maxWindow_.front().second <= sampleIndex_ - windowLength_)
    {
        maxWindow_.pop_front();
    }

    const double movingMax = maxWindow_.front().first;

    // -----------------------------------------------------------------
    // Moving Minimum: symmetric logic, increasing order of value.
    // -----------------------------------------------------------------
    while (!minWindow_.empty() && minWindow_.back().first >= angle)
    {
        minWindow_.pop_back();
    }
    minWindow_.push_back({angle, sampleIndex_});

    while (minWindow_.front().second <= sampleIndex_ - windowLength_)
    {
        minWindow_.pop_front();
    }

    const double movingMin = minWindow_.front().first;

    ++sampleIndex_;

    // -----------------------------------------------------------------
    // theta_max = max(movingMax, maxFloor_)
    // theta_min = min(movingMin, minCeiling_)
    // -----------------------------------------------------------------
    thetaMax = std::max(movingMax, maxFloor_);
    thetaMin = std::min(movingMin, minCeiling_);

    // -----------------------------------------------------------------
    // range = theta_max - theta_min
    // -----------------------------------------------------------------
    range = thetaMax - thetaMin;
}
