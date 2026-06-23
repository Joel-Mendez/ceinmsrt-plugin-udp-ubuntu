#ifndef GET_JOINT_ANGLE_RANGE_BLOCK_H
#define GET_JOINT_ANGLE_RANGE_BLOCK_H

#include <deque>

class GetJointAngleRangeBlock
{
public:
    // windowLength = number of samples in the moving max/min window (135 in the diagram)
    // maxFloor     = lower bound enforced on theta_max (5 in the diagram)
    // minCeiling   = upper bound enforced on theta_min (-5 in the diagram)
    explicit GetJointAngleRangeBlock(int windowLength = 135,
                                      double maxFloor = 5.0,
                                      double minCeiling = -5.0);

    // angle = current joint angle sample
    //
    // Outputs (by reference):
    //   thetaMax - max(movingMaximum(angle, windowLength), maxFloor)
    //   thetaMin - min(movingMinimum(angle, windowLength), minCeiling)
    //   range    - thetaMax - thetaMin
    void step(double angle,
              double& thetaMax,
              double& thetaMin,
              double& range);

private:
    const int    windowLength_;
    const double maxFloor_;
    const double minCeiling_;

    // Monotonic deques implementing O(1)-amortized moving max/min:
    // each stores (value, index) pairs, kept in decreasing (for max) or
    // increasing (for min) order of value, with stale entries (outside the
    // window) popped from the front.
    std::deque<std::pair<double, long long>> maxWindow_;
    std::deque<std::pair<double, long long>> minWindow_;

    long long sampleIndex_ = 0;
};

#endif
