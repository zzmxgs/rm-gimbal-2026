#pragma once

#include <vector>
#include "armor.hpp"
#include "aim_target.hpp"
#include "tracker1d.hpp"

// 用 1D Kalman 跟踪 x/y/距离，负责在连续帧中选出同一块装甲板。
// 当前只用于目标选择，不改变发给电控的 yaw/pitch 误差角含义。
class TargetTracker
{
public:
    AimTarget update(const std::vector<Armor>& armors, const cv::Size& frameSize);
    void reset();

private:
    Tracker1D x_;
    Tracker1D y_;
    Tracker1D d_;
    int lostCount_ = 0;
    long long tPrev_ = 0;
};
