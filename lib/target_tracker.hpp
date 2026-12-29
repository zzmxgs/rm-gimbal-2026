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
    TargetTracker();

    AimTarget update(const std::vector<Armor>& armors, const cv::Size& frameSize);
    // 给定 dt 的确定性入口，供离线回放和单元测试使用。
    AimTarget update(const std::vector<Armor>& armors,
                     const cv::Size& frameSize,
                     double dtSeconds);
    double trackedRollDeg() const;
    bool hasAngleTrack() const;
    void reset();

private:
    Tracker1D x_;
    Tracker1D y_;
    Tracker1D d_;
    Tracker1D yaw_;
    Tracker1D pitch_;
    Tracker1D roll_;
    int lostCount_ = 0;
    long long tPrev_ = 0;
};
