#pragma once

#include <vector>
#include "armor.hpp"
#include "aim_target.hpp"
#include "tracker1d.hpp"
#include "angle_kalman_filter.hpp"

// x/y/距离继续用一维状态负责同一块装甲板关联；yaw/pitch/roll 使用
// 六状态角度/角速度滤波器，不改变协议误差角含义。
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
    AngleKalmanFilter angleFilter_;
    int lostCount_ = 0;
    long long tPrev_ = 0;
};
