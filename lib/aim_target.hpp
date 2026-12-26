#pragma once

#include <vector>
#include "armor.hpp"

// 从当前帧的所有装甲板中选一个用于跟踪：PnP 有效且离画面中心最近。
struct AimTarget
{
    bool found = false;
    float yaw = 0.f;     // 误差角，右正
    float pitch = 0.f;   // 误差角，抬头正
    float roll = 0.f;    // 当前为 0
};

AimTarget selectAimTarget(const std::vector<Armor>& armors, const cv::Size& frameSize);
