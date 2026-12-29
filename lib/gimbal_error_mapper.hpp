#pragma once

#include <opencv2/core.hpp>

#include "small_armor_pnp.hpp"

// 协议 v1.0 的 yaw/pitch 是相对相机光轴的方向误差，roll 是画面内
// “右翼下沉为正”的误差；它们不是云台绝对欧拉角，也不是装甲板法线角。
struct GimbalErrorObservation
{
    bool valid = false;
    double yawDeg = 0.0;
    double pitchDeg = 0.0;

    // 默认发送值来自左右灯条中心连线，右灯条更低时为正。
    double rollDeg = 0.0;

    // 从 PnP 旋转矩阵的装甲板上方向独立估算的 roll，用于交叉检查。
    double pnpRollDeg = 0.0;
    double rollDifferenceDeg = 0.0;
    bool rollCrossCheckOk = false;
};

struct GimbalErrorMapperOptions
{
    double yawSign = 1.0;
    double pitchSign = 1.0;
    double rollSign = 1.0;
    double rollZeroOffsetDeg = 0.0;
    double rollCrossCheckToleranceDeg = 5.0;
};

// 保持 v1.0 已经与电控确认的误差定义：
//   yaw   = atan2(t.x, t.z)，右正
//   pitch = -atan2(t.y, t.z)，抬头正
// roll 由左、右灯条中心在图像中的连线估算，右翼下沉为正。
GimbalErrorObservation mapSmallArmorPoseToGimbalError(
    const SmallArmorPoseSolution& pose,
    const cv::Point2d& leftLightCenter,
    const cv::Point2d& rightLightCenter,
    const GimbalErrorMapperOptions& options = {});
