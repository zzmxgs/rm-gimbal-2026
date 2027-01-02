#pragma once

#include <array>

#include <opencv2/core.hpp>

// 固定 tvec、装甲板 pitch=15°、roll=0，只优化板面法向 yaw。
// 这个模块只产生独立的质量观测，不修改 PnP 解、控制误差或串口协议。
struct YawOptimizeOptions
{
    double armorWidthMeters = 0.135;
    double armorLightLengthMeters = 0.055;
    double armorPitchDeg = 15.0;
    double searchMinDeg = -85.0;
    double searchMaxDeg = 85.0;
    double coarseStepDeg = 2.0;
    int maxGaussNewtonIterations = 6;
    double maxStepDeg = 5.0;
    double damping = 1e-6;
    double convergenceDeg = 1e-4;
    // 优化后的同模型误差不应比原始 yaw 明显更差。
    double maxErrorIncreasePx = 0.05;
};

struct YawOptimizeResult
{
    bool ok = false;
    double yawPnpDeg = 0.0;
    double yawOptDeg = 0.0;
    double yawCoarseDeg = 0.0;

    // 同一固定 pitch/roll/tvec 模型下的每角点平均距离。
    double errPnpMeanPx = 0.0;
    double errOptMeanPx = 0.0;
    double costPnpPx2 = 0.0;
    double costOptPx2 = 0.0;

    std::array<cv::Point2d, 4> projectedPnp{};
    std::array<cv::Point2d, 4> projectedOpt{};
    int gaussNewtonIterations = 0;
    const char* failureReason = "";
};

// observedPoints 顺序与 solveSmallArmorPnP 一致：
// 左灯条下端、左灯条上端、右灯条上端、右灯条下端。
// tvecRaw 必须是选中 IPPE 解的原始平移，不能使用扣除镜头前端偏移后的 distance。
YawOptimizeResult optimizeSmallArmorNormalYaw(
    const std::array<cv::Point2d, 4>& observedPoints,
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortionCoefficients,
    const cv::Vec3d& tvecRaw,
    double normalYawPnpDeg,
    const YawOptimizeOptions& options = {});
