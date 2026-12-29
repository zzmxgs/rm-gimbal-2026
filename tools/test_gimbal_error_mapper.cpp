#include "gimbal_error_mapper.hpp"

#include <cmath>
#include <iostream>

namespace
{
bool nearlyEqual(double actual, double expected, double tolerance)
{
    return std::abs(actual - expected) <= tolerance;
}

bool check(bool condition, const char* message)
{
    if (!condition)
        std::cerr << "FAIL: " << message << '\n';
    return condition;
}

SmallArmorPoseSolution uprightPose(double rollDeg)
{
    const cv::Matx33d uprightR =
        {0.0, -1.0, 0.0,
         0.0, 0.0, -1.0,
         1.0, 0.0, 0.0};
    const double rollRad = rollDeg * CV_PI / 180.0;
    const cv::Matx33d rollR =
        {std::cos(rollRad), -std::sin(rollRad), 0.0,
         std::sin(rollRad), std::cos(rollRad), 0.0,
         0.0, 0.0, 1.0};

    SmallArmorPoseSolution pose;
    pose.valid = true;
    pose.tvec = {0.30, -0.10, 1.50};
    pose.R_camera_from_armor = rollR * uprightR;
    return pose;
}
}

int main()
{
    bool ok = true;

    // v1.0 保持协议已经确认的旧 pitch 定义，不把球形 pitch 静默发给电控。
    SmallArmorPoseSolution pose = uprightPose(20.0);
    const double rightY = 100.0 * std::tan(20.0 * CV_PI / 180.0);
    GimbalErrorObservation error = mapSmallArmorPoseToGimbalError(
        pose, cv::Point2d(0.0, 0.0), cv::Point2d(100.0, rightY));

    ok &= check(error.valid, "valid pose did not produce a mapping");
    ok &= check(nearlyEqual(error.yawDeg,
                            std::atan2(0.30, 1.50) * 180.0 / CV_PI,
                            1e-6),
                "v1.0 yaw definition is wrong");
    ok &= check(nearlyEqual(error.pitchDeg,
                            -std::atan2(-0.10, 1.50) * 180.0 / CV_PI,
                            1e-6),
                "v1.0 pitch definition is wrong");
    ok &= check(error.pitchDeg > 0.0, "target above camera must be pitch positive");
    ok &= check(nearlyEqual(error.rollDeg, 20.0, 1e-6),
                "right wing down must be roll positive");
    ok &= check(nearlyEqual(error.pnpRollDeg, 20.0, 1e-6),
                "PnP roll cross-check has the wrong sign");
    ok &= check(error.rollCrossCheckOk,
                "consistent line and PnP roll failed cross-check");

    GimbalErrorObservation leftDown = mapSmallArmorPoseToGimbalError(
        uprightPose(-15.0), cv::Point2d(0.0, 0.0), cv::Point2d(100.0, -30.0));
    ok &= check(leftDown.valid && leftDown.rollDeg < 0.0,
                "left wing down must be roll negative");

    SmallArmorPoseSolution invalid;
    ok &= check(!mapSmallArmorPoseToGimbalError(
                     invalid, cv::Point2d(0.0, 0.0), cv::Point2d(100.0, 0.0))
                     .valid,
                "invalid pose was mapped");

    if (!ok)
        return 1;

    std::cout << "PASS: protocol gimbal error mapping and roll cross-check\n";
    return 0;
}
