#include "gimbal_error_mapper.hpp"

#include <algorithm>
#include <cmath>

namespace
{
double radiansToDegrees(double radians)
{
    return radians * 180.0 / CV_PI;
}

double degreesToRadians(double degrees)
{
    return degrees * CV_PI / 180.0;
}

double wrapDegrees(double degrees)
{
    return std::atan2(std::sin(degreesToRadians(degrees)),
                      std::cos(degreesToRadians(degrees))) *
           180.0 / CV_PI;
}
}

GimbalErrorObservation mapSmallArmorPoseToGimbalError(
    const SmallArmorPoseSolution& pose,
    const cv::Point2d& leftLightCenter,
    const cv::Point2d& rightLightCenter,
    const GimbalErrorMapperOptions& options)
{
    GimbalErrorObservation result;
    if (!pose.valid || pose.tvec[2] <= 0.0)
        return result;

    const double yawDeg =
        radiansToDegrees(std::atan2(pose.tvec[0], pose.tvec[2]));
    const double pitchDeg =
        radiansToDegrees(-std::atan2(pose.tvec[1], pose.tvec[2]));

    // 图像 x 向右、y 向下。因此右灯条更低时 atan2(dy, dx) 为正，
    // 与协议“右翼下沉为正”完全一致。
    const double dx = rightLightCenter.x - leftLightCenter.x;
    const double dy = rightLightCenter.y - leftLightCenter.y;
    if (std::hypot(dx, dy) <= 1e-9)
        return result;

    const double lineRollDeg = radiansToDegrees(std::atan2(dy, dx));

    // 物点 +z 沿灯条向上。把该三维方向投影到相机 xy 平面，
    // 即可独立于 tvec 检查装甲板在图像中的滚转角。
    const double upX = pose.R_camera_from_armor(0, 2);
    const double upY = pose.R_camera_from_armor(1, 2);
    double pnpRollDeg = 0.0;
    if (std::hypot(upX, upY) > 1e-9)
        pnpRollDeg = radiansToDegrees(std::atan2(upX, -upY));

    result.yawDeg = options.yawSign * yawDeg;
    result.pitchDeg = options.pitchSign * pitchDeg;
    result.rollDeg =
        wrapDegrees(options.rollSign * lineRollDeg - options.rollZeroOffsetDeg);
    result.pnpRollDeg = wrapDegrees(options.rollSign * pnpRollDeg);
    result.rollDifferenceDeg = wrapDegrees(result.rollDeg - result.pnpRollDeg);
    result.rollCrossCheckOk =
        std::abs(result.rollDifferenceDeg) <=
        std::max(0.0, options.rollCrossCheckToleranceDeg);
    result.valid = true;
    return result;
}
