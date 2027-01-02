#include "small_armor_pnp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace
{
// 只有两组解误差足够接近时才使用上一帧做时序裁决。
constexpr double kCloseSolutionAbsolutePx = 0.25;
constexpr double kCloseSolutionRelative = 0.02;

// 位姿明显不同且误差非常接近时，公开歧义标记。
constexpr double kAmbiguousRotationDeg = 10.0;

// 1 米平移差按 200 度的旋转差计入连续性代价。
constexpr double kTranslationContinuityWeightDegPerMeter = 200.0;
constexpr int kMissingFramesBeforeReset = 10;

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

cv::Vec3d toVec3d(const cv::Mat& value)
{
    return {value.at<double>(0), value.at<double>(1), value.at<double>(2)};
}

cv::Matx33d toRotationMatrix(const cv::Mat& rvec)
{
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    cv::Matx33d result;
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
            result(row, col) = R.at<double>(row, col);
    }
    return result;
}

bool allFinite(const cv::Vec3d& value)
{
    return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

void computeReprojectionError(
    const std::vector<cv::Point3d>& objectPoints,
    const std::vector<cv::Point2d>& imagePoints,
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortionCoefficients,
    SmallArmorPoseSolution& solution)
{
    std::vector<cv::Point2d> projected;
    cv::projectPoints(objectPoints,
                      solution.rvec,
                      solution.tvec,
                      cameraMatrix,
                      distortionCoefficients,
                      projected);

    double squaredSum = 0.0;
    double maximum = 0.0;
    for (std::size_t i = 0; i < projected.size(); ++i)
    {
        const double error = cv::norm(projected[i] - imagePoints[i]);
        squaredSum += error * error;
        maximum = std::max(maximum, error);
    }

    solution.reprojectionRmsePx =
        std::sqrt(squaredSum / static_cast<double>(projected.size()));
    solution.reprojectionMaxPx = maximum;
}

double closeSolutionThresholdPx(double bestErrorPx)
{
    return std::max(kCloseSolutionAbsolutePx, kCloseSolutionRelative * bestErrorPx);
}

double continuityCost(
    const SmallArmorPoseSolution& candidate,
    const cv::Matx33d& previousR,
    const cv::Vec3d& previousT)
{
    return rotationDistanceDeg(previousR, candidate.R_camera_from_armor) +
           kTranslationContinuityWeightDegPerMeter *
               cv::norm(candidate.tvec - previousT);
}
}

double rotationDistanceDeg(const cv::Matx33d& a, const cv::Matx33d& b)
{
    const cv::Matx33d relative = a.t() * b;
    const double cosine =
        std::clamp((relative(0, 0) + relative(1, 1) + relative(2, 2) - 1.0) *
                       0.5,
                   -1.0,
                   1.0);
    return radiansToDegrees(std::acos(cosine));
}

SmallArmorPnPResult solveSmallArmorPnP(
    const std::array<cv::Point2d, 4>& observedPoints,
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortionCoefficients,
    const SmallArmorModel& model)
{
    SmallArmorPnPResult result;
    if (!(model.lightCenterDistanceMeters > 0.0) ||
        !(model.lightLengthMeters > 0.0))
        return result;

    const double halfWidth = model.lightCenterDistanceMeters * 0.5;
    const double halfHeight = model.lightLengthMeters * 0.5;
    const std::vector<cv::Point3d> objectPoints = {
        {0.0, halfWidth, -halfHeight},   // 左灯条下端
        {0.0, halfWidth, halfHeight},    // 左灯条上端
        {0.0, -halfWidth, halfHeight},   // 右灯条上端
        {0.0, -halfWidth, -halfHeight}}; // 右灯条下端
    const std::vector<cv::Point2d> imagePoints = {
        observedPoints[0],
        observedPoints[1],
        observedPoints[2],
        observedPoints[3]};

    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    const int rawSolutionCount = cv::solvePnPGeneric(
        objectPoints,
        imagePoints,
        cameraMatrix,
        distortionCoefficients,
        rvecs,
        tvecs,
        false,
        cv::SOLVEPNP_IPPE);

    std::vector<SmallArmorPoseSolution> validSolutions;
    const std::size_t solutionLimit =
        std::min<std::size_t>(2, static_cast<std::size_t>(std::max(0, rawSolutionCount)));
    for (std::size_t i = 0; i < solutionLimit && i < rvecs.size() && i < tvecs.size(); ++i)
    {
        SmallArmorPoseSolution solution;
        solution.rvec = toVec3d(rvecs[i]);
        solution.tvec = toVec3d(tvecs[i]);
        if (!allFinite(solution.rvec) || !allFinite(solution.tvec) || solution.tvec[2] <= 0.0)
            continue;

        solution.R_camera_from_armor = toRotationMatrix(rvecs[i]);
        computeReprojectionError(objectPoints,
                                 imagePoints,
                                 cameraMatrix,
                                 distortionCoefficients,
                                 solution);
        solution.armorNormalYawDeg = radiansToDegrees(
            std::atan2(solution.R_camera_from_armor(0, 0),
                       solution.R_camera_from_armor(2, 0)));
        solution.valid = true;
        validSolutions.push_back(solution);
    }

    std::sort(validSolutions.begin(),
              validSolutions.end(),
              [](const SmallArmorPoseSolution& lhs, const SmallArmorPoseSolution& rhs)
              {
                  // 近正面时两组解误差几乎相同，首帧优先保留朝向更接近正面的解。
                  const double errorGap = lhs.reprojectionRmsePx - rhs.reprojectionRmsePx;
                  if (std::abs(errorGap) > 1e-9)
                      return errorGap < 0.0;
                  return std::abs(lhs.armorNormalYawDeg) < std::abs(rhs.armorNormalYawDeg);
              });

    result.solutionCount = static_cast<int>(std::min<std::size_t>(2, validSolutions.size()));
    for (int i = 0; i < result.solutionCount; ++i)
        result.solutions[static_cast<std::size_t>(i)] = validSolutions[static_cast<std::size_t>(i)];

    if (result.solutionCount == 0)
        return result;

    result.preferredIndex = 0;
    if (result.solutionCount == 2)
    {
        result.solutionErrorGapPx = std::abs(
            result.solutions[0].reprojectionRmsePx -
            result.solutions[1].reprojectionRmsePx);
        result.solutionRotationGapDeg = rotationDistanceDeg(
            result.solutions[0].R_camera_from_armor,
            result.solutions[1].R_camera_from_armor);
        result.ambiguous =
            result.solutionErrorGapPx <= closeSolutionThresholdPx(
                                            result.solutions[0].reprojectionRmsePx) &&
            result.solutionRotationGapDeg >= kAmbiguousRotationDeg;
    }
    return result;
}

int SmallArmorPoseSelector::select(SmallArmorPnPResult& result) const
{
    if (result.solutionCount <= 0 || result.preferredIndex < 0)
    {
        result.selectedIndex = -1;
        return -1;
    }
    if (result.solutionCount == 1)
    {
        result.selectedIndex = result.preferredIndex;
        return result.selectedIndex;
    }

    const int bestErrorIndex = result.preferredIndex;
    if (!hasPreviousPose_)
    {
        result.selectedIndex = bestErrorIndex;
        return result.selectedIndex;
    }

    const double bestErrorPx = result.solutions[static_cast<std::size_t>(bestErrorIndex)]
                                   .reprojectionRmsePx;
    int selectedIndex = bestErrorIndex;
    double bestContinuityCost = std::numeric_limits<double>::infinity();
    for (int i = 0; i < result.solutionCount; ++i)
    {
        const auto& candidate = result.solutions[static_cast<std::size_t>(i)];
        if (candidate.reprojectionRmsePx - bestErrorPx >
            closeSolutionThresholdPx(bestErrorPx))
            continue;

        const double cost = continuityCost(candidate, previousR_, previousT_);
        if (cost < bestContinuityCost)
        {
            bestContinuityCost = cost;
            selectedIndex = i;
        }
    }

    result.selectedIndex = selectedIndex;
    return selectedIndex;
}

void SmallArmorPoseSelector::accept(
    const SmallArmorPnPResult& result,
    int solutionIndex)
{
    if (solutionIndex < 0 || solutionIndex >= result.solutionCount)
        return;

    const auto& selected = result.solutions[static_cast<std::size_t>(solutionIndex)];
    if (!selected.valid)
        return;

    previousR_ = selected.R_camera_from_armor;
    previousT_ = selected.tvec;
    hasPreviousPose_ = true;
    consecutiveMissingFrames_ = 0;
}

void SmallArmorPoseSelector::markTargetMissing()
{
    if (!hasPreviousPose_)
        return;
    ++consecutiveMissingFrames_;
    if (consecutiveMissingFrames_ > kMissingFramesBeforeReset)
        reset();
}

void SmallArmorPoseSelector::reset()
{
    hasPreviousPose_ = false;
    previousR_ = cv::Matx33d::eye();
    previousT_ = {0.0, 0.0, 0.0};
    consecutiveMissingFrames_ = 0;
}
