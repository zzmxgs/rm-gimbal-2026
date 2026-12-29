#include "small_armor_pnp.hpp"

#include <cmath>
#include <iostream>
#include <vector>

#include <opencv2/calib3d.hpp>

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
}

int main()
{
    bool ok = true;

    const cv::Matx33d cameraMatrixData =
        {629.0, 0.0, 320.0,
         0.0, 629.0, 240.0,
         0.0, 0.0, 1.0};
    const cv::Mat cameraMatrix(cameraMatrixData);
    const cv::Mat distortion = cv::Mat::zeros(1, 5, CV_64F);
    const std::vector<cv::Point3d> objectPoints = {
        {0.0, 0.0675, -0.0275},
        {0.0, 0.0675, 0.0275},
        {0.0, -0.0675, 0.0275},
        {0.0, -0.0675, -0.0275}};

    // 装甲板正对相机、上方向与相机 y 轴反向。
    const cv::Matx33d uprightR =
        {0.0, -1.0, 0.0,
         0.0, 0.0, -1.0,
         1.0, 0.0, 0.0};
    const double expectedRollDeg = 12.0;
    const double rollRad = expectedRollDeg * CV_PI / 180.0;
    const cv::Matx33d rollR =
        {std::cos(rollRad), -std::sin(rollRad), 0.0,
         std::sin(rollRad), std::cos(rollRad), 0.0,
         0.0, 0.0, 1.0};
    const cv::Matx33d knownR = rollR * uprightR;
    const cv::Vec3d knownT = {0.0, 0.0, 1.50};
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(knownR), rvec);

    std::vector<cv::Point2d> projected;
    cv::projectPoints(objectPoints, rvec, knownT, cameraMatrix, distortion, projected);
    const std::array<cv::Point2d, 4> observed = {
        projected[0], projected[1], projected[2], projected[3]};

    SmallArmorPnPResult result = solveSmallArmorPnP(observed, cameraMatrix, distortion);
    ok &= check(result.solutionCount == 2, "generic IPPE did not return two positive-depth solutions");
    const SmallArmorPoseSolution* solution = result.activeSolution();
    ok &= check(solution != nullptr, "preferred IPPE solution is unavailable");
    if (solution != nullptr)
    {
        const double knownYaw = std::atan2(knownT[0], knownT[2]) * 180.0 / CV_PI;
        const double knownPitch =
            std::atan2(-knownT[1], std::hypot(knownT[0], knownT[2])) * 180.0 / CV_PI;

        ok &= check(nearlyEqual(solution->tvec[0], knownT[0], 1e-4),
                    "recovered tvec.x differs from ground truth");
        ok &= check(nearlyEqual(solution->tvec[1], knownT[1], 1e-4),
                    "recovered tvec.y differs from ground truth");
        ok &= check(nearlyEqual(solution->tvec[2], knownT[2], 1e-4),
                    "recovered tvec.z differs from ground truth");
        ok &= check(solution->reprojectionRmsePx < 1e-3,
                    "reprojection RMSE is too large for an exact projection");
        ok &= check(nearlyEqual(solution->yawErrDeg, knownYaw, 1e-3),
                    "yaw error does not point at the target");
        ok &= check(nearlyEqual(solution->pitchErrDeg, knownPitch, 1e-3),
                    "pitch error does not point at the target");
        ok &= check(nearlyEqual(solution->rollErrDeg, expectedRollDeg, 0.05),
                    "roll error has the wrong magnitude or sign");
        if (!nearlyEqual(solution->rollErrDeg, expectedRollDeg, 0.05))
        {
            std::cerr << "  selected roll=" << solution->rollErrDeg
                      << " normalYaw=" << solution->armorNormalYawDeg
                      << " upColumn=(" << solution->R_camera_from_armor(0, 2)
                      << ", " << solution->R_camera_from_armor(1, 2)
                      << ", " << solution->R_camera_from_armor(2, 2) << ")\n";
            for (int i = 0; i < result.solutionCount; ++i)
            {
                const auto& candidate = result.solutions[static_cast<std::size_t>(i)];
                std::cerr << "  candidate[" << i << "] rmse="
                          << candidate.reprojectionRmsePx
                          << " roll=" << candidate.rollErrDeg
                          << " normalYaw=" << candidate.armorNormalYawDeg
                          << " upColumn=(" << candidate.R_camera_from_armor(0, 2)
                          << ", " << candidate.R_camera_from_armor(1, 2)
                          << ", " << candidate.R_camera_from_armor(2, 2) << ")\n";
            }
        }
    }

    // 板面正对相机但目标偏离光轴：yaw/pitch 应指向目标，完成 yaw、pitch
    // 补偿后 roll 应仍为零，不能被横向位置错误地混入。
    cv::Rodrigues(cv::Mat(uprightR), rvec);
    const cv::Vec3d obliqueT = {0.30, -0.10, 1.50};
    cv::projectPoints(objectPoints, rvec, obliqueT, cameraMatrix, distortion, projected);
    const std::array<cv::Point2d, 4> obliqueObserved = {
        projected[0], projected[1], projected[2], projected[3]};
    const SmallArmorPnPResult obliqueResult =
        solveSmallArmorPnP(obliqueObserved, cameraMatrix, distortion);
    const SmallArmorPoseSolution* obliqueSolution = obliqueResult.activeSolution();
    ok &= check(obliqueSolution != nullptr, "oblique IPPE solution is unavailable");
    if (obliqueSolution != nullptr)
    {
        const double expectedYaw = std::atan2(obliqueT[0], obliqueT[2]) * 180.0 / CV_PI;
        const double expectedPitch =
            std::atan2(-obliqueT[1], std::hypot(obliqueT[0], obliqueT[2])) * 180.0 / CV_PI;
        ok &= check(nearlyEqual(obliqueSolution->yawErrDeg, expectedYaw, 1e-3),
                    "oblique yaw error is incorrect");
        ok &= check(nearlyEqual(obliqueSolution->pitchErrDeg, expectedPitch, 1e-3),
                    "oblique pitch error is incorrect");
        ok &= check(nearlyEqual(obliqueSolution->rollErrDeg, 0.0, 0.05),
                    "oblique target incorrectly produces roll error");
    }

    // 直接构造两组近等误差的候选，确认选择器在误差接近时跟随上一帧，
    // 而不是在近正面的镜像姿态之间随机切换。
    if (result.solutionCount == 2)
    {
        SmallArmorPnPResult continuityCase = result;
        continuityCase.solutions[0].reprojectionRmsePx = 0.40;
        continuityCase.solutions[1].reprojectionRmsePx = 0.45;
        continuityCase.preferredIndex = 0;
        continuityCase.selectedIndex = -1;

        SmallArmorPoseSelector selector;
        selector.accept(continuityCase, 1);
        const int selected = selector.select(continuityCase);
        ok &= check(selected == 1, "pose selector did not prefer temporal continuity");
    }

    if (!ok)
        return 1;

    std::cout << "PASS: small-armor PnP and temporal solution selection\n";
    return 0;
}
