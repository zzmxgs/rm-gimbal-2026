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
        ok &= check(nearlyEqual(solution->tvec[0], knownT[0], 1e-4),
                    "recovered tvec.x differs from ground truth");
        ok &= check(nearlyEqual(solution->tvec[1], knownT[1], 1e-4),
                    "recovered tvec.y differs from ground truth");
        ok &= check(nearlyEqual(solution->tvec[2], knownT[2], 1e-4),
                    "recovered tvec.z differs from ground truth");
        ok &= check(solution->reprojectionRmsePx < 1e-3,
                    "reprojection RMSE is too large for an exact projection");
    }

    // 板面正对相机但目标偏离光轴：PnP 仍应恢复正确的相机系平移。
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
        ok &= check(nearlyEqual(obliqueSolution->tvec[0], obliqueT[0], 1e-4),
                    "oblique tvec.x is incorrect");
        ok &= check(nearlyEqual(obliqueSolution->tvec[1], obliqueT[1], 1e-4),
                    "oblique tvec.y is incorrect");
        ok &= check(nearlyEqual(obliqueSolution->tvec[2], obliqueT[2], 1e-4),
                    "oblique tvec.z is incorrect");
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

    // 自制模拟板宽 135 mm、灯条长 72.4 mm 时，使用相同实测模型应恢复真实平移；
    // 若仍套标准 55 mm，深度会因宽高约束冲突而明显变短。
    {
        const SmallArmorModel simulatedModel{0.135, 0.0724};
        const double simulatedHalfHeight = simulatedModel.lightLengthMeters * 0.5;
        const std::vector<cv::Point3d> simulatedPoints = {
            {0.0, 0.0675, -simulatedHalfHeight},
            {0.0, 0.0675, simulatedHalfHeight},
            {0.0, -0.0675, simulatedHalfHeight},
            {0.0, -0.0675, -simulatedHalfHeight}};
        const cv::Vec3d simulatedTvec = {0.0, 0.0, 1.0};
        cv::Rodrigues(cv::Mat(uprightR), rvec);
        cv::projectPoints(simulatedPoints,
                          rvec,
                          simulatedTvec,
                          cameraMatrix,
                          distortion,
                          projected);
        const std::array<cv::Point2d, 4> simulatedObserved = {
            projected[0], projected[1], projected[2], projected[3]};
        const SmallArmorPnPResult matched =
            solveSmallArmorPnP(simulatedObserved, cameraMatrix, distortion, simulatedModel);
        const SmallArmorPnPResult standard =
            solveSmallArmorPnP(simulatedObserved, cameraMatrix, distortion);
        const SmallArmorPoseSolution* matchedSolution = matched.activeSolution();
        const SmallArmorPoseSolution* standardSolution = standard.activeSolution();
        ok &= check(matchedSolution != nullptr && standardSolution != nullptr,
                    "simulated-height PnP returned no solution");
        if (matchedSolution != nullptr && standardSolution != nullptr)
        {
            ok &= check(nearlyEqual(matchedSolution->tvec[2], 1.0, 1e-4),
                        "matched simulated light length did not recover one-meter depth");
            ok &= check(standardSolution->tvec[2] < matchedSolution->tvec[2] - 0.1,
                        "standard 55 mm model did not reproduce depth compression");
        }
    }

    if (!ok)
        return 1;

    std::cout << "PASS: small-armor PnP and temporal solution selection\n";
    return 0;
}
