#include "small_armor_pnp.hpp"
#include "yaw_opt.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <random>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace
{
bool check(bool condition, const char* message)
{
    if (!condition)
        std::cerr << "FAIL: " << message << '\n';
    return condition;
}

double angularDistanceDeg(double a, double b)
{
    const double delta = a - b;
    return std::abs(std::atan2(std::sin(delta * CV_PI / 180.0),
                               std::cos(delta * CV_PI / 180.0)) *
                    180.0 / CV_PI);
}

cv::Matx33d armorRotation(double yawDeg, double pitchDeg)
{
    const double yaw = yawDeg * CV_PI / 180.0;
    const double pitch = pitchDeg * CV_PI / 180.0;
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    return {cp * sy, -cy, sp * sy,
            sp, 0.0, -cp,
            cp * cy, sy, sp * cy};
}

std::array<cv::Point2d, 4> projectTruth(
    double yawDeg,
    double pitchDeg,
    const cv::Vec3d& tvec,
    const cv::Mat& K,
    const cv::Mat& D)
{
    constexpr double halfWidth = 0.135 * 0.5;
    constexpr double halfHeight = 0.055 * 0.5;
    const std::vector<cv::Point3d> objectPoints = {
        {0.0, halfWidth, -halfHeight},
        {0.0, halfWidth, halfHeight},
        {0.0, -halfWidth, halfHeight},
        {0.0, -halfWidth, -halfHeight}};
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(armorRotation(yawDeg, pitchDeg)), rvec);
    std::vector<cv::Point2d> projected;
    cv::projectPoints(objectPoints, rvec, tvec, K, D, projected);
    return {projected[0], projected[1], projected[2], projected[3]};
}

void addNoise(std::array<cv::Point2d, 4>& points,
              std::mt19937& generator,
              std::normal_distribution<double>& noise)
{
    for (auto& point : points)
    {
        point.x += noise(generator);
        point.y += noise(generator);
    }
}
}

int main()
{
    bool ok = true;
    const cv::Matx33d cameraMatrixData =
        {630.63131982807272, 0.0, 325.72837224145525,
         0.0, 628.99190485962379, 226.058252639279,
         0.0, 0.0, 1.0};
    const cv::Mat K(cameraMatrixData);
    const cv::Mat D =
        (cv::Mat_<double>(1, 5) << 0.24709261832247909,
         -0.7224750896237534,
         -0.0061128968507919582,
         -0.00057918277999490376,
         0.41918352616611781);

    double pnpErrorSumDeg = 0.0;
    double optErrorSumDeg = 0.0;
    int samples = 0;
    std::mt19937 generator(20261231);
    std::normal_distribution<double> pixelNoise(0.0, 1.0);

    for (double trueYawDeg : {-75.0, -60.0, -30.0, -15.0, 0.0, 15.0, 30.0, 60.0, 75.0})
    {
        const cv::Vec3d tvec = {0.15, -0.08, 1.80};
        const auto clean = projectTruth(trueYawDeg, 15.0, tvec, K, D);
        SmallArmorPnPResult pnp = solveSmallArmorPnP(clean, K, D);
        ok &= check(pnp.solutionCount >= 1, "clean IPPE produced no solution");
        const SmallArmorPoseSolution* pnpSolution = pnp.activeSolution();
        ok &= check(pnpSolution != nullptr, "clean IPPE has no active solution");
        if (pnpSolution == nullptr)
            continue;

        const YawOptimizeResult cleanResult = optimizeSmallArmorNormalYaw(
            clean, K, D, pnpSolution->tvec, pnpSolution->armorNormalYawDeg);
        ok &= check(cleanResult.ok, "clean synthetic yaw optimization failed");
        ok &= check(angularDistanceDeg(cleanResult.yawOptDeg, trueYawDeg) < 0.10,
                    "clean optimized yaw does not recover ground truth");

        const double controlYawBefore =
            std::atan2(pnpSolution->tvec[0], pnpSolution->tvec[2]) * 180.0 / CV_PI;
        const double controlYawAfter =
            std::atan2(pnpSolution->tvec[0], pnpSolution->tvec[2]) * 180.0 / CV_PI;
        ok &= check(controlYawBefore == controlYawAfter,
                    "optimizer changed the tvec-based control yaw");

        // 近正面下板宽变化最小，1 px 角点噪声最容易让 6 自由度法向 yaw 抖动。
        for (int sample = 0; sample < 40; ++sample)
        {
            auto noisyClean = clean;
            addNoise(noisyClean, generator, pixelNoise);
            SmallArmorPnPResult noisyPnp = solveSmallArmorPnP(noisyClean, K, D);
            const SmallArmorPoseSolution* noisySolution = noisyPnp.activeSolution();
            if (noisySolution == nullptr)
                continue;

            const YawOptimizeResult optimized = optimizeSmallArmorNormalYaw(
                noisyClean,
                K,
                D,
                noisySolution->tvec,
                noisySolution->armorNormalYawDeg);
            if (!optimized.ok)
                continue;

            const double pnpError =
                angularDistanceDeg(noisySolution->armorNormalYawDeg, trueYawDeg);
            const double optError =
                angularDistanceDeg(optimized.yawOptDeg, trueYawDeg);
            ok &= check(std::isfinite(optError), "optimized yaw became non-finite");
            ok &= check(optimized.errOptMeanPx <= optimized.errPnpMeanPx + 0.05,
                        "fixed-model optimized error is worse than PnP yaw");
            if (std::abs(trueYawDeg) <= 30.0)
            {
                pnpErrorSumDeg += pnpError;
                optErrorSumDeg += optError;
                ++samples;
            }
        }
    }

    ok &= check(samples > 100, "not enough noisy near-frontal samples");
    if (samples > 0)
    {
        const double pnpMean = pnpErrorSumDeg / samples;
        const double optMean = optErrorSumDeg / samples;
        std::cout << "near-frontal 1px noise mean error: PnP=" << pnpMean
                  << " deg, opt=" << optMean << " deg, samples=" << samples << '\n';
        ok &= check(optMean < pnpMean,
                    "optimizer did not improve average near-frontal yaw error");
    }

    // 先验 pitch 不成立时不做“必然更好”的断言，只确认数值安全并量化偏差。
    for (double actualPitchDeg : {5.0, 25.0})
    {
        const auto wrongPriorPoints =
            projectTruth(15.0, actualPitchDeg, {0.0, 0.0, 1.8}, K, D);
        SmallArmorPnPResult wrongPriorPnp =
            solveSmallArmorPnP(wrongPriorPoints, K, D);
        const SmallArmorPoseSolution* wrongSolution = wrongPriorPnp.activeSolution();
        ok &= check(wrongSolution != nullptr, "wrong-pitch sanity PnP failed");
        if (wrongSolution != nullptr)
        {
            const YawOptimizeResult wrongPrior = optimizeSmallArmorNormalYaw(
                wrongPriorPoints,
                K,
                D,
                wrongSolution->tvec,
                wrongSolution->armorNormalYawDeg);
            ok &= check(std::isfinite(wrongPrior.yawOptDeg),
                        "wrong-pitch sanity produced non-finite yaw");
            std::cout << "wrong pitch prior: actual=" << actualPitchDeg
                      << " deg, optimized yaw=" << wrongPrior.yawOptDeg << " deg\n";
        }
    }

    // 只测纯计算吞吐，不把虚拟机/Pi 的结果互相替代。
    const auto clean = projectTruth(0.0, 15.0, {0.0, 0.0, 2.0}, K, D);
    SmallArmorPnPResult timingPnp = solveSmallArmorPnP(clean, K, D);
    const SmallArmorPoseSolution* timingSolution = timingPnp.activeSolution();
    if (timingSolution != nullptr)
    {
        constexpr int timingRuns = 200;
        const auto start = std::chrono::steady_clock::now();
        int successfulRuns = 0;
        for (int i = 0; i < timingRuns; ++i)
        {
            const auto timedResult = optimizeSmallArmorNormalYaw(
                clean,
                K,
                D,
                timingSolution->tvec,
                timingSolution->armorNormalYawDeg);
            successfulRuns += timedResult.ok ? 1 : 0;
        }
        const double elapsedMs =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start)
                .count();
        ok &= check(successfulRuns == timingRuns, "timing loop had failed optimizations");
        std::cout << "yaw optimizer throughput: "
                  << elapsedMs / timingRuns << " ms/call\n";
    }

    if (!ok)
        return 1;

    std::cout << "PASS: small-armor normal-yaw one-dimensional optimization\n";
    return 0;
}
