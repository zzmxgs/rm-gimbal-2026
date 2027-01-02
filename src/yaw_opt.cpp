#include "yaw_opt.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct ProjectionParameters
{
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;

    cv::Mat cameraMatrix;
    cv::Mat distortion;
    std::vector<cv::Point3d> objectPoints;
    std::array<cv::Point2d, 4> observedIdeal{};
    std::array<cv::Point3d, 4> rotatedObjectAtZeroYaw{};
};

struct ProjectionEvaluation
{
    bool valid = false;
    std::array<cv::Point2d, 4> projectedIdeal{};
    double costPx2 = std::numeric_limits<double>::infinity();
};

double degToRad(double degrees)
{
    return degrees * kPi / 180.0;
}

double radToDeg(double radians)
{
    return radians * 180.0 / kPi;
}

double wrapDegrees(double degrees)
{
    return std::atan2(std::sin(degToRad(degrees)), std::cos(degToRad(degrees))) *
           180.0 / kPi;
}

bool finitePoint(const cv::Point2d& point)
{
    return std::isfinite(point.x) && std::isfinite(point.y);
}

bool prepareParameters(
    const std::array<cv::Point2d, 4>& observedPoints,
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortionCoefficients,
    const cv::Vec3d& tvecRaw,
    double armorWidthMeters,
    double armorLightLengthMeters,
    double pitchDeg,
    ProjectionParameters& parameters)
{
    if (cameraMatrix.rows != 3 || cameraMatrix.cols != 3 || cameraMatrix.empty())
        return false;
    if (distortionCoefficients.empty())
        return false;
    if (!std::isfinite(tvecRaw[0]) || !std::isfinite(tvecRaw[1]) ||
        !std::isfinite(tvecRaw[2]) || tvecRaw[2] <= 0.0)
        return false;
    if (!(armorWidthMeters > 0.0) || !(armorLightLengthMeters > 0.0))
        return false;
    for (const auto& point : observedPoints)
    {
        if (!finitePoint(point))
            return false;
    }

    cv::Mat cameraMatrixDouble;
    cameraMatrix.convertTo(cameraMatrixDouble, CV_64F);
    parameters.fx = cameraMatrixDouble.at<double>(0, 0);
    parameters.fy = cameraMatrixDouble.at<double>(1, 1);
    parameters.cx = cameraMatrixDouble.at<double>(0, 2);
    parameters.cy = cameraMatrixDouble.at<double>(1, 2);
    if (!std::isfinite(parameters.fx) || !std::isfinite(parameters.fy) ||
        std::abs(parameters.fx) < 1e-9 || std::abs(parameters.fy) < 1e-9)
        return false;

    parameters.cameraMatrix = cameraMatrixDouble;
    distortionCoefficients.convertTo(parameters.distortion, CV_64F);

    std::vector<cv::Point2d> observedVector(observedPoints.begin(), observedPoints.end());
    std::vector<cv::Point2d> undistorted;
    cv::undistortPoints(
        observedVector,
        undistorted,
        parameters.cameraMatrix,
        parameters.distortion,
        cv::noArray(),
        parameters.cameraMatrix);
    if (undistorted.size() != observedPoints.size())
        return false;
    for (std::size_t i = 0; i < observedPoints.size(); ++i)
    {
        if (!finitePoint(undistorted[i]))
            return false;
        parameters.observedIdeal[i] = undistorted[i];
    }

    const double halfWidth = armorWidthMeters * 0.5;
    const double halfHeight = armorLightLengthMeters * 0.5;
    parameters.objectPoints = {
        {0.0, halfWidth, -halfHeight},
        {0.0, halfWidth, halfHeight},
        {0.0, -halfWidth, halfHeight},
        {0.0, -halfWidth, -halfHeight}};

    const double pitch = degToRad(pitchDeg);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    // R0(pitch) = [0 -1 0; sp 0 -cp; cp 0 sp]
    for (std::size_t i = 0; i < parameters.objectPoints.size(); ++i)
    {
        const auto& point = parameters.objectPoints[i];
        parameters.rotatedObjectAtZeroYaw[i] = {
            -point.y,
            -cp * point.z + sp * point.x,
            sp * point.z + cp * point.x};
    }
    return true;
}

ProjectionEvaluation evaluateProjection(
    const ProjectionParameters& parameters,
    const cv::Vec3d& tvecRaw,
    double yawDeg)
{
    ProjectionEvaluation evaluation;
    const double yaw = degToRad(yawDeg);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    double cost = 0.0;
    for (std::size_t i = 0; i < parameters.rotatedObjectAtZeroYaw.size(); ++i)
    {
        const auto& q = parameters.rotatedObjectAtZeroYaw[i];
        const double x = c * q.x + s * q.z + tvecRaw[0];
        const double y = q.y + tvecRaw[1];
        const double z = -s * q.x + c * q.z + tvecRaw[2];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z <= 1e-9)
            return evaluation;

        const double u = parameters.cx + parameters.fx * x / z;
        const double v = parameters.cy + parameters.fy * y / z;
        if (!std::isfinite(u) || !std::isfinite(v))
            return evaluation;

        evaluation.projectedIdeal[i] = {u, v};
        const double dx = u - parameters.observedIdeal[i].x;
        const double dy = v - parameters.observedIdeal[i].y;
        cost += dx * dx + dy * dy;
    }
    evaluation.costPx2 = cost;
    evaluation.valid = std::isfinite(cost);
    return evaluation;
}

bool evaluateResidualAndJacobian(
    const ProjectionParameters& parameters,
    const cv::Vec3d& tvecRaw,
    double yawDeg,
    std::array<double, 8>& residual,
    std::array<double, 8>& jacobianPerRad)
{
    const double yaw = degToRad(yawDeg);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    for (std::size_t i = 0; i < parameters.rotatedObjectAtZeroYaw.size(); ++i)
    {
        const auto& q = parameters.rotatedObjectAtZeroYaw[i];
        const double x = c * q.x + s * q.z + tvecRaw[0];
        const double y = q.y + tvecRaw[1];
        const double z = -s * q.x + c * q.z + tvecRaw[2];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || z <= 1e-9)
            return false;

        // d(Ry(yaw) * q) / d(yaw) = (z_rot, 0, -x_rot)。
        const double dx = z - tvecRaw[2];
        const double dz = -(x - tvecRaw[0]);
        const double inverseZ = 1.0 / z;
        const double inverseZ2 = inverseZ * inverseZ;

        const double u = parameters.cx + parameters.fx * x * inverseZ;
        const double v = parameters.cy + parameters.fy * y * inverseZ;
        const double du = parameters.fx * (dx * z - x * dz) * inverseZ2;
        const double dv = parameters.fy * (-y * dz) * inverseZ2;
        if (!std::isfinite(u) || !std::isfinite(v) ||
            !std::isfinite(du) || !std::isfinite(dv))
            return false;

        residual[2 * i] = u - parameters.observedIdeal[i].x;
        residual[2 * i + 1] = v - parameters.observedIdeal[i].y;
        jacobianPerRad[2 * i] = du;
        jacobianPerRad[2 * i + 1] = dv;
    }
    return true;
}

bool projectWithLens(
    const ProjectionParameters& parameters,
    const cv::Vec3d& tvecRaw,
    double yawDeg,
    std::array<cv::Point2d, 4>& projected)
{
    const double yaw = degToRad(yawDeg);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    std::vector<cv::Point3d> cameraPoints;
    cameraPoints.reserve(parameters.rotatedObjectAtZeroYaw.size());
    for (const auto& q : parameters.rotatedObjectAtZeroYaw)
    {
        cameraPoints.emplace_back(
            c * q.x + s * q.z,
            q.y,
            -s * q.x + c * q.z);
    }

    std::vector<cv::Point2d> projectedVector;
    cv::projectPoints(cameraPoints,
                      cv::Vec3d(0.0, 0.0, 0.0),
                      tvecRaw,
                      parameters.cameraMatrix,
                      parameters.distortion,
                      projectedVector);
    if (projectedVector.size() != projected.size())
        return false;
    for (std::size_t i = 0; i < projected.size(); ++i)
    {
        if (!finitePoint(projectedVector[i]))
            return false;
        projected[i] = projectedVector[i];
    }
    return true;
}

double meanCornerError(
    const std::array<cv::Point2d, 4>& projected,
    const std::array<cv::Point2d, 4>& observed)
{
    double sum = 0.0;
    for (std::size_t i = 0; i < projected.size(); ++i)
        sum += cv::norm(projected[i] - observed[i]);
    return sum / static_cast<double>(projected.size());
}

double squaredCornerError(
    const std::array<cv::Point2d, 4>& projected,
    const std::array<cv::Point2d, 4>& observed)
{
    double sum = 0.0;
    for (std::size_t i = 0; i < projected.size(); ++i)
    {
        const cv::Point2d delta = projected[i] - observed[i];
        sum += delta.dot(delta);
    }
    return sum;
}
}

YawOptimizeResult optimizeSmallArmorNormalYaw(
    const std::array<cv::Point2d, 4>& observedPoints,
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortionCoefficients,
    const cv::Vec3d& tvecRaw,
    double normalYawPnpDeg,
    const YawOptimizeOptions& options)
{
    YawOptimizeResult result;
    result.yawPnpDeg = normalYawPnpDeg;
    result.yawOptDeg = normalYawPnpDeg;
    if (!std::isfinite(normalYawPnpDeg))
    {
        result.failureReason = "non_finite_pnp_yaw";
        return result;
    }
    if (!(options.searchMaxDeg > options.searchMinDeg) ||
        !(options.coarseStepDeg > 0.0) ||
        options.maxGaussNewtonIterations < 0 ||
        !(options.maxStepDeg > 0.0) ||
        options.damping < 0.0)
    {
        result.failureReason = "invalid_options";
        return result;
    }

    ProjectionParameters parameters;
    if (!prepareParameters(observedPoints,
                           cameraMatrix,
                           distortionCoefficients,
                           tvecRaw,
                           options.armorWidthMeters,
                           options.armorLightLengthMeters,
                           options.armorPitchDeg,
                           parameters))
    {
        result.failureReason = "invalid_inputs";
        return result;
    }

    if (!projectWithLens(parameters, tvecRaw, result.yawPnpDeg, result.projectedPnp))
    {
        result.failureReason = "pnp_projection_failed";
        return result;
    }
    result.errPnpMeanPx = meanCornerError(result.projectedPnp, observedPoints);
    result.costPnpPx2 = squaredCornerError(result.projectedPnp, observedPoints);

    double bestYawDeg = options.searchMinDeg;
    double bestCost = std::numeric_limits<double>::infinity();
    bool foundCoarse = false;
    const int coarseSteps = static_cast<int>(
        std::floor((options.searchMaxDeg - options.searchMinDeg) /
                   options.coarseStepDeg)) +
                           1;
    for (int step = 0; step < coarseSteps; ++step)
    {
        const double yawDeg =
            std::min(options.searchMinDeg + step * options.coarseStepDeg,
                     options.searchMaxDeg);
        const ProjectionEvaluation evaluation =
            evaluateProjection(parameters, tvecRaw, yawDeg);
        if (evaluation.valid && evaluation.costPx2 < bestCost)
        {
            bestCost = evaluation.costPx2;
            bestYawDeg = yawDeg;
            foundCoarse = true;
        }
    }
    if (!foundCoarse)
    {
        result.failureReason = "coarse_search_failed";
        return result;
    }
    result.yawCoarseDeg = bestYawDeg;

    double yawRad = degToRad(bestYawDeg);
    double currentCost = bestCost;
    int iterationsUsed = 0;
    for (int iteration = 0; iteration < options.maxGaussNewtonIterations; ++iteration)
    {
        std::array<double, 8> residual{};
        std::array<double, 8> jacobian{};
        if (!evaluateResidualAndJacobian(
                parameters, tvecRaw, radToDeg(yawRad), residual, jacobian))
            break;

        double g = 0.0;
        double h = options.damping;
        for (std::size_t i = 0; i < residual.size(); ++i)
        {
            g += jacobian[i] * residual[i];
            h += jacobian[i] * jacobian[i];
        }
        if (!std::isfinite(g) || !std::isfinite(h) || h <= 1e-15)
            break;

        double stepRad = -g / h;
        const double maxStepRad = degToRad(options.maxStepDeg);
        stepRad = std::clamp(stepRad, -maxStepRad, maxStepRad);
        if (!std::isfinite(stepRad))
            break;

        bool accepted = false;
        double acceptedStepRad = 0.0;
        ProjectionEvaluation acceptedEvaluation;
        for (int half = 0; half < 8; ++half)
        {
            const double trialStep = stepRad * std::ldexp(1.0, -half);
            const double trialYawDeg = radToDeg(yawRad + trialStep);
            if (trialYawDeg < options.searchMinDeg ||
                trialYawDeg > options.searchMaxDeg)
                continue;
            auto trial = evaluateProjection(parameters, tvecRaw, trialYawDeg);
            if (trial.valid && trial.costPx2 < currentCost)
            {
                accepted = true;
                acceptedStepRad = trialStep;
                acceptedEvaluation = trial;
                break;
            }
        }
        if (!accepted)
            break;

        yawRad += acceptedStepRad;
        currentCost = acceptedEvaluation.costPx2;
        ++iterationsUsed;
        if (std::abs(radToDeg(acceptedStepRad)) < options.convergenceDeg)
            break;
    }
    result.gaussNewtonIterations = iterationsUsed;
    result.yawOptDeg =
        std::clamp(radToDeg(yawRad), options.searchMinDeg, options.searchMaxDeg);

    if (!projectWithLens(parameters, tvecRaw, result.yawOptDeg, result.projectedOpt))
    {
        result.yawOptDeg = result.yawPnpDeg;
        result.projectedOpt = result.projectedPnp;
        result.errOptMeanPx = result.errPnpMeanPx;
        result.costOptPx2 = result.costPnpPx2;
        result.failureReason = "final_projection_failed";
        return result;
    }
    result.errOptMeanPx = meanCornerError(result.projectedOpt, observedPoints);
    result.costOptPx2 = squaredCornerError(result.projectedOpt, observedPoints);

    if (result.errOptMeanPx > result.errPnpMeanPx + options.maxErrorIncreasePx)
    {
        result.yawOptDeg = result.yawPnpDeg;
        result.projectedOpt = result.projectedPnp;
        result.errOptMeanPx = result.errPnpMeanPx;
        result.costOptPx2 = result.costPnpPx2;
        result.failureReason = "optimized_error_worse_than_pnp";
        return result;
    }

    result.ok = true;
    result.failureReason = "";
    return result;
}
