#include "angle_kalman_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr int kN = 6;
constexpr double kPi = 3.14159265358979323846;

using Vector6 = std::array<double, kN>;
using Matrix6 = std::array<double, kN * kN>;
using Matrix3 = std::array<double, 9>;

int idx(int row, int col)
{
    return row * kN + col;
}

double degToRad(double degrees)
{
    return degrees * kPi / 180.0;
}

Vector6 multiply(const Matrix6& matrix, const Vector6& vector)
{
    Vector6 result{};
    for (int row = 0; row < kN; ++row)
    {
        for (int col = 0; col < kN; ++col)
            result[row] += matrix[idx(row, col)] * vector[col];
    }
    return result;
}

Matrix6 multiply(const Matrix6& lhs, const Matrix6& rhs)
{
    Matrix6 result{};
    for (int row = 0; row < kN; ++row)
    {
        for (int k = 0; k < kN; ++k)
        {
            const double value = lhs[idx(row, k)];
            for (int col = 0; col < kN; ++col)
                result[idx(row, col)] += value * rhs[idx(k, col)];
        }
    }
    return result;
}

Matrix6 transpose(const Matrix6& matrix)
{
    Matrix6 result{};
    for (int row = 0; row < kN; ++row)
    {
        for (int col = 0; col < kN; ++col)
            result[idx(col, row)] = matrix[idx(row, col)];
    }
    return result;
}

bool invert3x3(const Matrix3& input, Matrix3& inverse)
{
    double augmented[3][6]{};
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
            augmented[row][col] = input[row * 3 + col];
        augmented[row][row + 3] = 1.0;
    }

    for (int pivotColumn = 0; pivotColumn < 3; ++pivotColumn)
    {
        int pivotRow = pivotColumn;
        double pivotMagnitude = std::abs(augmented[pivotRow][pivotColumn]);
        for (int row = pivotColumn + 1; row < 3; ++row)
        {
            const double magnitude = std::abs(augmented[row][pivotColumn]);
            if (magnitude > pivotMagnitude)
            {
                pivotMagnitude = magnitude;
                pivotRow = row;
            }
        }
        if (!std::isfinite(pivotMagnitude) || pivotMagnitude < 1e-12)
            return false;
        if (pivotRow != pivotColumn)
        {
            for (int col = 0; col < 6; ++col)
                std::swap(augmented[pivotRow][col], augmented[pivotColumn][col]);
        }

        const double pivot = augmented[pivotColumn][pivotColumn];
        for (int col = 0; col < 6; ++col)
            augmented[pivotColumn][col] /= pivot;

        for (int row = 0; row < 3; ++row)
        {
            if (row == pivotColumn)
                continue;
            const double factor = augmented[row][pivotColumn];
            for (int col = 0; col < 6; ++col)
                augmented[row][col] -= factor * augmented[pivotColumn][col];
        }
    }

    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            inverse[row * 3 + col] = augmented[row][col + 3];
            if (!std::isfinite(inverse[row * 3 + col]))
                return false;
        }
    }
    return true;
}

bool finiteMeasurement(const std::array<double, 3>& measurement)
{
    return std::isfinite(measurement[0]) && std::isfinite(measurement[1]) &&
           std::isfinite(measurement[2]);
}

double sanitizeScale(double scale)
{
    if (!std::isfinite(scale))
        return 1e6;
    return std::max(scale, 1e-6);
}
}

double wrapAngleDegrees(double degrees)
{
    return std::atan2(std::sin(degToRad(degrees)), std::cos(degToRad(degrees))) *
           180.0 / kPi;
}

AngleKalmanFilter::AngleKalmanFilter(const AngleKalmanOptions& options)
    : options_(options)
{
    reset();
}

void AngleKalmanFilter::reset()
{
    state_.fill(0.0);
    covariance_.fill(0.0);
    initialized_ = false;
    lastNis_ = 0.0;
}

void AngleKalmanFilter::predict(double dtSeconds)
{
    if (!initialized_)
        return;
    if (!std::isfinite(dtSeconds) || dtSeconds <= 0.0)
        return;
    dtSeconds = std::min(dtSeconds, options_.maximumDtSeconds);

    Matrix6 transition{};
    for (int i = 0; i < kN; ++i)
        transition[idx(i, i)] = 1.0;
    transition[idx(0, 3)] = dtSeconds;
    transition[idx(1, 4)] = dtSeconds;
    transition[idx(2, 5)] = dtSeconds;

    state_ = multiply(transition, state_);
    state_[0] = wrapAngleDegrees(state_[0]);
    state_[2] = wrapAngleDegrees(state_[2]);

    const Matrix6 predicted =
        multiply(multiply(transition, covariance_), transpose(transition));
    covariance_ = predicted;

    const double dt2 = dtSeconds * dtSeconds;
    const double dt3 = dt2 * dtSeconds;
    const double dt4 = dt2 * dt2;
    for (int axis = 0; axis < 3; ++axis)
    {
        const int angleIndex = axis;
        const int rateIndex = axis + 3;
        const double variance =
            std::max(0.0, options_.accelerationVariance[static_cast<std::size_t>(axis)]);
        covariance_[idx(angleIndex, angleIndex)] += variance * dt4 * 0.25;
        covariance_[idx(angleIndex, rateIndex)] += variance * dt3 * 0.5;
        covariance_[idx(rateIndex, angleIndex)] += variance * dt3 * 0.5;
        covariance_[idx(rateIndex, rateIndex)] += variance * dt2;
    }
}

AngleKalmanUpdate AngleKalmanFilter::update(
    const std::array<double, 3>& measurementDeg,
    const std::array<double, 3>& noiseScale)
{
    AngleKalmanUpdate result;
    result.initialized = initialized_;
    if (!finiteMeasurement(measurementDeg))
    {
        result.rejected = true;
        return result;
    }

    if (!initialized_)
    {
        state_.fill(0.0);
        state_[0] = wrapAngleDegrees(measurementDeg[0]);
        state_[1] = measurementDeg[1];
        state_[2] = wrapAngleDegrees(measurementDeg[2]);
        covariance_.fill(0.0);
        for (int axis = 0; axis < 3; ++axis)
        {
            covariance_[idx(axis, axis)] =
                std::max(1e-6, options_.initialAngleVariance[static_cast<std::size_t>(axis)]);
            covariance_[idx(axis + 3, axis + 3)] =
                std::max(0.0, options_.initialRateVariance[static_cast<std::size_t>(axis)]);
        }
        initialized_ = true;
        lastNis_ = 0.0;
        result.initialized = true;
        result.accepted = true;
        return result;
    }

    std::array<double, 3> innovation = {
        measurementDeg[0] - state_[0],
        measurementDeg[1] - state_[1],
        measurementDeg[2] - state_[2]};
    innovation[0] = wrapAngleDegrees(innovation[0]);
    innovation[2] = wrapAngleDegrees(innovation[2]);

    std::array<double, 3> measurementVariances{};
    for (int axis = 0; axis < 3; ++axis)
    {
        measurementVariances[static_cast<std::size_t>(axis)] =
            std::max(1e-9,
                     options_.measurementVariance[static_cast<std::size_t>(axis)] *
                         sanitizeScale(noiseScale[static_cast<std::size_t>(axis)]));
    }
    result.noiseScaleUsed = noiseScale;

    const auto buildInverseInnovationCovariance =
        [&](double inflation, Matrix3& inverse, double& nis) -> bool
    {
        Matrix3 innovationCovariance{};
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
                innovationCovariance[row * 3 + col] = covariance_[idx(row, col)];
            innovationCovariance[row * 3 + row] +=
                measurementVariances[static_cast<std::size_t>(row)] * inflation;
        }
        if (!invert3x3(innovationCovariance, inverse))
            return false;
        nis = 0.0;
        for (int row = 0; row < 3; ++row)
        {
            for (int col = 0; col < 3; ++col)
                nis += innovation[row] * inverse[row * 3 + col] * innovation[col];
        }
        return std::isfinite(nis);
    };

    Matrix3 inverseInnovationCovariance{};
    double nis = 0.0;
    double inflation = 1.0;
    if (!buildInverseInnovationCovariance(inflation, inverseInnovationCovariance, nis))
    {
        result.rejected = true;
        return result;
    }
    const double originalNis = nis;
    if (options_.nisGateEnabled && nis > options_.nisThreshold)
    {
        if (!options_.inflateMeasurementOnNis)
        {
            lastNis_ = nis;
            result.nis = nis;
            result.rejected = true;
            return result;
        }

        double low = 1.0;
        double high = std::max(1.0, options_.maximumNisInflation);
        Matrix3 highInverse{};
        double highNis = 0.0;
        if (!buildInverseInnovationCovariance(high, highInverse, highNis) ||
            highNis > options_.nisThreshold)
        {
            lastNis_ = nis;
            result.nis = nis;
            result.rejected = true;
            return result;
        }
        for (int iteration = 0; iteration < 24; ++iteration)
        {
            const double middle = 0.5 * (low + high);
            Matrix3 middleInverse{};
            double middleNis = 0.0;
            if (buildInverseInnovationCovariance(middle, middleInverse, middleNis) &&
                middleNis <= options_.nisThreshold)
            {
                high = middle;
                highInverse = middleInverse;
                highNis = middleNis;
            }
            else
            {
                low = middle;
            }
        }
        inflation = high;
        inverseInnovationCovariance = highInverse;
        nis = highNis;
        for (double& scale : result.noiseScaleUsed)
            scale *= inflation;
    }
    lastNis_ = originalNis;
    result.nis = originalNis;

    // K = P H^T S^-1；H 只选出前三个角度状态。
    double gain[kN][3]{};
    for (int row = 0; row < kN; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            for (int k = 0; k < 3; ++k)
                gain[row][col] += covariance_[idx(row, k)] * inverseInnovationCovariance[k * 3 + col];
        }
    }

    for (int row = 0; row < kN; ++row)
    {
        for (int col = 0; col < 3; ++col)
            state_[row] += gain[row][col] * innovation[col];
    }
    state_[0] = wrapAngleDegrees(state_[0]);
    state_[2] = wrapAngleDegrees(state_[2]);

    // Joseph 形式：P = (I-KH)P(I-KH)^T + K R K^T。
    Matrix6 identityMinusKH{};
    for (int row = 0; row < kN; ++row)
    {
        for (int col = 0; col < kN; ++col)
        {
            identityMinusKH[idx(row, col)] = (row == col ? 1.0 : 0.0);
            if (col < 3)
                identityMinusKH[idx(row, col)] -= gain[row][col];
        }
    }
    Matrix6 posterior = multiply(
        multiply(identityMinusKH, covariance_), transpose(identityMinusKH));
    for (int row = 0; row < kN; ++row)
    {
        for (int col = 0; col < kN; ++col)
        {
            for (int k = 0; k < 3; ++k)
            {
                const double measurementVariance =
                    measurementVariances[static_cast<std::size_t>(k)] * inflation;
                posterior[idx(row, col)] +=
                    gain[row][k] * measurementVariance * gain[col][k];
            }
        }
    }
    covariance_ = posterior;

    result.accepted = true;
    return result;
}

std::array<double, 3> AngleKalmanFilter::anglesDeg() const
{
    return {state_[0], state_[1], state_[2]};
}

std::array<double, 3> AngleKalmanFilter::ratesDegPerSecond() const
{
    return {state_[3], state_[4], state_[5]};
}
