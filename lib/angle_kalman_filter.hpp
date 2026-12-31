#pragma once

#include <array>

// 三轴相对控制角的固定维数线性卡尔曼：
// x = [yaw, pitch, roll, yaw_rate, pitch_rate, roll_rate]
// z = [yaw, pitch, roll]
// 角度单位：度；角速度单位：度/秒；dt 单位：秒。

struct AngleKalmanOptions
{
    // 每轴角加速度过程噪声方差，单位 deg^2 / s^4。
    std::array<double, 3> accelerationVariance = {500.0, 300.0, 300.0};
    // 每轴测量噪声方差，单位 deg^2。
    std::array<double, 3> measurementVariance = {0.09, 0.09, 0.25};
    std::array<double, 3> initialAngleVariance = {1.0, 1.0, 1.0};
    std::array<double, 3> initialRateVariance = {1.0, 1.0, 1.0};
    bool nisGateEnabled = true;
    // true：NIS 超限时逐级膨胀 R 后仍吸收测量；false：硬拒绝该测量。
    bool inflateMeasurementOnNis = false;
    double maximumNisInflation = 1e8;
    // 自由度 3 的卡方分布 95% 分位数。
    double nisThreshold = 7.814727903;
    double maximumDtSeconds = 0.2;
};

struct AngleKalmanUpdate
{
    bool initialized = false;
    bool accepted = false;
    bool rejected = false;
    double nis = 0.0;
    std::array<double, 3> noiseScaleUsed = {1.0, 1.0, 1.0};
};

class AngleKalmanFilter
{
public:
    explicit AngleKalmanFilter(const AngleKalmanOptions& options = {});

    void reset();
    void predict(double dtSeconds);

    // noiseScale 是相对基础测量方差的乘数；质量越差，值越大。
    AngleKalmanUpdate update(const std::array<double, 3>& measurementDeg,
                             const std::array<double, 3>& noiseScale = {1.0, 1.0, 1.0});

    bool initialized() const { return initialized_; }
    std::array<double, 3> anglesDeg() const;
    std::array<double, 3> ratesDegPerSecond() const;
    double lastNis() const { return lastNis_; }
    const AngleKalmanOptions& options() const { return options_; }

private:
    static constexpr int kStateSize = 6;
    using Vector6 = std::array<double, kStateSize>;
    using Matrix6 = std::array<double, kStateSize * kStateSize>;

    AngleKalmanOptions options_;
    Vector6 state_{};
    Matrix6 covariance_{};
    bool initialized_ = false;
    double lastNis_ = 0.0;
};

double wrapAngleDegrees(double degrees);
