#include "angle_kalman_filter.hpp"

#include <chrono>
#include <cmath>
#include <iostream>

namespace
{
bool check(bool condition, const char* message)
{
    if (!condition)
        std::cerr << "FAIL: " << message << '\n';
    return condition;
}

double angularDistance(double a, double b)
{
    return std::abs(wrapAngleDegrees(a - b));
}
}

int main()
{
    bool ok = true;
    const double dt = 1.0 / 30.0;

    AngleKalmanFilter filter;
    AngleKalmanUpdate first = filter.update({10.0, 5.0, 2.0});
    ok &= check(first.initialized && first.accepted, "first measurement did not initialize");
    ok &= check(filter.anglesDeg() == std::array<double, 3>{10.0, 5.0, 2.0},
                "initial state does not equal first measurement");

    filter.predict(dt);
    AngleKalmanUpdate second = filter.update({12.0, 5.0, 4.0});
    ok &= check(second.accepted, "normal second measurement was rejected");
    const auto smoothed = filter.anglesDeg();
    const auto rates = filter.ratesDegPerSecond();
    ok &= check(smoothed[0] > 10.0 && smoothed[0] < 12.0,
                "yaw did not smoothly move toward measurement");
    ok &= check(smoothed[2] > 2.0 && smoothed[2] < 4.0,
                "roll did not smoothly move toward measurement");
    ok &= check(rates[0] > 0.0 && rates[2] > 0.0,
                "rates did not follow positive motion");

    AngleKalmanOptions wrapOptions;
    wrapOptions.nisGateEnabled = false;
    AngleKalmanFilter wrapped(wrapOptions);
    wrapped.update({170.0, 0.0, 170.0});
    wrapped.predict(dt);
    const AngleKalmanUpdate wrappedUpdate = wrapped.update({-175.0, 0.0, -175.0});
    ok &= check(wrappedUpdate.accepted, "wrap-crossing measurement was rejected");
    ok &= check(angularDistance(wrapped.anglesDeg()[0], -177.0) < 4.0,
                "yaw wrap crossing produced a long-way innovation");
    ok &= check(angularDistance(wrapped.anglesDeg()[2], -177.0) < 4.0,
                "roll wrap crossing produced a long-way innovation");

    AngleKalmanFilter gated;
    gated.update({0.0, 0.0, 0.0});
    for (int i = 0; i < 180; ++i)
    {
        gated.predict(dt);
        gated.update({0.0, 0.0, 0.0});
    }
    gated.predict(dt);
    const AngleKalmanUpdate outlier = gated.update({100.0, 0.0, 0.0});
    ok &= check(outlier.rejected && !outlier.accepted,
                "large NIS outlier was not rejected");
    ok &= check(outlier.nis > 7.814727903, "outlier NIS was not above chi-square threshold");
    ok &= check(std::abs(gated.anglesDeg()[0]) < 0.1,
                "rejected outlier modified the angle state");

    AngleKalmanOptions inflateOptions;
    inflateOptions.inflateMeasurementOnNis = true;
    AngleKalmanFilter inflated(inflateOptions);
    inflated.update({0.0, 0.0, 0.0});
    for (int i = 0; i < 180; ++i)
    {
        inflated.predict(dt);
        inflated.update({0.0, 0.0, 0.0});
    }
    inflated.predict(dt);
    const AngleKalmanUpdate inflatedOutlier = inflated.update({100.0, 0.0, 0.0});
    ok &= check(inflatedOutlier.accepted && !inflatedOutlier.rejected,
                "NIS inflation did not preserve outlier information");
    ok &= check(inflatedOutlier.nis > 7.814727903 &&
                    inflatedOutlier.noiseScaleUsed[0] > 1.0,
                "NIS inflation did not record an enlarged measurement variance");
    ok &= check(inflated.anglesDeg()[0] > 0.0 && inflated.anglesDeg()[0] < 100.0,
                "inflated update did not down-weight the outlier");

    AngleKalmanFilter normalWeight;
    AngleKalmanFilter lowWeight;
    normalWeight.update({0.0, 0.0, 0.0});
    lowWeight.update({0.0, 0.0, 0.0});
    normalWeight.predict(dt);
    lowWeight.predict(dt);
    normalWeight.update({1.0, 1.0, 1.0}, {1.0, 1.0, 1.0});
    lowWeight.update({1.0, 1.0, 1.0}, {100.0, 100.0, 100.0});
    ok &= check(lowWeight.anglesDeg()[0] < normalWeight.anglesDeg()[0],
                "larger measurement noise scale did not reduce correction");

    AngleKalmanFilter timing;
    timing.update({0.0, 0.0, 0.0});
    constexpr int runs = 100000;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < runs; ++i)
    {
        timing.predict(dt);
        timing.update({0.1, -0.1, 0.05});
    }
    const double elapsedMs =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
            .count();
    std::cout << "six-state predict+update: " << elapsedMs / runs << " ms/cycle\n";

    if (!ok)
        return 1;
    std::cout << "PASS: six-state angle Kalman prediction, update, wrap and NIS gate\n";
    return 0;
}
