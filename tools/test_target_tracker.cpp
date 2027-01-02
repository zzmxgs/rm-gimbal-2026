#include "target_tracker.hpp"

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

double angularDistanceDeg(double a, double b)
{
    const double delta = a - b;
    return std::abs(std::atan2(std::sin(delta * CV_PI / 180.0),
                               std::cos(delta * CV_PI / 180.0)) *
                    180.0 / CV_PI);
}

Armor makeArmor(double x, double yawDeg, double pitchDeg, double rollDeg)
{
    Armor armor;
    armor.pnp_ok = true;
    armor.center = {320.0f, 240.0f};
    armor.tvec = {x, 0.0, 1.5};
    armor.distance = 1.5f;
    armor.yaw = 0.0f;
    armor.yaw_err = static_cast<float>(yawDeg);
    armor.pitch_err = static_cast<float>(pitchDeg);
    armor.roll_err = static_cast<float>(rollDeg);
    return armor;
}
}

int main()
{
    bool ok = true;
    const cv::Size frameSize(640, 480);
    const double dt = 1.0 / 30.0;

    TargetTracker tracker;
    AimTarget first = tracker.update({makeArmor(0.0, 10.0, 5.0, 2.0)}, frameSize, dt);
    ok &= check(first.found && tracker.hasAngleTrack(),
                "first observation did not initialize angle track");
    ok &= check(std::abs(first.yaw - 10.0f) < 1e-4f,
                "initial yaw is not the raw protocol angle");
    ok &= check(std::abs(tracker.trackedRollDeg() - 2.0) < 1e-4,
                "initial roll tracking value is wrong");
    ok &= check(first.roll == 0.0f,
                "roll must remain disabled in the v1.0 command");

    AimTarget smoothed = tracker.update({makeArmor(0.0, 12.0, 5.0, 4.0)}, frameSize, dt);
    ok &= check(smoothed.yaw > 10.0f && smoothed.yaw < 12.0f,
                "yaw tracker did not smooth the new measurement");
    ok &= check(tracker.trackedRollDeg() > 2.0 && tracker.trackedRollDeg() < 4.0,
                "roll tracker did not smooth the new measurement");
    ok &= check(smoothed.roll == 0.0f,
                "filtered roll leaked into protocol output");

    AimTarget lost = tracker.update({}, frameSize, dt);
    ok &= check(!lost.found && lost.armorIndex == -1,
                "missing target was not reported invalid immediately");
    ok &= check(tracker.hasAngleTrack(),
                "short occlusion discarded angle prediction state too early");

    for (int i = 0; i < 10; ++i)
        tracker.update({}, frameSize, dt);
    ok &= check(!tracker.hasAngleTrack(),
                "prolonged loss did not reset angle trackers");

    TargetTracker wrapped;
    wrapped.update({makeArmor(0.0, 0.0, 0.0, 170.0)}, frameSize, dt);
    wrapped.update({makeArmor(0.0, 0.0, 0.0, -175.0)}, frameSize, dt);
    ok &= check(angularDistanceDeg(wrapped.trackedRollDeg(), 180.0) < 5.0,
                "roll tracking crossed the 180 degree boundary incorrectly");

    if (!ok)
        return 1;

    std::cout << "PASS: target association, angle tracking and roll wrap\n";
    return 0;
}
