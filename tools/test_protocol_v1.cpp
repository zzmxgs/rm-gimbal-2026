#include "protocol.hpp"

#include <cstdint>
#include <iostream>
#include <limits>
#include <vector>

namespace
{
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

    const std::vector<std::uint8_t> golden = {
        0xAA, 0x55, 0x01, 0x00, 0x64, 0xFF,
        0x9C, 0x00, 0x00, 0x02, 0x3E, 0x0D};
    ok &= check(buildEulerFrame(1, 100, -100, 0) == golden,
                "golden +1.00/-1.00 degree frame changed");

    const std::vector<std::uint8_t> lost = {
        0xAA, 0x55, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x6C, 0x7E, 0x0D};
    ok &= check(buildEulerFrame(0, 0, 0, 0) == lost,
                "target_ok=0 safety frame changed");

    ok &= check(quantizeAngleCentiDegrees(1.0, 18000) == 100,
                "positive degree scaling is wrong");
    ok &= check(quantizeAngleCentiDegrees(-1.0, 18000) == -100,
                "negative degree scaling is wrong");
    ok &= check(quantizeAngleCentiDegrees(1.006, 18000) == 101,
                "centi-degree value is not rounded");
    ok &= check(quantizeAngleCentiDegrees(180.0, 18000) == 18000,
                "yaw/roll upper limit is wrong");
    ok &= check(quantizeAngleCentiDegrees(-180.0, 18000) == -18000,
                "yaw/roll lower limit is wrong");
    ok &= check(quantizeAngleCentiDegrees(90.0, 9000) == 9000,
                "pitch upper limit is wrong");
    ok &= check(quantizeAngleCentiDegrees(200.0, 18000) == 18000,
                "positive overflow is not clamped");
    ok &= check(quantizeAngleCentiDegrees(-200.0, 18000) == -18000,
                "negative overflow is not clamped");
    ok &= check(quantizeAngleCentiDegrees(
                    std::numeric_limits<double>::quiet_NaN(), 18000) == 0,
                "NaN is not converted to a safe zero angle");

    if (!ok)
        return 1;

    std::cout << "PASS: vision-to-gimbal protocol v1.0\n";
    return 0;
}
