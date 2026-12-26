#include "aim_link.hpp"

#include "color_receiver.hpp"
#include "protocol.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

AimLink::~AimLink()
{
    running_.store(false);
    if (senderThread_.joinable())
    {
        senderThread_.join();
    }
    if (colorThread_.joinable())
    {
        colorThread_.join();
    }
}

bool AimLink::open(const std::string& port, int baud)
{
    if (running_.load())
    {
        return false;
    }

    if (!serial_.open(port, baud))
    {
        return false;
    }

    running_.store(true);
    senderThread_ = std::thread(&AimLink::senderLoop, this);
    colorThread_ = std::thread(&AimLink::colorLoop, this);
    return true;
}

int AimLink::requestedColor() const
{
    return requestedColor_.load();
}

void AimLink::publishTarget(bool found, float yawDeg, float pitchDeg, float rollDeg)
{
    if (!found)
    {
        yaw_.store(0);
        pitch_.store(0);
        roll_.store(0);
        targetFound_.store(false);
    }
    else
    {
        // 协议范围：yaw/roll ±180°，pitch ±90°，单位 0.01°。
        yaw_.store(scaleClamp(yawDeg, 18000));
        pitch_.store(scaleClamp(pitchDeg, 9000));
        roll_.store(scaleClamp(rollDeg, 18000));
        targetFound_.store(true);
    }
    stampMs_.store(nowMs());
}

void AimLink::senderLoop()
{
    using namespace std::chrono;
    auto next = steady_clock::now();
    bool warned = false;

    while (running_.load())
    {
        next += milliseconds(20);

        const long long now = nowMs();
        const long long stamp = stampMs_.load();
        const bool fresh = (stamp > 0) && ((now - stamp) <= 100);

        // 超过 100ms 视觉没更新：主动发 target_ok=0，避免一直发旧目标。
        const bool ok = fresh && targetFound_.load();
        const std::int16_t yaw = ok ? yaw_.load() : 0;
        const std::int16_t pitch = ok ? pitch_.load() : 0;
        const std::int16_t roll = ok ? roll_.load() : 0;

        if (!serial_.write(buildEulerFrame(ok ? 1u : 0u, yaw, pitch, roll)))
        {
            if (!warned)
            {
                std::cerr << "串口发送失败" << std::endl;
                warned = true;
            }
        }

        std::this_thread::sleep_until(next);
    }
}

void AimLink::colorLoop()
{
    colorReceiverLoop(serial_, requestedColor_, running_);
}

long long AimLink::nowMs()
{
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

std::int16_t AimLink::scaleClamp(float angleDeg, int limit)
{
    long value = std::lround(static_cast<double>(angleDeg) * 100.0);
    value = std::clamp<long>(value, -static_cast<long>(limit), static_cast<long>(limit));
    return static_cast<std::int16_t>(value);
}
