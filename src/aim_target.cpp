#include "aim_target.hpp"

#include <cmath>

AimTarget selectAimTarget(const std::vector<Armor>& armors, const cv::Size& frameSize)
{
    AimTarget best;
    float bestDist = 1e9f;
    const float cx = frameSize.width * 0.5f;
    const float cy = frameSize.height * 0.5f;

    for (const auto& a : armors)
    {
        if (!a.pnp_ok)
        {
            continue;
        }

        const float dx = a.center.x - cx;
        const float dy = a.center.y - cy;
        const float dist = std::sqrt(dx * dx + dy * dy);

        if (dist < bestDist)
        {
            bestDist = dist;
            best.found = true;
            best.yaw = a.yaw_err;
            best.pitch = a.pitch_err;
            best.roll = a.roll_err;
        }
    }

    return best;
}
