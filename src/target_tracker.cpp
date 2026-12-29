#include "target_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>

namespace {
constexpr double kMaxAssociationMeters = 0.2;
constexpr int kLostFramesBeforeReset = 10;
constexpr double kDefaultDt = 1.0 / 30.0;
}

AimTarget TargetTracker::update(const std::vector<Armor>& armors, const cv::Size& frameSize)
{
    const long long tNow = cv::getTickCount();
    double dt = (tPrev_ == 0)
                    ? kDefaultDt
                    : static_cast<double>(tNow - tPrev_) / cv::getTickFrequency();
    if (dt <= 0.0 || dt > 0.2)
    {
        dt = kDefaultDt;
    }
    tPrev_ = tNow;

    const bool tracking = x_.inited && y_.inited && d_.inited;
    const double predX = tracking ? (x_.p + x_.v * dt) : 0.0;
    const double predY = tracking ? (y_.p + y_.v * dt) : 0.0;
    const double predD = tracking ? (d_.p + d_.v * dt) : 0.0;
    const float cx = frameSize.width * 0.5f;
    const float cy = frameSize.height * 0.5f;

    const Armor* target = nullptr;
    int targetIndex = -1;
    double bestScore = 1e18;

    for (std::size_t index = 0; index < armors.size(); ++index)
    {
        const auto& a = armors[index];
        if (!a.pnp_ok || std::abs(a.yaw) > 60.0)
        {
            continue;
        }

        double score = 0.0;
        if (tracking)
        {
            const double dx = a.tvec[0] - predX;
            const double dy = a.tvec[1] - predY;
            const double dd = a.distance - predD;
            const double maxDiff = std::max({std::abs(dx), std::abs(dy), std::abs(dd)});
            if (maxDiff > kMaxAssociationMeters)
            {
                continue;
            }
            score = dx * dx + dy * dy + dd * dd;
        }
        else
        {
            const float ex = a.center.x - cx;
            const float ey = a.center.y - cy;
            score = ex * ex + ey * ey;
        }

        if (score < bestScore)
        {
            bestScore = score;
            target = &a;
            targetIndex = static_cast<int>(index);
        }
    }

    if (!target)
    {
        // 没有测量时不更新位置；保持预测，但立即让上层发 target_ok=0。
        if (tracking)
        {
            x_.predict(dt);
            y_.predict(dt);
            d_.predict(dt);
            ++lostCount_;
            if (lostCount_ > kLostFramesBeforeReset)
            {
                reset();
            }
        }
        return AimTarget{};
    }

    lostCount_ = 0;
    // Tracker1D::update 内部会先做一次 predict，这里不要再手动 predict。
    x_.update(target->tvec[0], dt);
    y_.update(target->tvec[1], dt);
    d_.update(target->distance, dt);

    AimTarget result;
    result.found = true;
    result.armorIndex = targetIndex;
    result.yaw = target->yaw_err;
    result.pitch = target->pitch_err;
    // roll 已由小装甲板 PnP 计算并保存在 Armor::roll_err，但在实机确认
    // “右翼下沉为正”以及电控三轴 PID 方向前，协议仍发送 0。
    result.roll = 0.f;
    return result;
}

void TargetTracker::reset()
{
    x_.reset();
    y_.reset();
    d_.reset();
    lostCount_ = 0;
    // 保留 tPrev_，下一帧 dt 仍按实际帧间隔计算。
}
