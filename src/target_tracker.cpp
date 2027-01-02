#include "target_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>

namespace {
constexpr double kMaxAssociationMeters = 0.2;
constexpr int kLostFramesBeforeReset = 10;
constexpr double kDefaultDt = 1.0 / 30.0;

AngleKalmanOptions tunedAngleOptions()
{
    AngleKalmanOptions options;
    // 新三段实拍数据 A/B 得到的平衡配置：强调抑制相对角高频抖动，
    // 测量偏差仅小幅增加。大跳变数据上硬 NIS 会长期只预测，实时路径关闭。
    options.accelerationVariance = {0.05, 0.03, 0.03};
    options.measurementVariance = {0.36, 0.36, 1.00};
    options.nisGateEnabled = false;
    return options;
}
}

TargetTracker::TargetTracker()
    : angleFilter_(tunedAngleOptions())
{
}

AimTarget TargetTracker::update(const std::vector<Armor>& armors, const cv::Size& frameSize)
{
    const long long tNow = cv::getTickCount();
    double dt = (tPrev_ == 0)
                    ? kDefaultDt
                    : static_cast<double>(tNow - tPrev_) / cv::getTickFrequency();
    tPrev_ = tNow;
    return update(armors, frameSize, dt);
}

AimTarget TargetTracker::update(const std::vector<Armor>& armors,
                                const cv::Size& frameSize,
                                double dt)
{
    if (dt <= 0.0 || dt > 0.2)
        dt = kDefaultDt;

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
            angleFilter_.predict(dt);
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
    angleFilter_.predict(dt);
    angleFilter_.update(
        {target->yaw_err, target->pitch_err, target->roll_err});
    const std::array<double, 3> filteredAngles = angleFilter_.anglesDeg();

    AimTarget result;
    result.found = true;
    result.armorIndex = targetIndex;
    result.yaw = static_cast<float>(filteredAngles[0]);
    result.pitch = static_cast<float>(filteredAngles[1]);
    // roll 已由小装甲板 PnP 计算并保存在 Armor::roll_err，但在实机确认
    // “右翼下沉为正”以及电控三轴 PID 方向前，协议仍发送 0。
    result.roll = 0.f;
    return result;
}

double TargetTracker::trackedRollDeg() const
{
    return angleFilter_.initialized() ? angleFilter_.anglesDeg()[2] : 0.0;
}

bool TargetTracker::hasAngleTrack() const
{
    return angleFilter_.initialized();
}

void TargetTracker::reset()
{
    x_.reset();
    y_.reset();
    d_.reset();
    angleFilter_.reset();
    lostCount_ = 0;
    // 保留 tPrev_，下一帧 dt 仍按实际帧间隔计算。
}
