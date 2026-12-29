#include "light.hpp"
#include "armor.hpp"
#include "params.h"

#include <iostream>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

bool matcharmor(const Light &a, const Light &b, Armor &armor)
{

    // 选定识别颜色
    if (a.color != b.color || a.color != g_detect_color)
    {
        return false;
    }

    float len_ratio = std::min(a.length, b.length) / std::max(a.length, b.length);
    if (len_ratio < g_armor_min_light_ratio / 100.f)
    {
        return false;
    }

    float avg_len = (a.length + b.length) * 0.5f;
    float diff = static_cast<float>(cv::norm(a.center - b.center) / avg_len);

    bool islagre = false;
    bool issmall = false;
    if (diff > g_armor_min_small / 10.0f && diff < g_armor_max_small / 10.0f)
    {
        issmall = true;
    }
    if (diff > g_armor_min_large / 10.0f && diff < g_armor_max_large / 10.0f)
    {
        islagre = true;
    }
    if (issmall == false && islagre == false)
    {
        return false;
    };
    armor.large = islagre; // 灯条中心距	灯条长	归一化后 = 中心距/灯条长
    // 小装甲板: 中心距135mm / 灯条长55mm ≈ 2.45  → 落在 0.8~3.2
    // 大装甲板: 225mm / 55mm ≈ 4.09            → 落在 3.2~5.5

    float angle = static_cast<float>(std::atan2(std::abs(a.center.y - b.center.y), std::abs(a.center.x - b.center.x)) * 180.0 / CV_PI);
    if (angle > 90.0)
        angle = 180.f - angle;
    if (angle > g_armor_max_angle)
        return false;
    if (std::abs(a.tilt - b.tilt) > g_light_max_parallel_angle)
        return false;

    // 先按图像 x 坐标确定左右，后面的垂直误差和 PnP 都依赖正确的左右顺序。
    const Light *left = &a;
    const Light *right = &b;
    if (left->center.x > right->center.x)
    {
        std::swap(left, right);
    }

    // 与 sp_vision_25 传统检测一致的装甲板几何约束。
    const float max_len = std::max(left->length, right->length);
    const float min_len = std::min(left->length, right->length);
    if (max_len <= 1e-6f || min_len <= 1e-6f)
    {
        return false;
    }

    const float center_dist = static_cast<float>(cv::norm(left->center - right->center));
    const float armor_ratio = center_dist / max_len;
    if (armor_ratio < g_armor_min_ratio || armor_ratio > g_armor_max_ratio)
    {
        return false;
    }

    const float side_ratio = max_len / min_len;
    if (side_ratio > g_armor_max_side_ratio)
    {
        return false;
    }

    const float roll = std::atan2(right->center.y - left->center.y,
                                  right->center.x - left->center.x);
    const auto perpendicular_error = [roll](float light_angle)
    {
        float err = light_angle - roll - static_cast<float>(CV_PI / 2.0);
        err = std::atan2(std::sin(err), std::cos(err));
        return std::abs(err) * 180.0f / static_cast<float>(CV_PI);
    };
    const float rectangular_error =
        std::max(perpendicular_error(left->angle), perpendicular_error(right->angle));
    if (rectangular_error > g_armor_max_rectangular_error)
    {
        return false;
    }

    armor.left = *left;
    armor.right = *right;
    armor.center = (left->center + right->center) * 0.5f;
    armor.ratio = armor_ratio;
    armor.side_ratio = side_ratio;
    armor.rectangular_error = rectangular_error;
    return true;
}

void deduplicateArmors(std::vector<Armor> &armors)
{
    const size_t n = armors.size();
    std::vector<bool> removed(n, false);

    auto width = [](const Armor &a)
    {
        return static_cast<float>(cv::norm(a.left.center - a.right.center));
    };
    auto geometry_error = [](const Armor &a)
    {
        const float ideal_ratio = a.large ? 4.0f : 2.4f;
        return std::abs(a.ratio - ideal_ratio) / ideal_ratio +
               std::abs(a.side_ratio - 1.0f) +
               a.rectangular_error / g_armor_max_rectangular_error;
    };

    for (size_t i = 0; i < n; ++i)
    {
        if (removed[i])
        {
            continue;
        }
        for (size_t j = i + 1; j < n; ++j)
        {
            if (removed[j])
            {
                continue;
            }

            const int il = armors[i].left.id;
            const int ir = armors[i].right.id;
            const int jl = armors[j].left.id;
            const int jr = armors[j].right.id;
            const bool same_side = (il >= 0 && (il == jl || ir == jr));
            const bool cross_side = (il >= 0 && (il == jr || ir == jl));
            if (!same_side && !cross_side)
            {
                continue;
            }

            bool remove_i = false;
            if (same_side)
            {
                // 与 sp_vision_25 的思路相同：同侧共用灯条时保留较小的装甲板。
                const float wi = width(armors[i]);
                const float wj = width(armors[j]);
                if (wi < wj)
                    remove_i = false;
                else if (wj < wi)
                    remove_i = true;
                else
                    remove_i = geometry_error(armors[i]) > geometry_error(armors[j]);
            }
            else
            {
                // 交叉共用灯条时保留几何质量更好的候选。
                remove_i = geometry_error(armors[i]) > geometry_error(armors[j]);
            }

            if (remove_i)
            {
                removed[i] = true;
                break;
            }
            removed[j] = true;
        }
    }

    std::vector<Armor> kept;
    kept.reserve(n);
    for (size_t i = 0; i < n; ++i)
    {
        if (!removed[i])
        {
            kept.push_back(armors[i]);
        }
    }
    armors.swap(kept);
}

bool applySmallArmorPoseSolution(Armor& armor, int solutionIndex)
{
    armor.pnp.selectedIndex = solutionIndex;
    const SmallArmorPoseSolution* solution = armor.pnp.activeSolution();
    if (solution == nullptr || !solution->valid)
    {
        armor.pnp_ok = false;
        return false;
    }

    armor.tvec = solution->tvec;
    armor.yaw = static_cast<float>(solution->armorNormalYawDeg);

    armor.gimbal_error = mapSmallArmorPoseToGimbalError(
        *solution, armor.left.center, armor.right.center);
    if (!armor.gimbal_error.valid)
    {
        armor.pnp_ok = false;
        return false;
    }

    armor.pnp_ok = true;
    armor.yaw_err = static_cast<float>(armor.gimbal_error.yawDeg);
    armor.pitch_err = static_cast<float>(armor.gimbal_error.pitchDeg);
    armor.roll_err = static_cast<float>(armor.gimbal_error.rollDeg);

    cv::Vec3d correctedTvec = armor.tvec;
    correctedTvec[2] -= static_cast<double>(g_camera_front_len) / 100.0;
    armor.distance = static_cast<float>(cv::norm(correctedTvec));
    return true;
}
