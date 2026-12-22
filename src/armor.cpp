#include "light.hpp"
#include "armor.hpp"
#include "params.h"

#include <iostream>
#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp> // OpenCV 5 moved some geometry APIs out of imgproc
#endif
#include <algorithm>
#include <cmath>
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

    if (a.center.x < b.center.x)
    {
        armor.left = a;
        armor.right = b;
    }
    if (a.center.x > b.center.x)
    {
        armor.left = b;
        armor.right = a;
        // 数字识别：透视变换要用 left.bottom / left.top / right.top / right.bottom 四个点。左右一乱，变换出来的数字图就是水平镜像的——「2」看起来像「S」，分类器直接失效。
        // PnP 姿态：模型点的 y 是「左正右负」。左右搞反，解出来的装甲板 yaw 会差 180°，跟踪器以为目标背对着你。
    }

    armor.center = (a.center + b.center) * 0.5f;
    return true;
}

bool solveArmorPnP(const Armor &a, const cv::Mat &K, const cv::Mat &D, cv::Vec3d &tvec, double &yaw)
{
    const double w = (a.large ? 225.0 : 135.0) / 1000.0;
    const double h = 55.0 / 1000.0;

    std::vector<cv::Point3d> obj = {
        {0, w / 2, -h / 2},
        {0, w / 2, h / 2},
        {0, -w / 2, h / 2},
        {0, -w / 2, -h / 2}};

    std::vector<cv::Point2d> img = {a.left.bottom, a.left.top, a.right.top, a.right.bottom};

    cv::Mat rvec, t;
    if (!cv::solvePnP(obj, img, K, D, rvec, t, false, cv::SOLVEPNP_IPPE))
        return false;

    tvec = cv::Vec3d(t);

    cv::Mat R;
    cv::Rodrigues(rvec, R);
    cv::Mat nx = R.col(0);
    yaw = std::atan2(nx.at<double>(0), nx.at<double>(2)) * 180.0 / CV_PI;
    return true;
}
