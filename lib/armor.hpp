#pragma once
#include <opencv2/opencv.hpp>
#include "light.hpp"

struct Armor
{
    Light left, right;
    cv::Point2f center;
    bool large = false;
    float distance = 0.f;
    float yaw = 0.f;
    bool pnp_ok = false;
    cv::Vec3d tvec;
    // tv[0] = X 横向 向右为正
    // tv[1] = Y 纵向 向下为正（跟图像 y 一致）
    // tv[2] = Z 深度 沿光轴向前为正
};

bool matcharmor(const Light &a, const Light &b, Armor &armor);

bool solveArmorPnP(const Armor &a, const cv::Mat &K, const cv::Mat &D, cv::Vec3d &tvec, double &yaw);
