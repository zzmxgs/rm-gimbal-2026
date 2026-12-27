#pragma once
#include <opencv2/opencv.hpp>
#include "light.hpp"

struct Armor
{
    Light left, right;
    cv::Point2f center;
    bool large = false;
    // sp_vision_25 风格的几何量，用于过滤和去重
    float ratio = 0.f;             // 两灯中心距 / 最长灯条长度
    float side_ratio = 0.f;        // 长灯条长度 / 短灯条长度
    float rectangular_error = 0.f; // 灯条相对中心连线的垂直误差(度)
    float distance = 0.f;
    float yaw = 0.f;
    bool pnp_ok = false;
    cv::Vec3d tvec;
    // tv[0] = X 横向 向右为正
    // tv[1] = Y 纵向 向下为正（跟图像 y 一致）
    // tv[2] = Z 深度 沿光轴向前为正

    // 传给电控的目标方向误差角（度）
    // yaw_err：目标在右为正
    // pitch_err：抬头为正（图像 y 向下，所以发送前取反）
    // roll_err：右翼下沉为正；当前先保持 0
    float yaw_err = 0.f;
    float pitch_err = 0.f;
    float roll_err = 0.f;
};

bool matcharmor(const Light &a, const Light &b, Armor &armor);

// 共用同一根灯条的候选只保留一个，避免一灯多配。
void deduplicateArmors(std::vector<Armor> &armors);

bool solveArmorPnP(const Armor &a, const cv::Mat &K, const cv::Mat &D, cv::Vec3d &tvec, double &yaw);
