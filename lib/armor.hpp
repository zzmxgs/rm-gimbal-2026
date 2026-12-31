#pragma once
#include <opencv2/opencv.hpp>
#include "light.hpp"
#include "small_armor_pnp.hpp"
#include "gimbal_error_mapper.hpp"
#include "yaw_opt.hpp"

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
    // 小装甲板 IPPE 的完整结果：最多两组解、各自 R/tvec/重投影误差/三轴误差。
    // selectedIndex 由 SmallArmorPoseSelector 在选定跟踪目标后写入。
    SmallArmorPnPResult pnp;
    // 由独立映射模块生成的协议 v1.0 相对控制误差及 roll 交叉检查。
    GimbalErrorObservation gimbal_error;
    // 第一版只记录法向 yaw 的质量精修结果，不覆盖上面的 PnP 与控制误差字段。
    YawOptimizeResult yaw_opt;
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

// 将 PnP 结果中的某一组解写入 Armor 的旧字段，供选目标、画图和后续通信读取。
// 当前不会因此把非零 roll 送入电控；电控 roll 的启用由跟踪/通信层单独控制。
bool applySmallArmorPoseSolution(Armor& armor, int solutionIndex);
