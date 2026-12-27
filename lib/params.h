#pragma once

// 只读常量
constexpr int kRed = 0;
constexpr int kBlue = 1;
constexpr float kMinLightArea = 20.f;

// 选定识别颜色
extern int g_detect_color;

// 全局参数
extern int g_light_min_ratio;          // 灯条 短边/长边 下限，÷100
extern int g_light_max_ratio;          // 灯条 短边/长边 上限，÷100
extern int g_light_max_tilt;           // 灯条偏离竖直的最大角度(度)
extern int g_light_max_parallel_angle; // 灯条间平行度最大值

// 颜色参数
extern int g_color_min_brightness; // R 或 B 的均值下限
extern int g_color_max_diff;       //|R -B| 下限，排除中性色

// 装甲板参数
extern int g_armor_min_light_ratio; // 两灯条长度比(短/长)下限，÷100
extern int g_armor_min_small;       // 小装甲 中心距/灯条长 下限，÷10
extern int g_armor_max_small;       // 小装甲 上限，÷10
extern int g_armor_min_large;       // 大装甲 下限，÷10
extern int g_armor_max_large;       // 大装甲 上限，÷10
extern int g_armor_max_angle;       // 两灯条中心连线偏离水平的最大角度(度)

// 参考 sp_vision_25 的装甲板几何约束
extern float g_armor_min_ratio;            // 两灯中心距 / 最长灯长 的下限
extern float g_armor_max_ratio;            // 两灯中心距 / 最长灯长 的上限
extern float g_armor_max_side_ratio;       // 长灯长 / 短灯长 的上限
extern float g_armor_max_rectangular_error; // 灯条与中心连线垂直度的最大误差(度)

// 相机图像处理相关
extern int g_bin_thres;        // Top-Hat 二值化阈值，当前默认 25
extern int g_tophat_size;      // 全局，建议范围 15-35，奇数
extern bool g_use_tophat;      // 默认 true：先用 Top-Hat 抑制大面积背景
extern int g_gray_threshold;   // 关掉 Top-Hat 时使用的灰度直接阈值
extern int g_camera_front_len; // 镜头前端到光心的距离
