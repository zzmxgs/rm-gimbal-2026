#pragma once

// 只读常量
constexpr int kRed = 0;
constexpr int kBlue = 1;
constexpr float kMinLightArea = 8.f;

// 选定识别颜色
extern int g_detect_color;

// 全局参数
extern int g_light_min_ratio;          // 灯条 短边/长边 下限，÷100
extern int g_light_max_ratio;          // 灯条 短边/长边 上限，÷100
extern int g_light_max_tilt;           // 灯条偏离竖直的最大角度(度)
extern int g_light_max_parallel_angle; // 灯条间平行度最大值
extern int g_light_min_length;         // 灯条最小长度(像素)
extern float g_light_min_fill;         // 灯条最小填充率，排除点状/非实心噪点

// 颜色参数
extern int g_color_min_brightness; // R 或 B 的均值下限
extern int g_color_max_diff;       // 红色 R-B 差值下限，排除红色门框反光
extern int g_color_max_diff_blue;  // 蓝色 B-R 差值下限；蓝灯条通常比红灯条低饱和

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
extern int g_bin_thres;        // 灰度 Top-Hat 二值化阈值，当前 25
extern int g_tophat_size;      // 全局，建议范围 15-35，奇数
extern bool g_use_tophat;      // 灰度 Top-Hat 开关
extern int g_gray_threshold;   // 关掉 Top-Hat 时使用的灰度直接阈值
extern bool g_use_color_tophat;    // 默认 true：用当前颜色通道差做 Top-Hat
extern int g_color_tophat_threshold; // 颜色差 Top-Hat 阈值，当前视频取 30
extern int g_camera_front_len; // 镜头前端到光心的距离
