#include "params.h"

// 选定识别颜色
int g_detect_color = kBlue; // kRed kBlue

// 灯条相关参数
int g_light_min_ratio = 5;           // 灯条 短边/长边 下限，÷100
int g_light_max_ratio = 65;          // 短边/长边上限；约1.54:1以上算长条，1:1红点仍淘汰
int g_light_max_tilt = 50;           // 灯条偏离竖直的最大角度(度)
int g_light_max_parallel_angle = 10; // 灯条间平行度最大值
int g_light_min_length = 5;          // 灯条最小长度(像素)，照顾2m小目标
float g_light_min_fill = 0.55f;      // 轮廓/旋转矩形面积比下限，排除细线/空心反光

// 颜色相关参数
int g_color_min_brightness = 100; // R 或 B 的均值下限
int g_color_max_diff = 100;       // 红色 R-B 下限，排除红色门框/门把
int g_color_max_diff_blue = 80;   // 蓝色 B-R 下限；蓝色灯条实测比红色低饱和

// 装甲板相关参数
int g_armor_min_light_ratio = 60; // 两灯条长度比(短/长)下限，÷100
int g_armor_min_small = 8;        // 小装甲 中心距/灯条长 下限，÷10
int g_armor_max_small = 32;       // 小装甲 上限，÷10
int g_armor_min_large = 32;       // 大装甲 下限，÷10
int g_armor_max_large = 55;       // 大装甲 上限，÷10
int g_armor_max_angle = 35;       // 两灯条中心连线偏离水平的最大角度(度)

// 参考 sp_vision_25 的装甲板几何约束
float g_armor_min_ratio = 1.0f;
float g_armor_max_ratio = 5.0f;
float g_armor_max_side_ratio = 1.5f;
float g_armor_max_rectangular_error = 25.0f;

// 相机图像处理相关
int g_bin_thres = 25;         // 灰度 Top-Hat 二值化阈值
int g_tophat_size = 23;       // 全局，建议范围 15-35，奇数
bool g_use_tophat = true;     // 灰度 Top-Hat 开关
int g_gray_threshold = 105;   // 直接灰度阈值备用；手机视频扫描值
bool g_use_color_tophat = true;   // 默认使用颜色差 Top-Hat
int g_color_tophat_threshold = 40; // 颜色差 Top-Hat 阈值；抬高以压制蓝色杂物边缘
int g_camera_front_len = 0;   // 镜头前端到光心的距离
