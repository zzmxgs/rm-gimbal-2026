#pragma once
#include <opencv2/opencv.hpp>

struct Light
{
    cv::RotatedRect rect;
    float width = 0.f;
    float length = 0.f;
    cv::Point2f top, center, bottom;
    float tilt = 0.f; // 灯条倾斜角
    float angle = 0.f; // top->bottom 方向角(弧度)，参考 sp_vision_25
    float fill = 1.f;  // 轮廓面积 / 旋转矩形面积，用于排除非实心矩形噪点
    int id = -1;       // 灯条编号，用于共用灯条去重
    int color = -1;
};

Light makelight(const cv::RotatedRect &box);

bool islight(const Light &l);

//只返回选中的颜色，其他颜色返回 -1
int detectcolor(const cv::Mat &bgr, const std::vector<cv::Point> &contour, const cv::RotatedRect &box);

bool containlight(const Light &a, const Light &b, const std::vector<Light> &lights);
