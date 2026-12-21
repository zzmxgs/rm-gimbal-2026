#pragma once
#include <opencv2/opencv.hpp>

struct Light
{
    cv::RotatedRect rect;
    float width = 0.f;
    float length = 0.f;
    cv::Point2f top, center, bottom;
    float tilt = 0.f; // 灯条倾斜角
    int color = -1;
};

Light makelight(const cv::RotatedRect &box);

bool islight(const Light &l);

int detectcolor(const cv::Mat &bgr, const std::vector<cv::Point> &contour, const cv::RotatedRect &box);

bool containlight(const Light &a, const Light &b, const std::vector<Light> &lights);
