#include "light.hpp"
#include "params.h"

#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

Light makelight(const cv::RotatedRect &box)
{
    Light l;
    l.rect = box;
    l.center = box.center;

    cv::Point2f p[4];
    box.points(p);
    std::sort(p, p + 4, [](cv::Point2f a, cv::Point2f b)
              { return a.y < b.y; }); // RotatedRect 的四个角点顺序是不保证的（跟它的 angle 定义走），你不排序就不知道哪两个是上面的。排序之后，「上边」这件事由 y 坐标物理决定，跟 OpenCV 版本彻底解耦
    l.top = (p[0] + p[1]) * 0.5f;
    l.bottom = (p[2] + p[3]) * 0.5f;

    l.length = static_cast<float>(cv::norm(l.top - l.bottom));
    l.width = static_cast<float>(cv::norm(p[1] - p[0]));

    l.tilt = static_cast<float>(std::atan2(std::abs(l.top.x - l.bottom.x), std::abs(l.top.y - l.bottom.y)) * 180.0 / CV_PI);
    // 不是「中心点到顶点」，而是 top 连到 bottom 这条轴线，偏离竖直方向多少度,算出来的就是「歪了多少」
    l.angle = static_cast<float>(std::atan2(l.bottom.y - l.top.y, l.bottom.x - l.top.x));
    return l;
}

bool islight(const Light &l)
{
    if (l.length < 0.001)
    {
        return false;
    }
    if (l.rect.size.width * l.rect.size.height < kMinLightArea)
    {
        return false;
    }

    if (l.length < static_cast<float>(g_light_min_length))
    {
        return false;
    }
    if (l.fill < g_light_min_fill)
    {
        return false;
    }

    float ratio = l.width / l.length;
    if (ratio <= g_light_min_ratio / 100.f || ratio >= g_light_max_ratio / 100.f)
    {
        return false;
    }

    if (l.tilt > static_cast<float>(g_light_max_tilt))
    {
        return false;
    }
    return true;
}

int detectcolor(const cv::Mat &bgr, const std::vector<cv::Point> &contour, const cv::RotatedRect &box)
{
    const cv::Rect roi_rect = box.boundingRect() & cv::Rect(0, 0, bgr.cols, bgr.rows); // 左上角坐标(0,0)
    if (roi_rect.height < 2 || roi_rect.width < 2)
    {
        return -1;
    }

    cv::Mat mask = cv::Mat::zeros(roi_rect.size(), CV_8U);
    std::vector<std::vector<cv::Point>> shifted{contour};
    for (auto &p : shifted[0])
        p -= roi_rect.tl();

    cv::drawContours(mask, shifted, 0, cv::Scalar(255), cv::FILLED);

    cv::Scalar s = cv::mean(bgr(roi_rect), mask); // 获得颜色均值
    const float b = s[0], r = s[2];
    const float max_rb = std::max(r, b);
    const float diff_rb = std::abs(r - b);

    if (max_rb < static_cast<float>(g_color_min_brightness))
        return -1;

    const int result = s[0] < s[2] ? kRed : kBlue;
    const float diff_threshold = (result == kRed)
                                     ? static_cast<float>(g_color_max_diff)
                                     : static_cast<float>(g_color_max_diff_blue);
    if (diff_rb < diff_threshold)
        return -1;
    if (result != g_detect_color)
        return -1;
    return result;
}

bool containlight(const Light &a, const Light &b, const std::vector<Light> &lights)
{
    const std::vector<cv::Point2f> pts{a.top, a.bottom, b.top, b.bottom};
    float minX = pts.front().x;
    float maxX = pts.front().x;
    float minY = pts.front().y;
    float maxY = pts.front().y;
    for (const auto &point : pts)
    {
        minX = std::min(minX, point.x);
        maxX = std::max(maxX, point.x);
        minY = std::min(minY, point.y);
        maxY = std::max(maxY, point.y);
    }
    const cv::Rect2f box(minX, minY, maxX - minX, maxY - minY);

    for (const auto &i : lights)
    {
        if (&i == &a || &i == &b)
        {
            continue;
        }
        if (box.contains(i.center))
        {
            return true;
        }
    }
    return false;
}
