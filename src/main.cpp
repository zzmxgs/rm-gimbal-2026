#include "params.h"
#include "light.hpp"
#include "armor.hpp"

#include <iostream>
#include <opencv2/opencv.hpp>
#include <opencv2/geometry.hpp>

int main()
{
    cv::VideoCapture cap(0);
    if (!cap.isOpened())
    {
        std::cout << "摄像头打开失败！" << std::endl;
        return -1;
    }

    cv::namedWindow("params", cv::WINDOW_AUTOSIZE);
    cv::createTrackbar("原图减去背景后的亮度差", "params", &g_bin_thres, 255);
    cv::createTrackbar("单灯条 短边/长边 下限", "params", &g_light_min_ratio, 100); // 12~60
    cv::createTrackbar("单灯条 短边/长边 上限", "params", &g_light_max_ratio, 100);
    cv::createTrackbar("小装甲板判定 最小值", "params", &g_armor_min_small, 100);
    cv::createTrackbar("小装甲板判定 最大值", "params", &g_armor_max_small, 100);
    cv::createTrackbar("大装甲板判定 最小值", "params", &g_armor_min_large, 100);
    cv::createTrackbar("大装甲板判定 最大值", "params", &g_armor_max_large, 100);
    cv::createTrackbar("两灯条长度比", "params", &g_armor_min_light_ratio, 100);
    cv::createTrackbar("颜色", "params", &g_detect_color, 1);
    cv::createTrackbar("|R -B| 下限", "params", &g_color_max_diff, 100);
    cv::createTrackbar("灯心线偏平的最大角", "params", &g_armor_max_angle, 90);
    cv::createTrackbar("灯条间平行度最大值", "params", &g_light_max_parallel_angle, 50);
    cv::createTrackbar("R/B均值下限", "params", &g_color_min_brightness, 100);
    cv::createTrackbar("tophat size", "params", &g_tophat_size, 30);

    cv::Mat img;
    cv::Mat frame;
    cv::Mat gray;
    cv::Mat top;
    cv::Mat bin_img;

    while (true)
    {
        cap.read(img);
        if (img.empty())
        {
            std::cout << "图片获取失败！" << std::endl;
            break;
        }

        // ——————————————————————————————————————— 图片处理 —————————————————————————————————————————————————//
        frame = img.clone();
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        const int k = (g_tophat_size % 2 == 0) ? g_tophat_size + 1 : g_tophat_size;
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::morphologyEx(gray, top, cv::MORPH_TOPHAT, kernel);

        cv::threshold(top, bin_img, g_bin_thres, 255, cv::THRESH_BINARY);

        // ——————————————————————————————————————— 识别部分 —————————————————————————————————————————————————//
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(bin_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        std::vector<Light> light_bars;
        light_bars.reserve(contours.size());
        for (auto &c : contours)
        {
            if (c.size() < 5)
                continue;
            Light l = makelight(cv::minAreaRect(c));
            if (!islight(l))
                continue;
            l.color = detectcolor(frame, c, l.rect);
            if (l.color == -1)
                continue;
            light_bars.push_back(l);
        }

        std::vector<Armor> armors;
        armors.reserve(light_bars.size());
        for (size_t i = 0; i < light_bars.size(); ++i)
        {
            for (size_t j = i + 1; j < light_bars.size(); ++j)
            {
                if (containlight(light_bars[i], light_bars[j], light_bars))
                    continue;
                Armor a;
                if (!matcharmor(light_bars[i], light_bars[j], a))
                    continue;
                armors.push_back(a);
            }
        }

        cv::Mat result = frame.clone();
        for (auto &l : light_bars)
        {
            cv::circle(result, l.top, 3, cv::Scalar(255, 255, 255), 2);
            cv::circle(result, l.bottom, 3, cv::Scalar(255, 255, 255), 2);
            cv::Scalar c = (l.color == kBlue) ? cv::Scalar(255, 0, 0) : cv::Scalar(0, 0, 255);
            cv::line(result, l.top, l.bottom, c, 2);
        }

        for (auto &a : armors)
        {
            cv::line(result, a.left.top, a.right.bottom, cv::Scalar(0, 255, 0), 3);
            cv::line(result, a.left.bottom, a.right.top, cv::Scalar(0, 255, 0), 3);
        }

        // ——————————————————————————————————————— 处理 —————————————————————————————————————————————————//

        cv::imshow("原图", frame);
        cv::imshow("灰度图", top);
        cv::imshow("二值化效果", bin_img);
        cv::imshow("识别效果", result);

        int key = cv::waitKey(1);
        if (key == 27) // ESC 退出
            break;
        if (key == ' ')
            cv::waitKey(0); // 空格：暂停 按任意键继续
    }

    cap.release();
    cv::destroyAllWindows();
    return 0;
}
