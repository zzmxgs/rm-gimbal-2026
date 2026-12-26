#include "params.h"
#include "light.hpp"
#include "armor.hpp"
#include "aim_link.hpp"
#include "aim_target.hpp"

#include <cmath>
#include <iostream>
#include <string>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

int main()
{
    const std::string pipeline =
        "libcamerasrc ! video/x-raw,width=640,height=480,framerate=30/1 ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=2 sync=false";

    cv::VideoCapture cap(pipeline, cv::CAP_GSTREAMER);
    if (!cap.isOpened())
    {
        std::cout << "摄像头打开失败！" << std::endl;
        return -1;
    }

    // 标定参数只加载一次。
    cv::Mat K, D;
    {
        cv::FileStorage fs("/home/gimbal/rm-gimbal-2026/camera.yml",
                           cv::FileStorage::READ);
        if (!fs.isOpened())
        {
            std::cerr << "无法打开 camera.yml" << std::endl;
            return -1;
        }
        fs["camera_matrix"] >> K;
        fs["distortion_coefficients"] >> D;
        fs.release();
    }

    // 串口、50Hz 发送、CRC、颜色接收都在 AimLink 内部。
    AimLink link;
    if (!link.open("/dev/serial0", 115200))
    {
        std::cerr << "串口打开失败: /dev/serial0" << std::endl;
        return -1;
    }

    cv::Mat img;
    cv::Mat frame;
    cv::Mat gray;
    cv::Mat top;
    cv::Mat bin_img;

    cv::namedWindow("result", cv::WINDOW_NORMAL);
    cv::resizeWindow("result", 640, 480);

    int frameid = 0;
    while (true)
    {
        cap.read(img);
        if (img.empty())
        {
            std::cout << "图片获取失败！" << std::endl;
            break;
        }

        // 电控发来 0/1：0 红，1 蓝。
        const int requestedColor = link.requestedColor();
        if (requestedColor == kRed || requestedColor == kBlue)
        {
            g_detect_color = requestedColor;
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

        for (auto &a : armors)
        {
            cv::line(result, a.left.top, a.right.bottom, cv::Scalar(0, 255, 0), 3);
            cv::line(result, a.left.bottom, a.right.top, cv::Scalar(0, 255, 0), 3);

            cv::Vec3d tv = a.tvec;
            double yaw = 0;
            if (solveArmorPnP(a, K, D, tv, yaw))
            {
                a.pnp_ok = true;

                // 目标方向误差角：yaw 右正；协议 pitch 抬头正，所以对图像 y 取反。
                a.yaw_err = static_cast<float>(std::atan2(tv[0], tv[2]) * 180.0 / CV_PI);
                a.pitch_err = static_cast<float>(-std::atan2(tv[1], tv[2]) * 180.0 / CV_PI);
                a.roll_err = 0.f;

                tv[2] -= static_cast<double>(g_camera_front_len) / 100;
                a.distance = static_cast<float>(cv::norm(tv)); // 厘米转米
                a.yaw = static_cast<float>(yaw);

                const bool reliable = std::abs(yaw) < 60.0;
                const cv::Scalar txt_color = reliable ? cv::Scalar(0, 255, 0) : cv::Scalar(128, 128, 128);
                cv::putText(result,
                            cv::format("%.2fm yaw%+.0f%s", a.distance, yaw, reliable ? "" : "?"),
                            cv::Point2f(a.center.x - 45, a.center.y - 28),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, txt_color, 2);
                cv::putText(result, cv::format("x%+.2f y%+.2f", tv[0], tv[1]),
                            cv::Point2f(a.center.x - 45, a.center.y + 42),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, txt_color, 1);
                a.tvec = tv;
            }

            cv::putText(result, a.large ? "Large" : "Small", a.left.top, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        }

        // 选目标并交给 AimLink；发送细节不在主函数里。
        const AimTarget target = selectAimTarget(armors, img.size());
        link.publishTarget(target.found, target.yaw, target.pitch, target.roll);

        // ——————————————————————————————————————— 处理 —————————————————————————————————————————————————//
        // cv::imshow("原图", frame);
        // cv::imshow("top", top);
        // cv::imshow("bin_img", bin_img);
        cv::imshow("result", result);

	if(++frameid%30 == 0)
	{
	  cv::imwrite("/home/gimbal/result.jpg",result); 
	}

        int key = cv::waitKey(1);
        if (key == 27) // ESC 退出
            break;
        if (key == 'c')
        {
            g_detect_color = (g_detect_color == kBlue) ? kRed : kBlue;
        }
        if (key == ' ')
            cv::waitKey(0); // 空格：暂停 按任意键继续
    }

    cap.release();
    cv::destroyAllWindows();
    return 0;
}
