#include "params.h"
#include "light.hpp"
#include "armor.hpp"
#include "camera_source.hpp"
#include "calibration.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <opencv2/opencv.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp> // OpenCV 5 moved some geometry APIs out of imgproc
#endif
#include <string>
#include <vector>

struct Options
{
    bool usePiCamera = true;
    bool headless = false;
    int color = kRed;
    int maxFrames = 0; // 0 = run until ESC / Ctrl+C
    std::string calibrationPath = "camera.yml";
    std::string snapshotPath = "result.jpg";
};

static void printUsage(const char *program)
{
    std::cout
        << "用法: " << program << " [options]\n"
        << "  --camera pi|usb          默认 pi (树莓派 CSI)；开发机上用 usb\n"
        << "  --pi / --usb             上面的简写\n"
        << "  --color red|blue         当前识别颜色，默认 red\n"
        << "  --headless               无界面运行；没有 DISPLAY 时自动启用\n"
        << "  --gui                    强制打开参数调节窗口\n"
        << "  --frames N               处理 N 帧后退出，0 表示不限\n"
        << "  --snapshot PATH          退出时保存最后一帧识别结果，默认 result.jpg\n"
        << "  --calib PATH             标定文件，默认 camera.yml\n"
        << "  --help                   显示本帮助\n";
}

static bool displayAvailable()
{
#ifdef _WIN32
    return true;
#else
    return std::getenv("DISPLAY") != nullptr || std::getenv("WAYLAND_DISPLAY") != nullptr;
#endif
}

static bool parseOptions(int argc, char **argv, Options &opt)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];

        if (arg == "--help" || arg == "-h")
        {
            printUsage(argv[0]);
            std::exit(0);
        }
        else if (arg == "--usb")
        {
            opt.usePiCamera = false;
        }
        else if (arg == "--pi")
        {
            opt.usePiCamera = true;
        }
        else if (arg == "--camera" && i + 1 < argc)
        {
            const std::string value = argv[++i];
            if (value == "usb" || value == "webcam")
                opt.usePiCamera = false;
            else if (value == "pi" || value == "csi")
                opt.usePiCamera = true;
            else
            {
                std::cerr << "未知摄像头类型: " << value << "\n";
                return false;
            }
        }
        else if (arg == "--color" && i + 1 < argc)
        {
            const std::string value = argv[++i];
            if (value == "red")
                opt.color = kRed;
            else if (value == "blue")
                opt.color = kBlue;
            else
            {
                std::cerr << "未知颜色: " << value << "\n";
                return false;
            }
        }
        else if (arg == "--headless")
        {
            opt.headless = true;
        }
        else if (arg == "--gui")
        {
            opt.headless = false;
        }
        else if (arg == "--frames" && i + 1 < argc)
        {
            opt.maxFrames = std::atoi(argv[++i]);
            if (opt.maxFrames < 0)
                opt.maxFrames = 0;
        }
        else if (arg == "--snapshot" && i + 1 < argc)
        {
            opt.snapshotPath = argv[++i];
        }
        else if (arg == "--calib" && i + 1 < argc)
        {
            opt.calibrationPath = argv[++i];
        }
        else
        {
            std::cerr << "未知参数: " << arg << "\n";
            printUsage(argv[0]);
            return false;
        }
    }
    return true;
}

int main(int argc, char **argv)
{
    Options options;
    options.headless = !displayAvailable();

    if (!parseOptions(argc, argv, options))
        return 1;

    g_detect_color = options.color;

    cv::VideoCapture cap;
    if (!open_camera(cap, options.usePiCamera) || !cap.isOpened())
    {
        std::cerr << "摄像头打开失败！\n"
                  << "树莓派上请先确认: rpicam-hello --list-cameras\n"
                  << "开发机上请加 --camera usb 使用笔记本摄像头。\n";
        return -1;
    }

    std::cout << "camera=" << (options.usePiCamera ? "pi(CSI/GStreamer)" : "usb/webcam")
              << " mode=" << (options.headless ? "headless" : "gui")
              << " color=" << (g_detect_color == kBlue ? "blue" : "red")
              << " frames=" << (options.maxFrames > 0 ? options.maxFrames : 0)
              << "\n";

    cv::Mat K, D;
    const bool hasCalibration = load_camera_calibration(options.calibrationPath, K, D);
    if (!hasCalibration)
    {
        std::cerr << "警告: 未找到有效标定文件 " << options.calibrationPath
                  << "，二维识别继续运行，但 PnP 测距/姿态已跳过。\n";
        std::cerr << "请先用 Pi Camera 拍摄棋盘格并运行 ./build/calib calib <图片目录>。\n";
    }
    else
    {
        std::cout << "loaded calibration: " << options.calibrationPath << "\n";
    }

    if (!options.headless)
    {
        cv::namedWindow("params", cv::WINDOW_AUTOSIZE);
        cv::createTrackbar("原图减去背景后的亮度差", "params", &g_bin_thres, 255);
        cv::createTrackbar("单灯条 短边/长边 下限", "params", &g_light_min_ratio, 100);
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
    }

    cv::Mat img;
    cv::Mat frame;
    cv::Mat gray;
    cv::Mat top;
    cv::Mat bin_img;
    cv::Mat lastResult;

    int processed = 0;
    const auto startTime = std::chrono::steady_clock::now();

    for (;;)
    {
        if (!cap.read(img) || img.empty())
        {
            std::cout << "图片获取失败！\n";
            break;
        }

        frame = img.clone();
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        const int k = (g_tophat_size % 2 == 0) ? g_tophat_size + 1 : g_tophat_size;
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
        cv::morphologyEx(gray, top, cv::MORPH_TOPHAT, kernel);
        cv::threshold(top, bin_img, g_bin_thres, 255, cv::THRESH_BINARY);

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

            if (hasCalibration)
            {
                cv::Vec3d tv = a.tvec;
                double yaw = 0;
                if (solveArmorPnP(a, K, D, tv, yaw))
                {
                    a.pnp_ok = true;
                    tv[2] -= static_cast<double>(g_camera_front_len) / 100;
                    a.distance = static_cast<float>(cv::norm(tv));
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
            }

            cv::putText(result, a.large ? "Large" : "Small", a.left.top,
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        }

        lastResult = result;
        ++processed;

        if (!options.headless)
        {
            cv::imshow("原图", frame);
            cv::imshow("灰度图", top);
            cv::imshow("二值化效果", bin_img);
            cv::imshow("识别效果", result);

            const int key = cv::waitKey(1);
            if (key == 27) // ESC
                break;
            if (key == ' ')
                cv::waitKey(0);
        }
        else if (processed % 60 == 0)
        {
            const auto now = std::chrono::steady_clock::now();
            const double seconds = std::chrono::duration<double>(now - startTime).count();
            std::cout << "processed " << processed << " frames, fps="
                      << (seconds > 0 ? processed / seconds : 0) << "\n";
        }

        if (options.maxFrames > 0 && processed >= options.maxFrames)
            break;
    }

    const auto endTime = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(endTime - startTime).count();
    std::cout << "processed=" << processed << " seconds=" << seconds
              << " fps=" << (seconds > 0 ? processed / seconds : 0) << "\n";

    if (!options.headless)
        cv::destroyAllWindows();

    if (!lastResult.empty())
    {
        if (cv::imwrite(options.snapshotPath, lastResult))
            std::cout << "snapshot saved: " << options.snapshotPath << "\n";
    }

    cap.release();
    return 0;
}
