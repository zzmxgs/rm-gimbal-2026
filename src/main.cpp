#include "params.h"
#include "light.hpp"
#include "armor.hpp"
#include "aim_link.hpp"
#include "aim_target.hpp"
#include "target_tracker.hpp"
#include "protocol.hpp"

#include <cmath>
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <unistd.h>

namespace
{
volatile std::sig_atomic_t gStopRequested = 0;

void requestStop(int)
{
    gStopRequested = 1;
}
}

int main(int argc, char** argv)
{
    // 用法：
    //   ./build/app                      摄像头 + 串口
    //   ./build/app <视频> [red|blue] [灰度阈值|tophat:阈值|color:阈值] [native]  离线视频测试
    const bool videoMode = (argc >= 2);
    // 设置 GIMBAL_HEADLESS=1 时不弹窗，只跑采集/识别/串口，便于测控制帧率。
    const bool headless = (std::getenv("GIMBAL_HEADLESS") != nullptr);
    // VSCode Remote-SSH 终端通常没有 DISPLAY。若 Pi 上已有 :0 桌面/VNC，
    // 自动接入它，使直接执行 ./build/app 也能显示 OpenCV 窗口。
    if (!videoMode && !headless && std::getenv("DISPLAY") == nullptr &&
        access("/tmp/.X11-unix/X0", F_OK) == 0)
    {
        setenv("DISPLAY", ":0", 1);
        if (std::getenv("XAUTHORITY") == nullptr &&
            access("/home/gimbal/.Xauthority", R_OK) == 0)
            setenv("XAUTHORITY", "/home/gimbal/.Xauthority", 1);
    }
    // 固定 pitch/roll 的法向 yaw 优化只适用于特定比赛安装姿态，
    // 因此默认关闭；仅 GIMBAL_YAW_OPT=1 时作为实验模块运行。
    const char* yawOptEnv = std::getenv("GIMBAL_YAW_OPT");
    const bool yawOptEnabled =
        (yawOptEnv != nullptr && std::string(yawOptEnv) == "1");

    // 可选逐帧 CSV，用来比较优化开/关时的控制量与处理耗时。
    std::ofstream yawOptLog;
    const char* yawOptLogPath = std::getenv("GIMBAL_YAW_OPT_LOG");
    if (yawOptLogPath != nullptr && yawOptLogPath[0] != '\0')
    {
        yawOptLog.open(yawOptLogPath);
        if (!yawOptLog.is_open())
        {
            std::cerr << "无法创建 yaw 优化日志: " << yawOptLogPath << std::endl;
            return -1;
        }
        yawOptLog << std::setprecision(9);
        yawOptLog << "frame,found,armor_index,control_yaw_raw,"
                     "control_pitch_raw,control_roll_raw,target_yaw_sent,"
                     "target_pitch_sent,target_roll_sent,sent_yaw_raw,"
                     "sent_pitch_raw,sent_roll_raw,distance_m,tvec_x_m,"
                     "tvec_y_m,tvec_z_m,light_separation_px,light_height_px,"
                     "color_threshold_used,yaw_opt_enabled,"
                     "yaw_opt_ok,normal_yaw_pnp,normal_yaw_opt,yaw_coarse,"
                     "err_pnp_px,err_opt_px,cost_pnp_px2,cost_opt_px2,"
                     "gn_iterations,ambiguous,yaw_opt_failure,yaw_opt_ms,"
                     "process_ms\n";
    }

    // 相机模式可同步录制带识别框的 AVI；录制不改变检测、跟踪或串口。
    const char* annotatedRecordEnv = std::getenv("GIMBAL_RECORD_ANNOTATED");
    const bool recordAnnotated =
        !videoMode && annotatedRecordEnv != nullptr && annotatedRecordEnv[0] != '\0';
    const std::string annotatedRecordPath =
        recordAnnotated ? std::string(annotatedRecordEnv) : std::string();
    // x11vnc/imshow 在 Pi 3B 上约 9～10 FPS；无窗口模式约 19～20 FPS。
    // 默认值按实际处理速度设置，避免实时显示录制回放明显加速。
    double annotatedRecordFps = headless ? 20.0 : 10.0;
    if (const char* fpsEnv = std::getenv("GIMBAL_RECORD_FPS"))
    {
        const double parsed = std::atof(fpsEnv);
        if (std::isfinite(parsed) && parsed >= 5.0 && parsed <= 60.0)
            annotatedRecordFps = parsed;
        else
            std::cerr << "GIMBAL_RECORD_FPS 无效，使用默认值" << std::endl;
    }

    // 标准小装甲板默认 135/55 mm；自制模拟板可用环境变量提供实测尺寸。
    SmallArmorModel smallArmorModel;
    if (const char* widthEnv = std::getenv("GIMBAL_ARMOR_WIDTH_MM"))
    {
        const double parsed = std::atof(widthEnv);
        if (std::isfinite(parsed) && parsed > 0.0)
            smallArmorModel.lightCenterDistanceMeters = parsed / 1000.0;
    }
    if (const char* heightEnv = std::getenv("GIMBAL_ARMOR_HEIGHT_MM"))
    {
        const double parsed = std::atof(heightEnv);
        if (std::isfinite(parsed) && parsed > 0.0)
            smallArmorModel.lightLengthMeters = parsed / 1000.0;
    }
    std::cout << cv::format("小装甲板 PnP 模型: 宽 %.2f mm, 灯条长度 %.2f mm",
                            smallArmorModel.lightCenterDistanceMeters * 1000.0,
                            smallArmorModel.lightLengthMeters * 1000.0)
              << std::endl;
    YawOptimizeOptions yawOptOptions;
    yawOptOptions.armorWidthMeters = smallArmorModel.lightCenterDistanceMeters;
    yawOptOptions.armorLightLengthMeters = smallArmorModel.lightLengthMeters;
    // ae-exposure-mode=1 是 libcamera 的 short 模式：同样亮度下优先短曝光、提高增益，
    // 用来减少目标快速移动时的运动模糊；如果画面明显变暗，可去掉这两个属性。
    const std::string pipeline =
        "libcamerasrc ae-enable=true ae-exposure-mode=1 ! "
        "video/x-raw,width=640,height=480,framerate=30/1 ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=2 sync=false";

    cv::VideoCapture cap;
    if (videoMode)
    {
        cap.open(argv[1]);
    }
    else
    {
        cap.open(pipeline, cv::CAP_GSTREAMER);
    }
    if (!cap.isOpened())
    {
        std::cout << (videoMode ? "视频打开失败！" : "摄像头打开失败！") << std::endl;
        return -1;
    }

    // 离线视频测试可指定颜色；摄像头模式仍由电控或 c 键控制。
    if (videoMode && argc >= 3)
    {
        const std::string colorArg = argv[2];
        if (colorArg == "red")
            g_detect_color = kRed;
        else if (colorArg == "blue")
            g_detect_color = kBlue;
        else
        {
            std::cerr << "颜色参数只能是 red 或 blue" << std::endl;
            return -1;
        }
    }

    // 默认走灰度直接阈值；离线可传阈值，或 tophat:阈值 来测试 Top-Hat。
    int directThreshold = g_gray_threshold;
    int topHatThreshold = g_bin_thres;
    int colorTopHatThreshold = g_color_tophat_threshold;
    bool useTophat = g_use_tophat;
    bool useColorTophat = g_use_color_tophat;
    bool adaptiveColorTophat = false;
    int fallbackColorThreshold = colorTopHatThreshold;
    if (videoMode && argc >= 4)
    {
        const std::string mode = argv[3];
        const std::string topHatPrefix = "tophat:";
        const std::string colorTopHatPrefix = "color:";
        if (mode.rfind(topHatPrefix, 0) == 0)
        {
            topHatThreshold = std::atoi(mode.substr(topHatPrefix.size()).c_str());
            if (topHatThreshold < 0 || topHatThreshold > 255)
            {
                std::cerr << "Top-Hat 阈值必须在 0~255 之间" << std::endl;
                return -1;
            }
            useTophat = true;
            useColorTophat = false;
        }
        else if (mode.rfind(colorTopHatPrefix, 0) == 0)
        {
            colorTopHatThreshold = std::atoi(mode.substr(colorTopHatPrefix.size()).c_str());
            if (colorTopHatThreshold < 0 || colorTopHatThreshold > 255)
            {
                std::cerr << "颜色差 Top-Hat 阈值必须在 0~255 之间" << std::endl;
                return -1;
            }
            useColorTophat = true;
            useTophat = false;
            // 命令行显式 color:X 时严格按指定阈值测试，不自动回退。
            adaptiveColorTophat = false;
        }
        else
        {
            directThreshold = std::atoi(mode.c_str());
            if (directThreshold < 0 || directThreshold > 255)
            {
                std::cerr << "灰度阈值必须在 0~255 之间" << std::endl;
                return -1;
            }
            useTophat = false;
            useColorTophat = false;
        }
    }
    if (!(videoMode && argc >= 4) && useColorTophat)
    {
        const char* adaptiveEnv = std::getenv("GIMBAL_ADAPTIVE_COLOR_THRESHOLD");
        const bool enabled =
            !(adaptiveEnv != nullptr && std::string(adaptiveEnv) == "0");
        if (enabled && colorTopHatThreshold < 80)
        {
            // 高亮模拟板的亮芯需要较高阈值才能避免发光外缘粘连；
            // 高阈值没有装甲板时再回退到原低阈值，保留暗/远目标能力。
            fallbackColorThreshold = colorTopHatThreshold;
            colorTopHatThreshold = 80;
            adaptiveColorTophat = true;
        }
    }

    // 第 4 个参数 native：保留视频原始分辨率，不拉伸到 640x480。
    const bool nativeVideo = videoMode && argc >= 5 && std::string(argv[4]) == "native";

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
    // 离线视频只检验识别，不需要电控和串口。
    AimLink link;
    if (!videoMode && !link.open("/dev/serial0", 115200))
    {
        std::cerr << "串口打开失败: /dev/serial0" << std::endl;
        return -1;
    }

    cv::Mat img;
    cv::Mat frame;
    cv::Mat gray;
    cv::Mat top;
    cv::Mat bin_img;

    if (!videoMode && !headless)
    {
        cv::namedWindow("result", cv::WINDOW_NORMAL);
        cv::resizeWindow("result", 640, 480);
    }

    cv::VideoWriter videoWriter;
    cv::VideoWriter annotatedWriter;
    cv::Size videoSize(640, 480);
    if (nativeVideo)
    {
        videoSize = cv::Size(
            static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH)),
            static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT)));
    }
    if (videoMode)
    {
        double fps = cap.get(cv::CAP_PROP_FPS);
        if (fps < 1.0)
            fps = 30.0;
        videoWriter.open("/home/gimbal/video_result.avi",
                         cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                         fps, videoSize);
        if (!videoWriter.isOpened())
        {
            std::cerr << "无法创建 /home/gimbal/video_result.avi" << std::endl;
            return -1;
        }
    }
    if (recordAnnotated)
    {
        annotatedWriter.open(annotatedRecordPath,
                             cv::VideoWriter::fourcc('M', 'J', 'P', 'G'),
                             annotatedRecordFps,
                             cv::Size(640, 480));
        if (!annotatedWriter.isOpened())
        {
            std::cerr << "无法创建实时录制文件: " << annotatedRecordPath
                      << std::endl;
            return -1;
        }
        std::cout << "实时识别录制: " << annotatedRecordPath << " @ "
                  << annotatedRecordFps << " FPS，Ctrl+C 正常结束并保存"
                  << std::endl;
    }

    gStopRequested = 0;
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);

    TargetTracker tracker;
    SmallArmorPoseSelector poseSelector;
    int videoFrames = 0;
    int detectedFrames = 0;
    int cameraFpsFrames = 0;
    int64 cameraFpsStart = 0;
    double cameraFps = 0.0;
    double processMs = 0.0;
    double processMsSum = 0.0;
    double yawOptMsSum = 0.0;
    int processedFrames = 0;
    int yawOptCalls = 0;
    int annotatedFrames = 0;
    int frameIndex = 0;
    const int64 runStart = cv::getTickCount();
    while (!gStopRequested)
    {
        const int64 tLoopStart = cv::getTickCount();
        cap.read(img);
        if (img.empty())
        {
            if (videoMode)
                std::cout << "视频读取完毕" << std::endl;
            else
                std::cout << "图片获取失败！" << std::endl;
            break;
        }
        const int64 tAfterRead = cv::getTickCount();
        double yawOptMs = 0.0;

        // 录制视频的分辨率/比例与 Pi 相机不同，统一缩放到 640x480 后再识别。
        if (videoMode && img.size() != videoSize)
        {
            cv::resize(img, img, videoSize);
        }

        if (!videoMode)
        {
            // 电控发来 0/1：0 红，1 蓝。
            const int requestedColor = link.requestedColor();
            if (requestedColor == kRed || requestedColor == kBlue)
            {
                g_detect_color = requestedColor;
            }
        }

        // ——————————————————————————————————————— 图片处理 —————————————————————————————————————————————————//
        frame = img.clone();
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        if (useColorTophat)
        {
            // 白背景下用当前颜色的通道差做 Top-Hat：白色/中性色差接近 0，红/蓝灯条差大。
            cv::Mat channels[3];
            cv::split(frame, channels);
            cv::Mat colorDiff;
            if (g_detect_color == kRed)
                cv::subtract(channels[2], channels[0], colorDiff);
            else
                cv::subtract(channels[0], channels[2], colorDiff);

            const int k = (g_tophat_size % 2 == 0) ? g_tophat_size + 1 : g_tophat_size;
            cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
            cv::morphologyEx(colorDiff, top, cv::MORPH_TOPHAT, kernel);
            cv::threshold(top, bin_img, colorTopHatThreshold, 255, cv::THRESH_BINARY);
        }
        else if (!useTophat)
        {
            // sp_vision_25 传统分支：灰度图直接二值化，不做 Top-Hat。
            cv::threshold(gray, bin_img, directThreshold, 255, cv::THRESH_BINARY);
        }
        else
        {
            const int k = (g_tophat_size % 2 == 0) ? g_tophat_size + 1 : g_tophat_size;
            cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
            cv::morphologyEx(gray, top, cv::MORPH_TOPHAT, kernel);

            cv::threshold(top, bin_img, topHatThreshold, 255, cv::THRESH_BINARY);
        }

        // ——————————————————————————————————————— 识别部分 —————————————————————————————————————————————————//
        std::vector<Light> light_bars;
        std::vector<Armor> armors;
        const auto detectFromBinary = [&](const cv::Mat& binary,
                                          std::vector<Light>& lights,
                                          std::vector<Armor>& candidates)
        {
            cv::Mat mutableBinary = binary.clone();
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(mutableBinary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

            lights.clear();
            lights.reserve(contours.size());
            for (auto& c : contours)
            {
                if (c.size() < 5)
                    continue;
                Light l = makelight(cv::minAreaRect(c));
                const float rectArea = l.rect.size.width * l.rect.size.height;
                l.fill = rectArea > 0.f ? static_cast<float>(cv::contourArea(c) / rectArea) : 0.f;
                if (!islight(l))
                    continue;
                l.color = detectcolor(frame, c, l.rect);
                if (l.color == -1)
                    continue;
                l.id = static_cast<int>(lights.size());
                lights.push_back(l);
            }

            candidates.clear();
            candidates.reserve(lights.size());
            for (size_t i = 0; i < lights.size(); ++i)
            {
                for (size_t j = i + 1; j < lights.size(); ++j)
                {
                    if (containlight(lights[i], lights[j], lights))
                        continue;
                    Armor a;
                    if (!matcharmor(lights[i], lights[j], a))
                        continue;
                    candidates.push_back(a);
                }
            }
            deduplicateArmors(candidates);
        };

        int usedColorThreshold = useColorTophat ? colorTopHatThreshold : 0;
        detectFromBinary(bin_img, light_bars, armors);
        if (adaptiveColorTophat && armors.empty())
        {
            cv::threshold(top, bin_img, fallbackColorThreshold, 255, cv::THRESH_BINARY);
            detectFromBinary(bin_img, light_bars, armors);
            usedColorThreshold = fallbackColorThreshold;
        }
        if (videoMode && !armors.empty())
        {
            ++detectedFrames;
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

            // 当前考核只使用小装甲板 135 mm 模型。这里保存 IPPE 的两组候选，
            // 选定跟踪目标后再结合上一帧姿态做时序裁决。
            const std::array<cv::Point2d, 4> observedPoints = {
                cv::Point2d(a.left.bottom),
                cv::Point2d(a.left.top),
                cv::Point2d(a.right.top),
                cv::Point2d(a.right.bottom)};
            a.pnp = solveSmallArmorPnP(observedPoints, K, D, smallArmorModel);

            SmallArmorPoseSolution heuristicSolution;
            if (a.pnp.preferredIndex >= 0)
            {
                applySmallArmorPoseSolution(a, a.pnp.preferredIndex);
                heuristicSolution =
                    a.pnp.solutions[static_cast<std::size_t>(a.pnp.preferredIndex)];

                const bool normalReliable = std::abs(a.yaw) < 60.0;
                const cv::Scalar txt_color =
                    !normalReliable
                        ? cv::Scalar(128, 128, 128)
                        : (a.pnp.ambiguous ? cv::Scalar(0, 255, 255)
                                           : cv::Scalar(0, 255, 0));
                cv::putText(result,
                            cv::format("%.2fm rms%.2f %s%s",
                                       a.distance,
                                       heuristicSolution.reprojectionRmsePx,
                                       a.pnp.ambiguous ? "AMB " : "",
                                       normalReliable ? "" : "?"),
                            cv::Point2f(a.center.x - 45, a.center.y - 28),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, txt_color, 2);
                cv::putText(result,
                            cv::format("Y%+.1f P%+.1f R%+.1f",
                                       a.gimbal_error.yawDeg,
                                       a.gimbal_error.pitchDeg,
                                       a.gimbal_error.rollDeg),
                            cv::Point2f(a.center.x - 45, a.center.y + 20),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, txt_color, 1);
                cv::putText(result,
                            cv::format("x%+.2f y%+.2f z%+.2f",
                                       a.tvec[0], a.tvec[1], a.tvec[2]),
                            cv::Point2f(a.center.x - 45, a.center.y + 42),
                            cv::FONT_HERSHEY_SIMPLEX, 0.45, txt_color, 1);
            }

            cv::putText(result, a.large ? "Large" : "Small", a.left.top, cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        }

        // 视频测试只检验识别结果；摄像头模式才走跟随目标选择并发送给电控。
        AimTarget target;
        if (videoMode)
        {
            target = selectAimTarget(armors, img.size());
        }
        else
        {
            target = tracker.update(armors, img.size());
        }

        if (!target.found)
        {
            poseSelector.markTargetMissing();
        }
        else if (target.armorIndex >= 0 &&
                 target.armorIndex < static_cast<int>(armors.size()))
        {
            Armor& selectedArmor = armors[static_cast<std::size_t>(target.armorIndex)];
            const int solutionIndex = poseSelector.select(selectedArmor.pnp);
            if (solutionIndex >= 0 &&
                applySmallArmorPoseSolution(selectedArmor, solutionIndex))
            {
                poseSelector.accept(selectedArmor.pnp, solutionIndex);
                target.yaw = selectedArmor.yaw_err;
                target.pitch = selectedArmor.pitch_err;
                target.roll = 0.f;

                // 第一版只在最终选中解上做一次法向 yaw 质量精修。
                // 结果只进入独立 yaw_opt 字段，不参与控制与协议发送。
                if (yawOptEnabled)
                {
                    const SmallArmorPoseSolution* selectedSolution =
                        selectedArmor.pnp.activeSolution();
                    if (selectedSolution != nullptr)
                    {
                        const std::array<cv::Point2d, 4> selectedPoints = {
                            cv::Point2d(selectedArmor.left.bottom),
                            cv::Point2d(selectedArmor.left.top),
                            cv::Point2d(selectedArmor.right.top),
                            cv::Point2d(selectedArmor.right.bottom)};
                        const int64 tYawOptStart = cv::getTickCount();
                        selectedArmor.yaw_opt = optimizeSmallArmorNormalYaw(
                            selectedPoints,
                            K,
                            D,
                            selectedSolution->tvec,
                            selectedSolution->armorNormalYawDeg,
                            yawOptOptions);
                        yawOptMs =
                            (cv::getTickCount() - tYawOptStart) * 1000.0 /
                            cv::getTickFrequency();
                        yawOptMsSum += yawOptMs;
                        ++yawOptCalls;
                    }
                }
            }
            else
            {
                target = AimTarget{};
                poseSelector.markTargetMissing();
            }
        }

        if (!videoMode)
        {
            link.publishTarget(target.found, target.yaw, target.pitch, target.roll);
        }

        if (yawOptEnabled && target.found && target.armorIndex >= 0 &&
            target.armorIndex < static_cast<int>(armors.size()))
        {
            const Armor& selectedArmor =
                armors[static_cast<std::size_t>(target.armorIndex)];
            if (selectedArmor.yaw_opt.ok)
            {
                cv::putText(
                    result,
                    cv::format("NY %.1f>%.1f E%.2f>%.2f",
                               selectedArmor.yaw_opt.yawPnpDeg,
                               selectedArmor.yaw_opt.yawOptDeg,
                               selectedArmor.yaw_opt.errPnpMeanPx,
                               selectedArmor.yaw_opt.errOptMeanPx),
                    cv::Point2f(selectedArmor.center.x - 65, selectedArmor.center.y + 64),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(255, 200, 0), 1);
            }
        }

        const int64 tProcessed = cv::getTickCount();
        processMs = (tProcessed - tAfterRead) * 1000.0 / cv::getTickFrequency();
        processMsSum += processMs;
        ++processedFrames;

        if (yawOptLog.is_open())
        {
            const bool hasSelected =
                target.found && target.armorIndex >= 0 &&
                target.armorIndex < static_cast<int>(armors.size());
            if (hasSelected)
            {
                const Armor& selectedArmor =
                    armors[static_cast<std::size_t>(target.armorIndex)];
                const YawOptimizeResult& yawOpt = selectedArmor.yaw_opt;
                yawOptLog
                    << frameIndex << ",1," << target.armorIndex << ','
                    << selectedArmor.yaw_err << ',' << selectedArmor.pitch_err << ','
                    << selectedArmor.roll_err << ',' << target.yaw << ','
                    << target.pitch << ',' << target.roll << ','
                    << quantizeAngleCentiDegrees(target.yaw, 18000) << ','
                    << quantizeAngleCentiDegrees(target.pitch, 9000) << ','
                    << quantizeAngleCentiDegrees(target.roll, 18000) << ','
                    << selectedArmor.distance << ',' << selectedArmor.tvec[0] << ','
                    << selectedArmor.tvec[1] << ',' << selectedArmor.tvec[2] << ','
                    << cv::norm(selectedArmor.right.center - selectedArmor.left.center) << ','
                    << 0.5 * (selectedArmor.left.length + selectedArmor.right.length) << ','
                    << usedColorThreshold << ','
                    << (yawOptEnabled ? 1 : 0) << ',' << (yawOpt.ok ? 1 : 0) << ','
                    << selectedArmor.yaw << ',' << yawOpt.yawOptDeg << ','
                    << yawOpt.yawCoarseDeg << ',' << yawOpt.errPnpMeanPx << ','
                    << yawOpt.errOptMeanPx << ',' << yawOpt.costPnpPx2 << ','
                    << yawOpt.costOptPx2 << ',' << yawOpt.gaussNewtonIterations << ','
                    << (selectedArmor.pnp.ambiguous ? 1 : 0) << ','
                    << yawOpt.failureReason << ',' << yawOptMs << ','
                    << processMs << '\n';
            }
            else
            {
                yawOptLog << frameIndex
                          << ",0,-1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,"
                          << "0," << (yawOptEnabled ? 1 : 0)
                          << ",0,0,0,0,0,0,0,0,0,0,," << yawOptMs << ','
                          << processMs << '\n';
            }
        }

        // ——————————————————————————————————————— 处理 —————————————————————————————————————————————————//
        if (videoMode)
        {
            videoWriter.write(result);
            ++videoFrames;
        }
        else
        {
            ++cameraFpsFrames;
            if (cameraFpsStart == 0)
            {
                cameraFpsStart = tLoopStart;
            }
            const double elapsed = (tLoopStart - cameraFpsStart) / cv::getTickFrequency();
            if (elapsed >= 1.0)
            {
                cameraFps = cameraFpsFrames / elapsed;
                cameraFpsFrames = 0;
                cameraFpsStart = tLoopStart;
                std::cout << cv::format("FPS %.1f | process %.1f ms", cameraFps, processMs)
                          << std::endl;
            }

            if (!headless)
            {
                cv::putText(result,
                            cv::format("FPS %.1f | proc %.1f ms", cameraFps, processMs),
                            cv::Point(10, result.rows - 15),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55,
                            cv::Scalar(0, 255, 255), 2);
            }
            if (recordAnnotated)
            {
                annotatedWriter.write(result);
                ++annotatedFrames;
            }
            if (!headless)
            {
                cv::imshow("result", result);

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
        }
        ++frameIndex;
    }

    if (videoMode)
    {
        videoWriter.release();
        const double runSeconds =
            (cv::getTickCount() - runStart) / cv::getTickFrequency();
        std::cout << "视频测试完成，共 " << videoFrames
                  << " 帧，检测到装甲板 " << detectedFrames
                  << " 帧，输出 /home/gimbal/video_result.avi" << std::endl;
        std::cout << cv::format(
                         "处理吞吐 %.2f FPS | 平均处理 %.3f ms | yaw优化 %d 次，平均 %.3f ms",
                         videoFrames / runSeconds,
                         processedFrames > 0 ? processMsSum / processedFrames : 0.0,
                         yawOptCalls,
                         yawOptCalls > 0 ? yawOptMsSum / yawOptCalls : 0.0)
                  << std::endl;
    }

    if (recordAnnotated)
    {
        annotatedWriter.release();
        std::cout << "实时识别录制完成: " << annotatedRecordPath << "，共 "
                  << annotatedFrames << " 帧" << std::endl;
    }

    cap.release();
    if (!videoMode && !headless)
        cv::destroyAllWindows();
    return 0;
}
