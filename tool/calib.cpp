// ============================================================
//  相机标定工具（三个模式）UI
//    ./calib gen              生成 A4 棋盘格 chessboard.png（9x6 内角点，20mm）
//    ./calib synth <输出目录>   生成合成测试图（自检用，可选）
//    ./calib calib <图片目录>   标定，输出 camera.yml + 去畸变对比图
//    ./build/calib capture photos # 空格拍照，BOARD OK 才存
//    ./build/calib_min photos/*.jpg #计算内参
// ============================================================
#include <opencv2/opencv.hpp>
#include <opencv2/geometry.hpp> // OpenCV5: projectPoints / getPerspectiveTransform 在这里
#include <opencv2/calib3d.hpp>
#include <opencv2/calib.hpp>
#include <iostream>
#include <string>
#include <vector>

// 棋盘格参数：内角点 9 列 x 6 行 => 实际方格 10 x 7
static const int kCols = 9;
static const int kRows = 6;
static const float kSquareMm = 20.f;

// A4 @300dpi
static const int kPageW = 2480, kPageH = 3508;

static cv::Mat makeBoardImage(int squarePx)
{
    const int bw = (kCols + 1) * squarePx;
    const int bh = (kRows + 1) * squarePx;
    cv::Mat img(bh, bw, CV_8UC1, cv::Scalar(255));
    for (int r = 0; r < kRows + 1; ++r)
        for (int c = 0; c < kCols + 1; ++c)
            if ((r + c) % 2 == 0)
                cv::rectangle(img, cv::Rect(c * squarePx, r * squarePx, squarePx, squarePx),
                              cv::Scalar(0), cv::FILLED);
    return img;
}

static int genBoard()
{
    const int sq = 236; // 20mm @300dpi
    cv::Mat board = makeBoardImage(sq);
    cv::Mat page(kPageH, kPageW, CV_8UC1, cv::Scalar(255));
    const int x0 = (kPageW - board.cols) / 2;
    const int y0 = 200;
    board.copyTo(page(cv::Rect(x0, y0, board.cols, board.rows)));
    cv::putText(page,
                cv::format("Chessboard 9x6 inner corners, square = %.0f mm. PRINT AT 100%% SCALE.",
                           kSquareMm),
                cv::Point(x0, y0 + board.rows + 80), cv::FONT_HERSHEY_SIMPLEX, 1.2,
                cv::Scalar(0), 2);
    cv::putText(page, "After printing, measure one square: it MUST be 20mm.",
                cv::Point(x0, y0 + board.rows + 140), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                cv::Scalar(0), 2);
    cv::imwrite("chessboard.png", page);
    std::cout << "已生成 chessboard.png (" << kPageW << "x" << kPageH
              << ")，打印时务必选 100%/实际大小\n";
    return 0;
}

// 生成合成棋盘格照片：用已知内参投影，用来验证标定程序本身对不对
static int genSynth(const std::string &outdir)
{
    const int sq = 40;
    cv::Mat board = makeBoardImage(sq);
    // 板面物理尺寸（mm）：外框 (kCols+1)*20 x (kRows+1)*20
    const float bwMm = (kCols + 1) * kSquareMm;
    const float bhMm = (kRows + 1) * kSquareMm;
    std::vector<cv::Point3f> outer = {{0, 0, 0}, {bwMm, 0, 0}, {bwMm, bhMm, 0}, {0, bhMm, 0}};

    // 真值内参（640x480）
    const double fx = 520, fy = 522, cx = 318, cy = 242;
    cv::Mat K = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
    cv::Mat D = (cv::Mat_<double>(1, 5) << -0.28, 0.09, 0.001, -0.0005, 0.0);

    cv::RNG rng(12345);
    for (int i = 0; i < 14; ++i)
    {
        cv::Mat rvec = (cv::Mat_<double>(3, 1) << (rng.uniform(-35, 35)) * CV_PI / 180,
                        (rng.uniform(-30, 30)) * CV_PI / 180, (rng.uniform(-40, 40)) * CV_PI / 180);
        double z = 380 + rng.uniform(0, 260);
        cv::Mat tvec = (cv::Mat_<double>(3, 1) << rng.uniform(-70, 70), rng.uniform(-60, 60), z);

        std::vector<cv::Point2f> proj;
        cv::projectPoints(outer, rvec, tvec, K, D, proj);
        cv::Mat srcQuad = (cv::Mat_<cv::Point2f>(4, 1) << cv::Point2f(0, 0),
                           cv::Point2f((float)board.cols, 0),
                           cv::Point2f((float)board.cols, (float)board.rows),
                           cv::Point2f(0, (float)board.rows));
        cv::Mat H = cv::getPerspectiveTransform(srcQuad, proj);
        cv::Mat img(480, 640, CV_8UC1, cv::Scalar(120));
        cv::warpPerspective(board, img, H, img.size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
        cv::GaussianBlur(img, img, cv::Size(3, 3), 0.6);
        cv::imwrite(cv::format("%s/synth_%02d.jpg", outdir.c_str(), i), img);
    }
    std::cout << "已生成 14 张合成图到 " << outdir << "，真值 fx=" << fx << " fy=" << fy
              << " cx=" << cx << " cy=" << cy << "\n";
    return 0;
}

static int doCalib(const std::string &dir)
{
    std::vector<cv::String> files;
    cv::glob(dir + "/*.jpg", files, false);
    if (files.empty())
    {
        std::cerr << "在 " << dir << " 里没找到 .jpg\n";
        return 1;
    }
    std::vector<std::vector<cv::Point3f>> objpts;
    std::vector<std::vector<cv::Point2f>> imgpts;
    cv::Size imgSize;
    int used = 0;

    std::vector<cv::Point3f> pattern;
    for (int r = 0; r < kRows; ++r)
        for (int c = 0; c < kCols; ++c)
            pattern.emplace_back(c * kSquareMm, r * kSquareMm, 0.f);

    for (const auto &f : files)
    {
        cv::Mat img = cv::imread(f, cv::IMREAD_GRAYSCALE);
        if (img.empty())
            continue;
        std::vector<cv::Point2f> corners;
        // findChessboardCornersSB 自带亚像素精度，比经典的 corners + cornerSubPix 更稳
        if (!cv::findChessboardCornersSB(img, cv::Size(kCols, kRows), corners,
                                         cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY))
        {
            std::cout << "  跳过（找不到角点）: " << f << "\n";
            continue;
        }
        objpts.push_back(pattern);
        imgpts.push_back(corners);
        imgSize = img.size();
        used++;
    }
    std::cout << "成功使用 " << used << " / " << files.size() << " 张\n";
    if (used < 8)
    {
        std::cerr << "有效图片太少（建议 15 张以上），标定结果不可信\n";
        return 1;
    }

    cv::Mat K, D;
    std::vector<cv::Mat> rvecs, tvecs;
    double rms = cv::calibrateCamera(objpts, imgpts, imgSize, K, D, rvecs, tvecs);

    std::cout << "\n===== 标定结果 =====\n";
    std::cout << "重投影误差 RMS = " << rms << " 像素   （<0.5 很好，0.5~1 可用，>1 重拍）\n";
    std::cout << "内参 K =\n"
              << K << "\n";
    std::cout << "畸变 D =\n"
              << D << "\n";
    std::cout << "fx=" << K.at<double>(0, 0) << "  fy=" << K.at<double>(1, 1)
              << "  cx=" << K.at<double>(0, 2) << "  cy=" << K.at<double>(1, 2) << "\n";

    cv::FileStorage fs("camera.yml", cv::FileStorage::WRITE);
    fs << "image_width" << imgSize.width << "image_height" << imgSize.height;
    fs << "camera_matrix" << K << "distortion_coefficients" << D << "rms" << rms;
    fs.release();
    std::cout << "已保存 camera.yml\n";

    // 去畸变对比图，肉眼确认标定是否合理
    cv::Mat raw = cv::imread(files[0]);
    if (!raw.empty())
    {
        cv::Mat undist, concat;
        cv::undistort(raw, undist, K, D);
        cv::hconcat(raw, undist, concat);
        cv::imwrite("calib_compare.png", concat);
        std::cout << "已保存 calib_compare.png（左原图 / 右去畸变）\n";
    }

    std::cout << "\n把下面两行贴进 main3.cpp：\n";
    std::cout << cv::format("K = (cv::Mat_<double>(3,3) << %.3f, 0, %.3f, 0, %.3f, %.3f, 0, 0, 1);\n",
                            K.at<double>(0, 0), K.at<double>(0, 2), K.at<double>(1, 1),
                            K.at<double>(1, 2));
    std::cout << "D = (cv::Mat_<double>(1,5) << " << D.at<double>(0, 0) << ", " << D.at<double>(0, 1)
              << ", " << D.at<double>(0, 2) << ", " << D.at<double>(0, 3) << ", "
              << D.at<double>(0, 4) << ");\n";
    return 0;
}

// 摄像头拍照模式：按空格保存一帧（必须检测到棋盘格才保存）
static int doCapture(const std::string &dir)
{
    cv::VideoCapture cap(
        "aravissrc exposure=30000 gain-auto=off gain=0 "
        "! video/x-bayer,width=1440,height=1080 "
        "! bayer2rgb "
        "! videoconvert ! video/x-raw,format=BGR "
        "! videoscale ! video/x-raw,width=640,height=480 "
        "! appsink max-buffers=2 drop=true",
        cv::CAP_GSTREAMER);

    if (!cap.isOpened())
    {
        std::cerr << "打不开相机（检查：lsusb | grep 2bdf / 相机是否被 app 占用）\n";
        return 1;
    }
    // cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    // cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);

    cv::namedWindow("capture", cv::WINDOW_AUTOSIZE);
    int saved = 0;
    cv::Mat frame;
    std::cout << "空格=保存（检测到棋盘格才存）  q/ESC=退出\n";
    while (true)
    {
        cap >> frame;
        if (frame.empty())
            break;
        cv::Mat gray;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        const bool found = cv::findChessboardCornersSB(
            gray, cv::Size(kCols, kRows), corners, cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);

        cv::Mat vis = frame.clone();
        if (found)
            cv::drawChessboardCorners(vis, cv::Size(kCols, kRows), corners, found);
        cv::putText(vis,
                    cv::format("saved:%d   %s   [SPACE]=save  [q]=quit", saved,
                               found ? "BOARD OK" : "no board"),
                    cv::Point(8, 25), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                    found ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);
        cv::imshow("capture", vis);

        const int key = cv::waitKey(30);
        if (key == ' ' && found)
        {
            const std::string path = cv::format("%s/frame_%02d.jpg", dir.c_str(), saved);
            cv::imwrite(path, frame); // 存原图，不存带标记的
            std::cout << "已保存 " << path << "\n";
            saved++;
        }
        if (key == 'q' || key == 27)
            break;
    }
    std::cout << "共保存 " << saved << " 张。建议 15 张以上，覆盖画面四个角和不同倾斜。\n";
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cout << "用法:\n  ./calib gen\n  ./calib capture <dir>\n  ./calib synth <dir>\n"
                     "  ./calib calib <dir>\n";
        return 1;
    }
    const std::string mode = argv[1];
    if (mode == "gen")
        return genBoard();
    if (mode == "capture" && argc > 2)
        return doCapture(argv[2]);
    if (mode == "synth" && argc > 2)
        return genSynth(argv[2]);
    if (mode == "calib" && argc > 2)
        return doCalib(argv[2]);
    std::cerr << "参数不对\n";
    return 1;
}
