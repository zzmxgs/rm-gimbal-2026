// 内参信息最小计算
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cout << "用法： ./calib_min <图片1> <图片2> ....\n";
        return 1;
    }

    const cv::Size pat(9, 6);
    const float sq = 19.7359f;

    std::vector<cv::Point3f> obj;
    for (int r = 0; r < pat.height; ++r) // 为obj模版上的点赋值
    {
        for (int c = 0; c < pat.width; ++c)
        {
            obj.emplace_back(c * sq, r * sq, 0.f);
        }
    }

    std::vector<std::vector<cv::Point3f>> objpts;
    std::vector<std::vector<cv::Point2f>> imgpts;
    cv::Size size;

    for (int i = 1; i < argc; ++i)
    {
        cv::Mat img = cv::imread(argv[i], cv::IMREAD_GRAYSCALE);
        if (img.empty())
            continue;
        std::vector<cv::Point2f> corners;
        if (!cv::findChessboardCornersSB(img, pat, corners)) // 按网格逐行排列（左上 → 右下）
            continue;
        objpts.push_back(obj);
        imgpts.push_back(corners);
        size = img.size(); // 默认所有图同一分辨率
    }

    std::cout << "有效图片 " << objpts.size() << " / " << (argc - 1) << "张\n";
    if (objpts.size() < 8)
    {
        std::cerr << "有效图片太少(建议15张以上)\n";
        return -1;
    }

    cv::Mat K, D;
    std::vector<cv::Mat> rvecs, tvecs;                                          // tvecs相机坐标系里的平移 ,rvecs旋转向量 ,这里用不上，是为了完成函数的签名
    double rms = cv::calibrateCamera(objpts, imgpts, size, K, D, rvecs, tvecs); // 标定过程要用外参做投影、算重投影误差

    std::cout << "\nRMS = " << rms << "像素\n";
    std::cout << "K = \n"
              << K << "\nD = \n"
              << D << "\n";
    return 0;
}