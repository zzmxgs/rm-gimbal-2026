#include <iostream>
#include <opencv2/opencv.hpp>

int main(int argc, char **argv)
{
    if (argc != 3)
    {
        std::cerr << "用法: ./build/mjpeg_to_avi <输入.mjpeg> <输出.avi>\n";
        return 1;
    }

    cv::VideoCapture cap(argv[1]);
    if (!cap.isOpened())
    {
        std::cerr << "打不开输入视频: " << argv[1] << "\n";
        return 1;
    }

    double fps = cap.get(cv::CAP_PROP_FPS);
    if (fps < 1.0 || fps > 120.0)
    {
        fps = 30.0;
    }
    const int width = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int height = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    if (width <= 0 || height <= 0)
    {
        std::cerr << "读不到视频分辨率\n";
        return 1;
    }

    cv::VideoWriter writer(
        argv[2], cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps,
        cv::Size(width, height));
    if (!writer.isOpened())
    {
        std::cerr << "无法写出: " << argv[2] << "\n";
        return 1;
    }

    cv::Mat frame;
    long frames = 0;
    while (cap.read(frame))
    {
        writer.write(frame);
        ++frames;
    }
    writer.release();
    cap.release();

    std::cout << "转换完成，共 " << frames << " 帧，输出 " << argv[2] << "\n";
    return 0;
}
