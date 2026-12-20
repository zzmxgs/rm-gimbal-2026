#include <iostream>
#include <opencv2/opencv.hpp>

int main()
{
    cv::VideoCapture cap(0);
    if (!cap.isOpened())
    {
        std::cout << "摄像头打开失败！" << std::endl;
        return -1;
    }

    cv::Mat frame;

    while (true)
    {
        cap.read(frame);
        if (frame.empty())
        {
            std::cout << "图片获取失败！" << std::endl;
            break;
        }

        cv::Mat img = frame.clone();
        cv::Mat gray;
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);

        cv::Mat bin_img;
        cv::threshold(gray, bin_img, 180, 255, cv::THRESH_BINARY);

        cv::imshow("原图", frame);
        cv::imshow("二值化效果", bin_img);

        if (cv::waitKey(1) == 27) // ESC 退出
            break;
    }

    cap.release();
    cv::destroyAllWindows();
    return 0;
}
