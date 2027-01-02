#include <cstdlib>
#include <iostream>
#include <string>

#include <opencv2/opencv.hpp>

int main(int argc, char** argv)
{
    if (argc != 4)
    {
        std::cerr << "Usage: video_frame_dump <video> <zero_based_frame_index> <output.png>\n";
        return 2;
    }
    cv::VideoCapture capture(argv[1]);
    const int target = std::atoi(argv[2]);
    if (!capture.isOpened())
    {
        std::cerr << "Cannot open video\n";
        return 1;
    }
    capture.set(cv::CAP_PROP_POS_FRAMES, target);
    cv::Mat frame;
    if (!capture.read(frame) || frame.empty())
    {
        std::cerr << "Cannot read requested frame\n";
        return 1;
    }
    if (!cv::imwrite(argv[3], frame))
    {
        std::cerr << "Cannot write image\n";
        return 1;
    }
    std::cout << "saved frame " << target << " " << frame.cols << "x" << frame.rows << '\n';
    return 0;
}
