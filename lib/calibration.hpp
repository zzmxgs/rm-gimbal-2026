#pragma once

#include <opencv2/opencv.hpp>
#include <string>

// Read the camera.yml file produced by tools/calib.cpp.
// If the file is missing or malformed, the caller must skip PnP instead of
// silently using the old laptop/Hikvision intrinsics.
inline bool load_camera_calibration(const std::string &path, cv::Mat &K, cv::Mat &D)
{
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened())
        return false;

    fs["camera_matrix"] >> K;
    fs["distortion_coefficients"] >> D;

    return !K.empty() && !D.empty();
}
