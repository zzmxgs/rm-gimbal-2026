#pragma once

#include <opencv2/opencv.hpp>
#include <string>

// Shared camera source for the main program and the calibration tool.
// On the Raspberry Pi use the CSI camera through GStreamer/libcamera.
// On the development VM pass --camera usb to use the laptop webcam.
inline bool open_camera(cv::VideoCapture &cap, bool use_pi_camera)
{
    if (!use_pi_camera)
        return cap.open(0);

    const std::string pipeline =
        "libcamerasrc ! video/x-raw,width=640,height=480,framerate=30/1 ! "
        "videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=true max-buffers=2";

    return cap.open(pipeline, cv::CAP_GSTREAMER);
}
