#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>

#include "serial_port.hpp"

// 视觉 → 电控（12 字节 v1.0）和 电控 → 视觉（单字节颜色命令）的统一入口。
// 主程序只需要 open / requestedColor / publishTarget 这三个调用，
// 50Hz 发送、CRC、target_ok、线程和串口细节都在 .cpp 里。
class AimLink
{
public:
    AimLink() = default;
    ~AimLink();

    AimLink(const AimLink&) = delete;
    AimLink& operator=(const AimLink&) = delete;

    // 打开串口并启动发送线程和颜色接收线程。失败返回 false。
    bool open(const std::string& port, int baud);

    // 电控最近一次颜色命令：-1=还没收到，0=红，1=蓝。
    int requestedColor() const;

    // 每帧调用一次。角度单位为度，符号按协议：
    // yaw 右正、pitch 抬头正、roll 右翼下沉正。
    // found=false 时内部会发 target_ok=0。
    void publishTarget(bool found, float yawDeg, float pitchDeg, float rollDeg);

private:
    void senderLoop();
    void colorLoop();
    static long long nowMs();
    static std::int16_t scaleClamp(float angleDeg, int limit);

    SerialPort serial_;
    std::atomic<bool> running_{false};
    std::atomic<bool> targetFound_{false};
    std::atomic<std::int16_t> yaw_{0};
    std::atomic<std::int16_t> pitch_{0};
    std::atomic<std::int16_t> roll_{0};
    std::atomic<long long> stampMs_{0};
    std::atomic<int> requestedColor_{-1};
    std::thread senderThread_;
    std::thread colorThread_;
};
