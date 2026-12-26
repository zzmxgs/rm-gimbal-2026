#pragma once

#include <atomic>
#include "serial_port.hpp"

// 电控 → 视觉的颜色命令接收线程：
// 从串口 RX 读单字节，0=红，1=蓝；其他字节忽略。
// 目前约定和视觉发送共用 /dev/serial0（需要接 STM32 的 PA9 → Pi 的 RX）。
void colorReceiverLoop(SerialPort& serial,
                       std::atomic<int>& requestedColor,
                       std::atomic<bool>& running);
