#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

// 视觉 -> 电控，协议 v1.0（12 字节固定帧）
// AA 55 | target_ok | yaw | pitch | roll | CRC16 | 0D
// 多字节字段均为大端；角度为 int16，单位 0.01 度。
// CRC16-CCITT-FALSE 覆盖 byte0~8（9 字节），结果高字节在前。
constexpr std::uint8_t kFrameHead0 = 0xAA;
constexpr std::uint8_t kFrameHead1 = 0x55;
constexpr std::uint8_t kFrameTail = 0x0D;
constexpr std::size_t kEulerFrameSize = 12;

std::uint16_t crc16CcittFalse(const std::uint8_t* data, std::size_t length);
void putInt16Be(std::uint8_t* p, std::int16_t value);
std::int16_t quantizeAngleCentiDegrees(double angleDeg, int limit);

std::vector<std::uint8_t> buildEulerFrame(std::uint8_t targetOk,
                                          std::int16_t yaw,
                                          std::int16_t pitch,
                                          std::int16_t roll);
