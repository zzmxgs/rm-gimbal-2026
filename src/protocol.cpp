#include "protocol.hpp"

#include <algorithm>
#include <cmath>

std::uint16_t crc16CcittFalse(const std::uint8_t* data, std::size_t length) {
    std::uint16_t crc = 0xFFFFu;
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[i]) << 8);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = static_cast<std::uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<std::uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

void putInt16Be(std::uint8_t* p, std::int16_t value) {
    const std::uint16_t u = static_cast<std::uint16_t>(value);
    p[0] = static_cast<std::uint8_t>((u >> 8) & 0xFFu);
    p[1] = static_cast<std::uint8_t>(u & 0xFFu);
}

std::int16_t quantizeAngleCentiDegrees(double angleDeg, int limit) {
    if (!std::isfinite(angleDeg) || limit <= 0)
        return 0;

    long value = std::lround(angleDeg * 100.0);
    value = std::clamp<long>(value, -static_cast<long>(limit), static_cast<long>(limit));
    return static_cast<std::int16_t>(value);
}

std::vector<std::uint8_t> buildEulerFrame(std::uint8_t targetOk,
                                          std::int16_t yaw,
                                          std::int16_t pitch,
                                          std::int16_t roll) {
    std::vector<std::uint8_t> frame(kEulerFrameSize, 0);
    frame[0] = kFrameHead0;
    frame[1] = kFrameHead1;
    frame[2] = (targetOk != 0u) ? 1u : 0u;
    putInt16Be(frame.data() + 3, yaw);
    putInt16Be(frame.data() + 5, pitch);
    putInt16Be(frame.data() + 7, roll);

    // CRC 覆盖帧头、target_ok、yaw、pitch、roll，共 9 字节。
    const std::uint16_t crc = crc16CcittFalse(frame.data(), 9);
    frame[9] = static_cast<std::uint8_t>((crc >> 8) & 0xFFu);   // 高字节在前
    frame[10] = static_cast<std::uint8_t>(crc & 0xFFu);
    frame[11] = kFrameTail;
    return frame;
}
