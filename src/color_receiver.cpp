#include "color_receiver.hpp"
#include "params.h"

#include <cstdint>

void colorReceiverLoop(SerialPort& serial,
                       std::atomic<int>& requestedColor,
                       std::atomic<bool>& running)
{
    while (running.load())
    {
        std::uint8_t byte = 0;
        if (!serial.readByte(byte, 100))
        {
            continue;
        }

        // 电控约定：红=0，蓝=1；其他值忽略。
        if (byte == static_cast<std::uint8_t>(kRed))
        {
            requestedColor.store(kRed);
        }
        else if (byte == static_cast<std::uint8_t>(kBlue))
        {
            requestedColor.store(kBlue);
        }
    }
}
