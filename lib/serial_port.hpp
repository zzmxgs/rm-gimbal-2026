#pragma once

#include <cstdint>
#include <string>
#include <vector>

class SerialPort {
public:
    SerialPort() = default;
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // 仅支持 Linux（树莓派）；波特率目前支持 115200/230400。
    bool open(const std::string& port, int baud);
    void close();
    bool write(const std::vector<std::uint8_t>& data);

    // 读取一个字节；timeoutMs 内没有数据则返回 false。
    // 颜色命令电控→树莓派走同一个 /dev/serial0 的 RX 方向。
    bool readByte(std::uint8_t& value, int timeoutMs);

private:
    int fd_ = -1;
};
