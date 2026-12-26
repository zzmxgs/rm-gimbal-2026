#include "serial_port.hpp"

#include <cerrno>
#include <cstring>

#ifdef __linux__
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace {

#ifdef __linux__
speed_t toSpeed(int baud) {
    switch (baud) {
        case 115200: return B115200;
        case 230400: return B230400;
        default: return 0;
    }
}
#endif

}  // namespace

SerialPort::~SerialPort() {
    close();
}

void SerialPort::close() {
#ifdef __linux__
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
#else
    fd_ = -1;
#endif
}

bool SerialPort::open(const std::string& port, int baud) {
#ifdef __linux__
    close();

    const speed_t speed = toSpeed(baud);
    if (speed == 0) {
        return false;
    }

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0) {
        return false;
    }

    termios tio{};
    if (::tcgetattr(fd_, &tio) != 0) {
        close();
        return false;
    }

    // 原始模式：8N1，无流控，不做 CR/LF 转换。
    tio.c_iflag &= ~static_cast<tcflag_t>(IGNBRK | BRKINT | PARMRK | ISTRIP |
                                            INLCR | IGNCR | ICRNL | IXON);
    tio.c_oflag &= ~static_cast<tcflag_t>(OPOST);
    tio.c_lflag &= ~static_cast<tcflag_t>(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    tio.c_cflag &= ~static_cast<tcflag_t>(CSIZE);
    tio.c_cflag |= static_cast<tcflag_t>(CS8);
    tio.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CRTSCTS);
    tio.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    tio.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    ::cfsetispeed(&tio, speed);
    ::cfsetospeed(&tio, speed);

    if (::tcsetattr(fd_, TCSANOW, &tio) != 0) {
        close();
        return false;
    }
    ::tcflush(fd_, TCIOFLUSH);
    return true;
#else
    (void)port;
    (void)baud;
    return false;
#endif
}

bool SerialPort::readByte(std::uint8_t& value, int timeoutMs) {
#ifdef __linux__
    if (fd_ < 0) {
        return false;
    }

    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;

    const int ready = ::poll(&pfd, 1, timeoutMs);
    if (ready <= 0 || (pfd.revents & POLLIN) == 0) {
        return false;
    }

    const ssize_t n = ::read(fd_, &value, 1);
    return n == 1;
#else
    (void)value;
    (void)timeoutMs;
    return false;
#endif
}

bool SerialPort::write(const std::vector<std::uint8_t>& data) {
#ifdef __linux__
    if (fd_ < 0) {
        return false;
    }

    std::size_t sent = 0;
    while (sent < data.size()) {
        const ssize_t n = ::write(fd_, data.data() + sent, data.size() - sent);
        if (n > 0) {
            sent += static_cast<std::size_t>(n);
            continue;
        }
        if (n == 0) {
            return false;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        return false;
    }
    return true;
#else
    (void)data;
    return false;
#endif
}
