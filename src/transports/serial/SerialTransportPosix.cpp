#include "SerialTransportPosix.h"

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace terra::transport
{
namespace
{
const int kDefaultReadTimeoutMs = 1000;
const int kDefaultWriteTimeoutMs = 1000;
const int kCommandResponseDelayMs = 50;
}

SerialTransportPosix::SerialTransportPosix(const terra_serial_laser_param_t &parameters)
    : portName_(parameters.port_name),
      baudRate_(parameters.baud_rate > 0 ? parameters.baud_rate : 115200),
      readTimeoutMs_(parameters.read_timeout_ms > 0 ? parameters.read_timeout_ms : kDefaultReadTimeoutMs),
      writeTimeoutMs_(parameters.write_timeout_ms > 0 ? parameters.write_timeout_ms : kDefaultWriteTimeoutMs),
      fileDescriptor_(-1)
{
}

SerialTransportPosix::~SerialTransportPosix()
{
    close();
}

terra_status_t SerialTransportPosix::open()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (isOpen())
    {
        return TERRA_OK;
    }
    if (portName_.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    speed_t baudRate = B115200;
    if (!getBaudRate(baudRate))
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    const int descriptor = ::open(portName_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (descriptor < 0)
    {
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    termios settings{};
    if (tcgetattr(descriptor, &settings) != 0)
    {
        ::close(descriptor);
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    cfmakeraw(&settings);
    settings.c_cflag |= CLOCAL | CREAD;
    settings.c_cflag &= ~PARENB;
    settings.c_cflag &= ~CSTOPB;
    settings.c_cflag &= ~CSIZE;
    settings.c_cflag |= CS8;
#ifdef CRTSCTS
    settings.c_cflag &= ~CRTSCTS;
#endif
    settings.c_iflag &= ~(IXON | IXOFF | IXANY);
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    if (cfsetispeed(&settings, baudRate) != 0 || cfsetospeed(&settings, baudRate) != 0 ||
        tcsetattr(descriptor, TCSANOW, &settings) != 0)
    {
        ::close(descriptor);
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    fileDescriptor_ = descriptor;
    purgeInput();
    return TERRA_OK;
}

terra_status_t SerialTransportPosix::close()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (fileDescriptor_ >= 0)
    {
        ::close(fileDescriptor_);
        fileDescriptor_ = -1;
    }
    return TERRA_OK;
}

bool SerialTransportPosix::isOpen() const
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return fileDescriptor_ >= 0;
}

terra_status_t SerialTransportPosix::write(const std::vector<uint8_t> &data, int sleepMs)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (data.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    size_t written = 0;
    while (written < data.size())
    {
        pollfd output{};
        output.fd = fileDescriptor_;
        output.events = POLLOUT;
        const int pollResult = poll(&output, 1, writeTimeoutMs_);
        if (pollResult == 0)
        {
            return TERRA_ERR_TIMEOUT;
        }
        if (pollResult < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return TERRA_ERR_DEVICE_IO;
        }

        const ssize_t result = ::write(fileDescriptor_, data.data() + written, data.size() - written);
        if (result > 0)
        {
            written += static_cast<size_t>(result);
            continue;
        }
        if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            continue;
        }
        return TERRA_ERR_DEVICE_IO;
    }

    if (sleepMs > 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));
    }
    return TERRA_OK;
}

terra_status_t SerialTransportPosix::read(std::vector<uint8_t> &buffer, int expected, int &actual, int timeoutMs)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    actual = 0;
    if (!isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (expected <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    const int actualTimeoutMs = timeoutMs > 0 ? timeoutMs : readTimeoutMs_;
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(actualTimeoutMs);
    buffer.assign(static_cast<size_t>(expected), 0);
    size_t received = 0;
    while (received < buffer.size())
    {
        const std::chrono::milliseconds remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        if (remaining.count() <= 0)
        {
            actual = static_cast<int>(received);
            buffer.resize(received);
            return TERRA_ERR_TIMEOUT;
        }

        pollfd input{};
        input.fd = fileDescriptor_;
        input.events = POLLIN;
        const int pollResult = poll(&input, 1, static_cast<int>(remaining.count()));
        if (pollResult == 0)
        {
            actual = static_cast<int>(received);
            buffer.resize(received);
            return TERRA_ERR_TIMEOUT;
        }
        if (pollResult < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            return TERRA_ERR_DEVICE_IO;
        }

        const ssize_t result = ::read(fileDescriptor_, buffer.data() + received, buffer.size() - received);
        if (result > 0)
        {
            received += static_cast<size_t>(result);
            continue;
        }
        if (result < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        {
            continue;
        }
        return TERRA_ERR_DEVICE_IO;
    }

    actual = static_cast<int>(received);
    return TERRA_OK;
}

terra_status_t SerialTransportPosix::transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response,
                                               int expectedResponseLength, int timeoutMs)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    purgeInput();
    const terra_status_t writeStatus = write(request, kCommandResponseDelayMs);
    if (writeStatus != TERRA_OK)
    {
        return writeStatus;
    }

    int actual = 0;
    return read(response, expectedResponseLength, actual, timeoutMs);
}

void SerialTransportPosix::getSerialNumber(std::string &serialNumber)
{
    serialNumber.clear();
}

const std::string &SerialTransportPosix::portName() const
{
    return portName_;
}

bool SerialTransportPosix::getBaudRate(speed_t &baudRate) const
{
    switch (baudRate_)
    {
    case 9600:
        baudRate = B9600;
        return true;
    case 19200:
        baudRate = B19200;
        return true;
    case 38400:
        baudRate = B38400;
        return true;
    case 57600:
        baudRate = B57600;
        return true;
    case 115200:
        baudRate = B115200;
        return true;
    default:
        return false;
    }
}

void SerialTransportPosix::purgeInput() const
{
    if (fileDescriptor_ >= 0)
    {
        tcflush(fileDescriptor_, TCIFLUSH);
    }
}

} // namespace terra::transport
