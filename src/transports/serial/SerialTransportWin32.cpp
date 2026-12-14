#include "SerialTransportWin32.h"

#include "../../utils/Logger.h"

#include <algorithm>
#include <chrono>
#include <thread>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace terra::transport
{
namespace
{
const int kDefaultReadTimeoutMs = 1000;
const int kDefaultWriteTimeoutMs = 1000;
// 串口设备在命令发出后需要足够处理时间，避免立即读取到不完整响应。
const int kCommandResponseDelayMs = 50;

#ifdef _WIN32
HANDLE toHandle(void *value)
{
    return static_cast<HANDLE>(value);
}
#endif

} // namespace

SerialTransportWin32::SerialTransportWin32(const terra_serial_laser_param_t &parameters)
    : portName_(parameters.port_name),
      baudRate_(parameters.baud_rate > 0 ? parameters.baud_rate : 115200),
      readTimeoutMs_(parameters.read_timeout_ms > 0 ? parameters.read_timeout_ms : kDefaultReadTimeoutMs),
      writeTimeoutMs_(parameters.write_timeout_ms > 0 ? parameters.write_timeout_ms : kDefaultWriteTimeoutMs),
      handle_(nullptr)
{
}

SerialTransportWin32::~SerialTransportWin32()
{
    close();
}

terra_status_t SerialTransportWin32::open()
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

#ifdef _WIN32
    const HANDLE serialHandle = CreateFileA(makeDevicePath().c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0,
                                            nullptr);
    if (serialHandle == INVALID_HANDLE_VALUE)
    {
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    DCB settings{};
    settings.DCBlength = sizeof(settings);
    if (!GetCommState(serialHandle, &settings))
    {
        CloseHandle(serialHandle);
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    settings.BaudRate = static_cast<DWORD>(baudRate_);
    settings.ByteSize = 8;
    settings.Parity = NOPARITY;
    settings.StopBits = ONESTOPBIT;
    settings.fBinary = TRUE;
    settings.fParity = FALSE;
    settings.fOutxCtsFlow = FALSE;
    settings.fOutxDsrFlow = FALSE;
    settings.fDtrControl = DTR_CONTROL_DISABLE;
    settings.fRtsControl = RTS_CONTROL_DISABLE;
    settings.fOutX = FALSE;
    settings.fInX = FALSE;

    if (!SetCommState(serialHandle, &settings))
    {
        CloseHandle(serialHandle);
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    handle_ = serialHandle;
    if (!configureTimeouts(readTimeoutMs_))
    {
        CloseHandle(serialHandle);
        handle_ = nullptr;
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    purgeInput();
    return TERRA_OK;
#else
    return TERRA_ERR_NOT_SUPPORTED;
#endif
}

terra_status_t SerialTransportWin32::close()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
#ifdef _WIN32
    if (handle_)
    {
        CloseHandle(toHandle(handle_));
        handle_ = nullptr;
    }
#endif
    return TERRA_OK;
}

bool SerialTransportWin32::isOpen() const
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return handle_ != nullptr;
}

terra_status_t SerialTransportWin32::write(const std::vector<uint8_t> &data, int sleepMs)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!handle_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (data.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

#ifdef _WIN32
    size_t written = 0;
    while (written < data.size())
    {
        DWORD chunk = 0;
        const DWORD remaining = static_cast<DWORD>(data.size() - written);
        if (!WriteFile(toHandle(handle_), data.data() + written, remaining, &chunk, nullptr) || chunk == 0)
        {
            return TERRA_ERR_DEVICE_IO;
        }
        written += static_cast<size_t>(chunk);
    }

    if (sleepMs > 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));
    }
    return TERRA_OK;
#else
    (void)sleepMs;
    return TERRA_ERR_NOT_SUPPORTED;
#endif
}

terra_status_t SerialTransportWin32::read(std::vector<uint8_t> &buffer, int expected, int &actual, int timeoutMs)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    actual = 0;
    if (!handle_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (expected <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

#ifdef _WIN32
    const int actualTimeoutMs = timeoutMs > 0 ? timeoutMs : readTimeoutMs_;
    if (!configureTimeouts(actualTimeoutMs))
    {
        return TERRA_ERR_DEVICE_IO;
    }

    buffer.assign(static_cast<size_t>(expected), 0);
    size_t received = 0;
    const ULONGLONG deadline = GetTickCount64() + static_cast<ULONGLONG>(actualTimeoutMs);
    while (received < buffer.size())
    {
        const ULONGLONG now = GetTickCount64();
        if (now >= deadline)
        {
            actual = static_cast<int>(received);
            buffer.resize(received);
            return TERRA_ERR_TIMEOUT;
        }

        const int remainingTimeout = static_cast<int>((std::min)(deadline - now, static_cast<ULONGLONG>(actualTimeoutMs)));
        if (!configureTimeouts((std::max)(1, remainingTimeout)))
        {
            return TERRA_ERR_DEVICE_IO;
        }

        DWORD chunk = 0;
        const DWORD remaining = static_cast<DWORD>(buffer.size() - received);
        if (!ReadFile(toHandle(handle_), buffer.data() + received, remaining, &chunk, nullptr))
        {
            return TERRA_ERR_DEVICE_IO;
        }
        if (chunk == 0)
        {
            actual = static_cast<int>(received);
            buffer.resize(received);
            return TERRA_ERR_TIMEOUT;
        }
        received += static_cast<size_t>(chunk);
    }

    actual = static_cast<int>(received);
    return TERRA_OK;
#else
    (void)timeoutMs;
    return TERRA_ERR_NOT_SUPPORTED;
#endif
}

terra_status_t SerialTransportWin32::transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response,
                                               int expectedResponseLength, int timeoutMs)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!handle_)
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

void SerialTransportWin32::getSerialNumber(std::string &serialNumber)
{
    serialNumber.clear();
}

const std::string &SerialTransportWin32::portName() const
{
    return portName_;
}

std::string SerialTransportWin32::makeDevicePath() const
{
    if (portName_.compare(0, 4, "\\\\.\\") == 0)
    {
        return portName_;
    }
    return "\\\\.\\" + portName_;
}

bool SerialTransportWin32::configureTimeouts(int readTimeoutMs) const
{
#ifdef _WIN32
    if (!handle_)
    {
        return false;
    }
    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout = MAXDWORD;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    timeouts.ReadTotalTimeoutConstant = static_cast<DWORD>((std::max)(1, readTimeoutMs));
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = static_cast<DWORD>(writeTimeoutMs_);
    return SetCommTimeouts(toHandle(handle_), &timeouts) != FALSE;
#else
    (void)readTimeoutMs;
    return false;
#endif
}

void SerialTransportWin32::purgeInput() const
{
#ifdef _WIN32
    if (handle_)
    {
        PurgeComm(toHandle(handle_), PURGE_RXABORT | PURGE_RXCLEAR);
    }
#endif
}

} // namespace terra::transport
