/**
 * @file test_detect_rate_net.cpp
 * @brief 连接QCAM网口光谱仪并测试单帧光谱采集帧率。
 */

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <vector>

#include "terra/terra.h"

namespace
{
const double kIntegrationTimeMs = 2.5;
const int kDefaultDurationMs = 10 * 1000;

// 保存一次帧率测试的统计结果。
struct ThroughputResult
{
    int frames;
    double elapsedMs;
    double timingErrorMs;

    ThroughputResult() : frames(0), elapsedMs(0.0), timingErrorMs(0.0)
    {
    }
};

// 将命令行IP安全复制到SDK固定长度参数中。
bool copyIp(char *destination, size_t capacity, const char *source)
{
    if (!destination || capacity == 0 || !source || source[0] == '\0')
    {
        return false;
    }
    const size_t length = std::strlen(source);
    if (length >= capacity)
    {
        return false;
    }
    std::memcpy(destination, source, length + 1);
    return true;
}

// 通过公开C接口采集一帧光谱。
terra_status_t getSspectrum(terra_handle_t handle, std::vector<double> &spectrum)
{
    int length = static_cast<int>(spectrum.size());
    const terra_status_t status = terra_get_spectrum(handle, spectrum.data(), &length, nullptr);
    if (status == TERRA_OK)
    {
        spectrum.resize(static_cast<size_t>(length));
    }
    return status;
}

// 正式计时前采集一帧，排除首次采集初始化开销。
terra_status_t warmUp(terra_handle_t handle, int pixelCount)
{
    std::vector<double> spectrum(static_cast<size_t>(pixelCount));
    return getSspectrum(handle, spectrum);
}

// 在指定时间内持续采集单帧光谱并统计成功帧数。
ThroughputResult measureSpectrumThroughput(terra_handle_t handle, int pixelCount, int durationMs)
{
    typedef std::chrono::steady_clock Clock;
    ThroughputResult result;
    std::vector<double> spectrum(static_cast<size_t>(pixelCount));
    const Clock::time_point start = Clock::now();
    const Clock::time_point deadline = start + std::chrono::milliseconds(durationMs);
    while (Clock::now() < deadline)
    {
        spectrum.resize(static_cast<size_t>(pixelCount));
        if (getSspectrum(handle, spectrum) == TERRA_OK && !spectrum.empty())
        {
            ++result.frames;
        }
    }
    const Clock::time_point end = Clock::now();
    result.elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
    result.timingErrorMs = 3.0 * 1000.0 * Clock::period::num / Clock::period::den;
    return result;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 4 || argc > 5)
    {
        std::cerr << "Usage: test_detect_rate_net <device_ip> <local_ip> <port> [duration_ms]\n"
                  << "Example: test_detect_rate_net 192.168.1.10 192.168.1.100 5001 10000\n";
        return 2;
    }

    const int port = std::atoi(argv[3]);
    const int durationMs = argc == 5 ? std::atoi(argv[4]) : kDefaultDurationMs;
    if (port < 1 || port > 65535 || durationMs <= 0)
    {
        std::cerr << "port must be 1..65535 and duration_ms must be > 0\n";
        return 2;
    }

    terra_net_param_t parameter = {};
    if (!copyIp(parameter.remote_ip, sizeof(parameter.remote_ip), argv[1]) || !copyIp(parameter.local_ip, sizeof(parameter.local_ip), argv[2]))
    {
        std::cerr << "device_ip or local_ip is empty or too long\n";
        return 2;
    }
    parameter.remote_port = port;

    terra_handle_t handle = TERRA_INVALID_HANDLE;
    terra_status_t status = terra_connect_net_device(&parameter, &handle);
    if (status != TERRA_OK)
    {
        std::cerr << "terra_connect_net_device failed: " << status << '\n';
        terra_shutdown();
        return 1;
    }

    terra_device_info_t info = {};
    status = terra_get_device_info(handle, &info);
    if (status != TERRA_OK || info.type != TERRA_DEV_SPECTROMETER_NET || info.pixel_count <= 0)
    {
        std::cerr << "Invalid network spectrometer information, status=" << status << '\n';
        terra_close_device(handle);
        terra_shutdown();
        return 1;
    }

    std::cout << "QCAM network spectrometer connected\n"
              << "  Serial    : " << info.serial_number << '\n'
              << "  Device IP : " << parameter.remote_ip << ':' << parameter.remote_port << '\n'
              << "  Local IP  : " << parameter.local_ip << '\n'
              << "  Pixels    : " << info.pixel_count << '\n';

    status = terra_set_integration_time(handle, kIntegrationTimeMs);
    if (status == TERRA_OK)
    {
        status = warmUp(handle, info.pixel_count);
    }
    if (status != TERRA_OK)
    {
        std::cerr << "Device setup or warm-up failed: " << status << '\n';
        terra_close_device(handle);
        terra_shutdown();
        return 1;
    }

    const ThroughputResult result = measureSpectrumThroughput(handle, info.pixel_count, durationMs);
    const double fps = result.elapsedMs > 0.0 ? result.frames / (result.elapsedMs / 1000.0) : 0.0;
    const double averageFrameMs = result.frames > 0 ? result.elapsedMs / result.frames : 0.0;

    std::cout << std::fixed << std::setprecision(3) << "---- Result ----\n"
              << "Duration target : " << durationMs << " ms\n"
              << "Duration actual : " << result.elapsedMs << " ms\n"
              << "Frames          : " << result.frames << '\n'
              << std::setprecision(2) << "FPS (avg)       : " << fps << '\n'
              << std::setprecision(3) << "Avg frame time  : " << averageFrameMs << " ms/frame\n"
              << "Timing error est: +/-" << result.timingErrorMs << " ms\n";

    const terra_status_t closeStatus = terra_close_device(handle);
    const terra_status_t shutdownStatus = terra_shutdown();
    return result.frames > 0 && closeStatus == TERRA_OK && shutdownStatus == TERRA_OK ? 0 : 1;
}
