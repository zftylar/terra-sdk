/**
 * @file test_detect_rate.cpp
 * @brief Measures single-frame spectrum acquisition throughput on one USB spectrometer.
 */

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>

#ifndef TERRA_DETECT_RATE_DRIVER_HEADER
#define TERRA_DETECT_RATE_DRIVER_HEADER "drivers/spectrometer/usb/RAPISpectrometer.h"
#endif

#ifndef TERRA_DETECT_RATE_DRIVER_TYPE
#define TERRA_DETECT_RATE_DRIVER_TYPE terra::driver::RAPISpectrometer
#endif

#include TERRA_DETECT_RATE_DRIVER_HEADER
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
// Test.cs uses 0.0025 seconds; the C++ SDK API uses milliseconds.
constexpr double kIntegrationTimeMs = 0.01;
constexpr int kDefaultDurationMs = 10 * 1000;

struct ThroughputResult
{
    int frames = 0;
    double elapsedMs = 0.0;
    double timingErrorMs = 0.0;
};

/**
 * 通过SDK单帧接口采集一条光谱。
 */
terra_status_t getSpectrum(terra_handle_t handle, std::vector<double> &spectrum)
{
    int length = static_cast<int>(spectrum.size());
    const auto status = terra_get_spectrum(handle, spectrum.data(), &length, nullptr);
    if (status == TERRA_OK)
    {
        spectrum.resize(static_cast<size_t>(length));
    }
    return status;
}

/**
 * 计时前先采集一帧，以排除首帧初始化耗时。
 */
terra_status_t warmUp(terra_handle_t handle, int pixelCount)
{
    std::vector<double> spectrum(static_cast<size_t>(pixelCount));
    auto status = getSpectrum(handle, spectrum);
    std::cout << "spectrum-size : " << spectrum.size();
    if (status == TERRA_OK && spectrum.size() > 100)
    {
        std::cout << ", value-100: " << spectrum[100];
    }
    std::cout << '\n';
    return status;
}

/**
 * 在指定测量时间内重复采集单帧光谱。
 */
ThroughputResult measureSpectrumThroughput(terra_handle_t handle, int pixelCount, int durationMs)
{
    using Clock = std::chrono::steady_clock;

    ThroughputResult result;
    std::vector<double> spectrum(static_cast<size_t>(pixelCount));
    const auto start = Clock::now();
    const auto deadline = start + std::chrono::milliseconds(durationMs);

    while (Clock::now() < deadline)
    {
        spectrum.resize(static_cast<size_t>(pixelCount));
        const terra_status_t status = getSpectrum(handle, spectrum);
        if (status == TERRA_OK && !spectrum.empty())
        {
            std::cout << "---- spectrum-size = " << spectrum.size();
            if (spectrum.size() > 10)
            {
                std::cout << ", value-10 = " << spectrum[10];
            }
            std::cout << " ----\n";
            ++result.frames;
        }
        else
        {
            std::cout << "---- spectrum is null\n";
        }
    }

    const auto end = Clock::now();
    result.elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
    result.timingErrorMs = 3.0 * 1000.0 * Clock::period::num / Clock::period::den;
    return result;
}

} // namespace

int main(int argc, char **argv)
{
#ifdef TERRA_DETECT_RATE_ENABLE_TIMING_LOGS
    terra_set_log_level(3);
#endif

    int durationMs = kDefaultDurationMs;
    double integrationTimeMs = kIntegrationTimeMs;
    if (argc > 1)
    {
        durationMs = std::atoi(argv[1]);
    }
    if (argc > 2)
    {
        integrationTimeMs = std::atof(argv[2]);
    }
    if (durationMs <= 0)
    {
        std::cerr << "durationMs must be > 0\n";
        return 2;
    }

    terra_handle_t handles[16]{};
    int count = 0;
    terra_status_t status = terra_connect_usb_devices(handles, &count, 16);
    if (status != TERRA_OK || count != 1)
    {
        std::cerr << "Expected exactly 1 device, status=" << status << ", count=" << count << '\n';
        terra_shutdown();
        return 1;
    }

    terra_device_info_t info{};
    status = terra_get_device_info(handles[0], &info);
    if (status != TERRA_OK || info.pixel_count <= 0)
    {
        std::cerr << "terra_get_device_info failed: " << status << '\n';
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }

    status = terra_set_integration_time(handles[0], integrationTimeMs);
    const auto logicalDevice = terra::facade::HandleRegistry::instance().get(handles[0]);
    auto *driver = logicalDevice ? dynamic_cast<TERRA_DETECT_RATE_DRIVER_TYPE *>(logicalDevice->driver()) : nullptr;
#ifdef TERRA_DETECT_RATE_ENABLE_TIMING_LOGS
    std::cout << "requested_integration_time_ms=" << integrationTimeMs << '\n';
    if (status == TERRA_OK && driver)
    {
        double actualIntegrationTimeMs = 0.0;
        const terra_status_t getIntegrationStatus = driver->getIntegrationTime(actualIntegrationTimeMs);
        std::cout << "actual_integration_time_status=" << getIntegrationStatus
                  << ", actual_integration_time_ms=" << actualIntegrationTimeMs << '\n';
    }
    if (status == TERRA_OK && driver)
    {
        status = driver->setTriggerMode(0);
        std::cout << "set_free_run_trigger_status=" << status << '\n';
    }
#endif
    if (status == TERRA_OK && driver)
    {
        status = driver->setMotherboardPower(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
#ifdef TERRA_DETECT_RATE_ENABLE_TIMING_LOGS
        if (status == TERRA_OK)
        {
            bool motherboardEnabled = false;
            const terra_status_t powerStateStatus = driver->getMotherboardPowerState(motherboardEnabled);
            std::cout << "motherboard_power_state_status=" << powerStateStatus
                      << ", enabled=" << (motherboardEnabled ? 1 : 0) << '\n';
        }
#endif
    }
    if (status == TERRA_OK)
    {
       // std::this_thread::sleep_for(std::chrono::milliseconds(500));
        status = warmUp(handles[0], info.pixel_count);
    }
    if (status != TERRA_OK)
    {
        std::cerr << "Device setup or warm-up failed: " << status << '\n';
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }

    std::cout << "---- WarmUp ----\n";
    const auto result = measureSpectrumThroughput(handles[0], info.pixel_count, durationMs);
    const double fps = result.frames / (result.elapsedMs / 1000.0);
    const double averageFrameMs = result.frames == 0 ? 0.0 : result.elapsedMs / result.frames;

    std::cout << std::fixed << std::setprecision(3) << "---- Result ----\n"
              << "Duration target : " << durationMs << " ms\n"
              << "Duration actual : " << result.elapsedMs << " ms\n"
              << "Frames          : " << result.frames << '\n'
              << "FPS (avg)       : " << std::setprecision(2) << fps << '\n'
              << std::setprecision(3) << "Avg frame time  : " << averageFrameMs << " ms/frame\n"
              << "Timing error est: +/-" << result.timingErrorMs << " ms\n";

    if (driver)
    {
        driver->setMotherboardPower(false);
    }
    const auto closeStatus = terra_close_all_devices();
    const auto shutdownStatus = terra_shutdown();
    return result.frames > 0 && closeStatus == TERRA_OK && shutdownStatus == TERRA_OK ? 0 : 1;
}
