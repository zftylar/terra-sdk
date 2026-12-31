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
#define TERRA_DETECT_RATE_DRIVER_HEADER "drivers/spectrometer/usb/GODZSpectrometer.h"
#endif

#ifndef TERRA_DETECT_RATE_DRIVER_TYPE
#define TERRA_DETECT_RATE_DRIVER_TYPE terra::driver::GODZSpectrometer
#endif

#include TERRA_DETECT_RATE_DRIVER_HEADER
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
// Test.cs uses 0.0025 seconds; the C++ SDK API uses milliseconds.
constexpr double kIntegrationTimeMs = 8;
constexpr int kDefaultDurationMs = 50 * 1000;

struct ThroughputResult
{
    int frames = 0;
    double elapsedMs = 0.0;
    double timingErrorMs = 0.0;
};

/**
 * Acquires one spectrum through the SDK single-frame API.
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
 * Acquires one frame before timing to exclude first-frame initialization cost.
 */
terra_status_t warmUp(terra_handle_t handle, int pixelCount)
{
    std::vector<double> spectrum(static_cast<size_t>(pixelCount));
    auto status = getSpectrum(handle, spectrum);
    std::cout << "spectrum-size : " << spectrum.size() << ", value-100: " << spectrum[100] << '\n';
    return status;
}

/**
 * Repeatedly acquires single spectra during the requested measurement window.
 */
ThroughputResult measureSpectrumThroughput(terra_handle_t handle, int pixelCount, int durationMs)
{
    using Clock = std::chrono::steady_clock;

    ThroughputResult result;
    std::vector<double> spectrum(static_cast<size_t>(pixelCount));


    terra_spectrometer_set_ccd_tec_enabled(handle, 1);
    const auto start = Clock::now();
    const auto deadline = start + std::chrono::milliseconds(durationMs);

    while (Clock::now() < deadline)
    {
        spectrum.resize(static_cast<size_t>(pixelCount));
        if (getSpectrum(handle, spectrum) == TERRA_OK && !spectrum.empty())
        {
            std::cout << "---- spectrum = " << spectrum[10] <<" ----\n";
            ++result.frames;
        }

        // 在开始采谱前读取一次设备当前的CCD TEC温度，不计入帧率计时。
        float ccdTecTemperature = 0.0F;
        const terra_status_t tecStatus =
            terra_spectrometer_get_ccd_tec_temperature(handle, &ccdTecTemperature);
        if (tecStatus == TERRA_OK)
        {
            std::cout << "CCD TEC temperature: " << std::fixed << std::setprecision(2) << ccdTecTemperature << " C\n";
        }
        else
        {
            std::cout << "CCD TEC temperature read failed, status=" << tecStatus << '\n';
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
    int durationMs = kDefaultDurationMs;
    if (argc > 1)
    {
        durationMs = std::atoi(argv[1]);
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

    status = terra_set_integration_time(handles[0], kIntegrationTimeMs);
    const auto logicalDevice = terra::facade::HandleRegistry::instance().get(handles[0]);
    auto *driver = logicalDevice ? dynamic_cast<TERRA_DETECT_RATE_DRIVER_TYPE *>(logicalDevice->driver()) : nullptr;
    if (status == TERRA_OK && driver)
    {
        status = driver->setMotherboardPower(true);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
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
