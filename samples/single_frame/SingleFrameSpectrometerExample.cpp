/**
 * @file SingleFrameSpectrometerExample.cpp
 * @brief 单帧光谱仪用户示例实现。
 */
#include "SingleFrameSpectrometerExample.h"

#include <chrono>
#include <thread>
#include <utility>

SingleFrameSpectrometerExample::SingleFrameSpectrometerExample(terra::Device device) : device_(std::move(device))
{
}

terra::Status SingleFrameSpectrometerExample::initialize(double integrationTimeMs)
{
    if (integrationTimeMs <= 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    // 单帧设备共用的基础参数为积分时间。平均次数、触发延时等功能因型号而异，
    // 示例不调用它们，避免将某个型号的能力假定为所有单帧设备都支持。
    terra::Status status = terra_set_integration_time(device_.handle(), integrationTimeMs);
    if (!status)
    {
        return status;
    }

    const auto capabilities = device_.capabilities();
    if (!capabilities)
    {
        return capabilities.status();
    }

    if ((capabilities.value() & TERRA_CAP_BOARD_POWER) != 0)
    {
        status = device_.setMotherboardPower(true);
        if (!status)
        {
            return status;
        }
        motherboardPowered_ = true;
    }

    // 首帧通常包含首次缓冲区分配和设备启动开销，不计入正式测量。
    const auto warmUpSpectrum = acquireSpectrum();
    return warmUpSpectrum ? terra::Status{} : warmUpSpectrum.status();
}

terra::Result<ThroughputResult> SingleFrameSpectrometerExample::measureFrameRate(int durationMs)
{
    if (durationMs <= 0)
    {
        return terra::Result<ThroughputResult>::failure(TERRA_ERR_INVALID_PARAM);
    }

    // steady_clock 单调递增，适合测量耗时和吞吐率。
    using Clock = std::chrono::steady_clock;
    ThroughputResult result;
    const auto start = Clock::now();
    const auto deadline = start + std::chrono::milliseconds(durationMs);

    while (Clock::now() < deadline)
    {
        const auto spectrum = acquireSpectrum();
        // 只有 SDK 返回成功且像素数组非空时，才视为有效光谱帧。
        if (spectrum && !spectrum.value().empty())
        {
            ++result.frames;
        }
    }

    // 实际耗时包含所有单帧 SDK 调用时间；末帧可能越过 deadline。
    result.elapsedMs = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    if (result.frames > 0)
    {
        result.fps = result.frames / (result.elapsedMs / 1000.0);
        result.averageFrameMs = result.elapsedMs / result.frames;
    }
    return terra::Result<ThroughputResult>::success(result);
}

terra::Status SingleFrameSpectrometerExample::close()
{
    terra::Status powerStatus = TERRA_OK;
    if (motherboardPowered_ && device_.valid())
    {
        powerStatus = device_.setMotherboardPower(false);
        motherboardPowered_ = false;
    }

    const auto closeStatus = device_.close();
    return powerStatus ? closeStatus : powerStatus;
}

terra::Result<std::vector<double>> SingleFrameSpectrometerExample::acquireSpectrum() const
{
    return device_.spectrum();
}
