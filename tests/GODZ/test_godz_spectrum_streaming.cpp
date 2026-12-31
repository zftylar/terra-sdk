/**
 * @file test_godz_spectrum_streaming.cpp
 * @brief 验证GODZ单设备FIFO命令串行和连续采集。
 */

#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "terra/terra.h"

namespace
{
const double kInitialIntegrationTimeMs = 8.0;
const double kUpdatedIntegrationTimeMs = 12.0;
const int kStreamingDurationSeconds = 10;
const int kUpdateDelaySeconds = 2;

/** 配置Windows控制台为UTF-8，保证中文日志正常显示。 */
void configureConsoleEncoding()
{
#ifdef _WIN32
    SetConsoleCP(CP_UTF8);
    SetConsoleOutputCP(CP_UTF8);
#endif
}

/** 保存连续采集回调校验状态。 */
struct StreamingCallbackContext
{
    int pixelCount = 0;                         // 设备实际像素数。
    std::atomic<int> callbackCount{0};          // 接收到的有效光谱回调数量。
    std::atomic<int> invalidSpectrumCount{0};   // 光谱像素数不匹配的回调数量。
};

/** 统计并校验SDK传递的连续光谱回调。 */
void onSpectrum(terra_handle_t handle, const double *spectrum, int32_t length, const terra_spectrum_processing_info_t *, void *userData)
{
    (void)handle;
    StreamingCallbackContext *context = static_cast<StreamingCallbackContext *>(userData);
    if (!context)
    {
        return;
    }
    if (!spectrum || length != context->pixelCount)
    {
        ++context->invalidSpectrumCount;
        return;
    }
    ++context->callbackCount;
}

/** 安全关闭设备和SDK，保留最先发生的错误。 */
terra_status_t shutdownSdk(terra_status_t status)
{
    const terra_status_t closeStatus = terra_close_all_devices();
    const terra_status_t shutdownStatus = terra_shutdown();
    if (status != TERRA_OK)
    {
        return status;
    }
    if (closeStatus != TERRA_OK)
    {
        return closeStatus;
    }
    return shutdownStatus;
}

} // namespace

int main()
{
    configureConsoleEncoding();
    terra_handle_t handles[16] = {};
    int count = 0;
    terra_status_t status = terra_connect_usb_devices(handles, &count, 16);
    if (status != TERRA_OK || count != 1)
    {
        std::cerr << "需要且只能连接一台GODZ设备，状态码=" << status << "，设备数量=" << count << std::endl;
        return shutdownSdk(status == TERRA_OK ? TERRA_ERR_DEVICE_NOT_FOUND : status) == TERRA_OK ? 0 : 1;
    }

    terra_device_info_t info = {};
    status = terra_get_device_info(handles[0], &info);
    if (status != TERRA_OK || info.pixel_count <= 0)
    {
        std::cerr << "获取设备信息失败，状态码=" << status << std::endl;
        return shutdownSdk(status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status) == TERRA_OK ? 0 : 1;
    }

    status = terra_set_integration_time(handles[0], kInitialIntegrationTimeMs);
    if (status == TERRA_OK)
    {
        status = terra_spectrometer_set_average_count(handles[0], 1);
    }
    if (status != TERRA_OK)
    {
        std::cerr << "设置初始采集参数失败，状态码=" << status << std::endl;
        return shutdownSdk(status) == TERRA_OK ? 0 : 1;
    }

    std::vector<double> spectrum(static_cast<size_t>(info.pixel_count));
    int spectrumLength = info.pixel_count;
    status = terra_get_spectrum(handles[0], spectrum.data(), &spectrumLength, nullptr);
    if (status != TERRA_OK || spectrumLength != info.pixel_count)
    {
        std::cerr << "单帧采集失败，状态码=" << status << "，实际像素数=" << spectrumLength << std::endl;
        return shutdownSdk(status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status) == TERRA_OK ? 0 : 1;
    }

    StreamingCallbackContext context;
    context.pixelCount = info.pixel_count;
    status = terra_start_spectrum_streaming(handles[0], onSpectrum, &context);
    if (status != TERRA_OK)
    {
        std::cerr << "启动连续采集失败，状态码=" << status << std::endl;
        return shutdownSdk(status) == TERRA_OK ? 0 : 1;
    }

    std::this_thread::sleep_for(std::chrono::seconds(kUpdateDelaySeconds));
    terra_status_t setIntegrationStatus = TERRA_ERR_INTERNAL;
    terra_status_t getTecStatus = TERRA_ERR_INTERNAL;
    float ccdTecTemperature = 0.0F;
    std::thread setter([&]()
    {
        setIntegrationStatus = terra_set_integration_time(handles[0], kUpdatedIntegrationTimeMs);
    });
    std::thread tecReader([&]()
    {
        getTecStatus = terra_spectrometer_get_ccd_tec_temperature(handles[0], &ccdTecTemperature);
    });
    setter.join();
    tecReader.join();
    std::cout << "并发setIntegrationTime返回=" << setIntegrationStatus
              << "，并发getCcdTecTemperature返回=" << getTecStatus
              << "，温度=" << ccdTecTemperature << " C" << std::endl;
    if (setIntegrationStatus != TERRA_OK || getTecStatus != TERRA_OK)
    {
        terra_stop_spectrum_streaming(handles[0]);
        const terra_status_t failedStatus = setIntegrationStatus != TERRA_OK ? setIntegrationStatus : getTecStatus;
        return shutdownSdk(failedStatus) == TERRA_OK ? 0 : 1;
    }

    double integrationTimeMs = 0.0;
    status = terra_get_integration_time(handles[0], &integrationTimeMs);
    std::cout << "getIntegrationTime返回=" << status << "，设备值=" << integrationTimeMs << " ms" << std::endl;
    if (status != TERRA_OK || integrationTimeMs <= 0.0)
    {
        terra_stop_spectrum_streaming(handles[0]);
        return shutdownSdk(status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status) == TERRA_OK ? 0 : 1;
    }

    std::this_thread::sleep_for(std::chrono::seconds(kStreamingDurationSeconds - kUpdateDelaySeconds));
    const terra_status_t stopStatus = terra_stop_spectrum_streaming(handles[0]);
    if (stopStatus != TERRA_OK || context.callbackCount.load() <= 0 || context.invalidSpectrumCount.load() != 0)
    {
        const terra_status_t failedStatus = stopStatus != TERRA_OK ? stopStatus : TERRA_ERR_INVALID_RESPONSE;
        return shutdownSdk(failedStatus) == TERRA_OK ? 0 : 1;
    }

    std::cout << "GODZ连续采集测试通过，回调帧数=" << context.callbackCount.load()
              << "，设备积分时间=" << integrationTimeMs << " ms" << std::endl;
    return shutdownSdk(TERRA_OK) == TERRA_OK ? 0 : 1;
}
