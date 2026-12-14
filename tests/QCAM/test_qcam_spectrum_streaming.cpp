/**
 * @file test_qcam_spectrum_streaming.cpp
 * @brief 验证QCAM网口设备的单帧采集、连续采集、动态参数更新、停止采集。
 */

#include <atomic>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "drivers/interfaces/IBufferedSpectrometer.hpp"
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
const char kRemoteIp[] = "192.168.1.10";
const char kLocalIp[] = "192.168.1.109";
const int kRemotePort = 5001;
const double kInitialIntegrationTimeMs = 1.0;
const double kUpdatedIntegrationTimeMs = 2.0;
const int kInitialFrameBufferNumber = 1;
const int kUpdatedFrameBufferNumber = 2;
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

/** QCAM连续采集实机测试，负责管理SDK和设备生命周期。 */
class QCAMSpectrumStreamingTest
{
  public:
    /** 创建未连接设备的测试对象。 */
    QCAMSpectrumStreamingTest()
        : initialized_(false), handle_(TERRA_INVALID_HANDLE), spectrometer_(nullptr), bufferedSpectrometer_(nullptr), pixelCount_(0)
    {
    }

    /** 确保测试退出时停止采集并关闭设备。 */
    ~QCAMSpectrumStreamingTest()
    {
        shutdown();
    }

    /** 初始化SDK并连接指定的QCAM网口设备。 */
    terra_status_t initialize()
    {
        std::cout << "正在连接QCAM网口设备\n";
        terra_status_t status = TERRA_OK;
        initialized_ = true;

        std::memcpy(parameter_.remote_ip, kRemoteIp, sizeof(kRemoteIp));
        std::memcpy(parameter_.local_ip, kLocalIp, sizeof(kLocalIp));
        parameter_.remote_port = kRemotePort;
        std::cout << "正在连接QCAM网口设备\n";
        status = terra_connect_net_device(&parameter_, &handle_);
        if (status != TERRA_OK)
        {
            return status;
        }

        const std::shared_ptr<terra::core::LogicalDevice> logicalDevice = terra::facade::HandleRegistry::instance().get(handle_);
        spectrometer_ = logicalDevice ? dynamic_cast<terra::driver::ISpectrometer *>(logicalDevice->driver()) : nullptr;
        bufferedSpectrometer_ = logicalDevice ? dynamic_cast<terra::driver::IBufferedSpectrometer *>(logicalDevice->driver()) : nullptr;
        if (!spectrometer_ || !bufferedSpectrometer_ || spectrometer_->deviceType() != TERRA_DEV_SPECTROMETER_NET)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }

        terra_device_info_t info = {};
        status = terra_get_device_info(handle_, &info);
        if (status != TERRA_OK || info.pixel_count <= 0)
        {
            return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
        }
        pixelCount_ = info.pixel_count;
        std::cout << "已连接QCAM: " << parameter_.remote_ip << ':' << parameter_.remote_port << "，local=" << parameter_.local_ip
                  << "，像素数=" << pixelCount_ << '\n';
        return TERRA_OK;
    }

    /** 设置连续采集开始前的积分时间、平均次数和帧缓存数。 */
    terra_status_t configureInitialParameters()
    {
        terra_status_t status = spectrometer_->setIntegrationTime(kInitialIntegrationTimeMs);
        std::cout << "设置初始积分时间，status=" << status << '\n';
        if (status == TERRA_OK)
        {
            status = spectrometer_->setAverageTimes(1);
            std::cout << "设置初始平均次数，status=" << status << '\n';
        }
        if (status == TERRA_OK)
        {
            status = bufferedSpectrometer_->setFrameBufferNumber(kInitialFrameBufferNumber);
            std::cout << "设置初始缓存帧数，status=" << status << '\n';
        }
        return status;
    }

    /** 验证单帧采集返回的像素数符合设备信息。 */
    terra_status_t acquireSingleSpectrum()
    {
        const terra_status_t tecStatus = printCcdTecState("单帧采集前");
        if (tecStatus != TERRA_OK)
        {
            return tecStatus;
        }
        std::vector<double> spectrum;
        const terra_status_t status = spectrometer_->getSpectrum(spectrum);
        if (status != TERRA_OK)
        {
            std::cerr << "单帧采集像素数失败" << '\n';
            return status;
        }
        if (static_cast<int>(spectrum.size()) != pixelCount_)
        {
            std::cerr << "单帧采集像素数失败, size = " << spectrum.size() << '\n';
            return TERRA_ERR_INVALID_RESPONSE;
        }
        std::cout << "单帧采集像素数=" << spectrum.size() << "，首像素值=" << spectrum.front() << '\n';
        return TERRA_OK;
    }

    /** 连续采集10秒；第2秒动态更新积分时间和缓存帧数 */
    terra_status_t runStreaming()
    {
        const terra_status_t tecStatus = printCcdTecState("连续采集启动前");
        if (tecStatus != TERRA_OK)
        {
            return tecStatus;
        }
        callbackCount_ = 0;
        invalidSpectrumCount_ = 0;
        terra_status_t status = spectrometer_->startSpectrumStreaming(
            [this](const std::vector<double> &spectrum)
            {
                if (static_cast<int>(spectrum.size()) != pixelCount_)
                {
                    ++invalidSpectrumCount_;
                }
                ++callbackCount_;
            });
        if (status != TERRA_OK)
        {
            return status;
        }

        std::this_thread::sleep_for(std::chrono::seconds(kUpdateDelaySeconds));
        status = spectrometer_->setIntegrationTime(kUpdatedIntegrationTimeMs);
        if (status == TERRA_OK)
        {
            status = bufferedSpectrometer_->setFrameBufferNumber(kUpdatedFrameBufferNumber);
        }

        std::this_thread::sleep_for(std::chrono::seconds(kStreamingDurationSeconds - kUpdateDelaySeconds));
        const terra_status_t stopStatus = spectrometer_->stopSpectrumStreaming();
        if (status != TERRA_OK)
        {
            return status;
        }
        if (stopStatus != TERRA_OK)
        {
            return stopStatus;
        }
        if (callbackCount_.load() <= 0 || invalidSpectrumCount_.load() != 0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        std::cout << "连续采集回调帧数=" << callbackCount_.load() << "，更新后缓存帧数=" << kUpdatedFrameBufferNumber << '\n';
        return TERRA_OK;
    }

    /** 关闭设备和SDK；允许重复调用。 */
    void shutdown()
    {
        spectrometer_ = nullptr;
        bufferedSpectrometer_ = nullptr;
        pixelCount_ = 0;
        if (initialized_)
        {
            if (handle_ != TERRA_INVALID_HANDLE)
            {
                terra_close_device(handle_);
            }
            terra_shutdown();
            handle_ = TERRA_INVALID_HANDLE;
            initialized_ = false;
        }
    }

  private:
    /** 读取并打印CCD TEC原始状态，供采集测试核对温控信息。 */
    terra_status_t printCcdTecState(const char *stage)
    {
        std::vector<uint8_t> state;
        const terra_status_t status = spectrometer_->getCcdTecState(state);
        std::cout << stage << " getCcdTecState status=" << status;
        if (status == TERRA_OK)
        {
            std::cout << ", bytes=" << state.size() << ", data=" << std::hex << std::uppercase << std::setfill('0');
            for (size_t index = 0; index < state.size(); ++index)
            {
                if (index > 0)
                {
                    std::cout << ' ';
                }
                std::cout << std::setw(2) << static_cast<int>(state[index]);
            }
            std::cout << std::dec << std::setfill(' ') << '\n';
        }
        else
        {
            std::cout << '\n';
        }
        return status;
    }

    // 标识SDK是否已初始化。
    bool initialized_;
    // 保存网口设备连接参数。
    terra_net_param_t parameter_ = {};
    // 保存SDK分配的设备句柄。
    terra_handle_t handle_;
    // 指向QCAM通用光谱仪接口，不拥有驱动生命周期。
    terra::driver::ISpectrometer *spectrometer_;
    // 指向QCAM缓存光谱仪接口，不拥有驱动生命周期。
    terra::driver::IBufferedSpectrometer *bufferedSpectrometer_;
    // 保存设备像素数，用于验证连续回调数据。
    int pixelCount_;
    // 统计连续采集回调次数。
    std::atomic<int> callbackCount_{0};
    // 统计像素数异常的连续采集回调次数。
    std::atomic<int> invalidSpectrumCount_{0};
};

} // namespace

int main()
{
    configureConsoleEncoding();
    QCAMSpectrumStreamingTest test;

    terra_status_t status = test.initialize();
    if (status == TERRA_OK)
    {
        status = test.configureInitialParameters();
    }
    if (status == TERRA_OK)
    {
        status = test.acquireSingleSpectrum();
    }
    if (status == TERRA_OK)
    {
        status = test.runStreaming();
    }
    if (status != TERRA_OK)
    {
        std::cerr << "QCAM连续采集测试失败，状态码=" << status << '\n';
        test.shutdown();
        return 1;
    }

    std::cout << "QCAM连续采集测试通过\n";
    test.shutdown();
    return 0;
}
