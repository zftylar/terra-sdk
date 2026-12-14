/**
 * @file test_godp_spectrum_streaming.cpp
 * @brief 验证GODP单帧采集、连续采集和设备I/O能够在同一FIFO中串行完成。
 */

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "drivers/spectrometer/usb/GODPSpectrometer.h"
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
const double kInitialIntegrationTimeMs = 0.0025;
const double kUpdatedIntegrationTimeMs = 0.005;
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

/** GODP连续采集实机测试，负责管理SDK和设备生命周期。 */
class GODPSpectrumStreamingTest
{
  public:
    /** 创建未连接设备的测试对象。 */
    GODPSpectrumStreamingTest() : initialized_(false), handle_(TERRA_INVALID_HANDLE), spectrometer_(nullptr), pixelCount_(0)
    {
    }

    /** 确保测试退出时停止采集并关闭设备。 */
    ~GODPSpectrumStreamingTest()
    {
        shutdown();
    }

    /** 自动初始化SDK并连接唯一的GODP USB设备，获取驱动对象。 */
    terra_status_t initialize()
    {
        terra_status_t status = TERRA_OK;
        initialized_ = true;

        terra_handle_t handles[16] = {};
        int count = 0;
        std::cerr << "initialize：连接USB设备" << std::endl;
        status = terra_connect_usb_devices(handles, &count, 16);
        std::cerr << "initialize：连接结果=" << status << "，数量=" << count << std::endl;
        if (status != TERRA_OK)
        {
            return status;
        }
        if (count != 1)
        {
            std::cerr << "需要且只能连接一台GODP设备，实际数量=" << count << '\n';
            return TERRA_ERR_DEVICE_NOT_FOUND;
        }

        handle_ = handles[0];
        terra_device_info_t info = {};
        std::cerr << "initialize：读取设备信息" << std::endl;
        status = terra_get_device_info(handle_, &info);
        std::cerr << "initialize：设备信息结果=" << status << std::endl;
        if (status != TERRA_OK || info.pixel_count <= 0)
        {
            return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
        }
        pixelCount_ = info.pixel_count;

        const std::shared_ptr<terra::core::LogicalDevice> device =
            terra::facade::HandleRegistry::instance().get(handle_);
        std::cerr << "initialize：取得GODP驱动" << std::endl;
        spectrometer_ = device ? dynamic_cast<terra::driver::GODPSpectrometer *>(device->driver()) : nullptr;
        return spectrometer_ ? TERRA_OK : TERRA_ERR_NOT_SUPPORTED;
    }

    /** 设置初始采集参数，使后续单帧和连续采集使用同一设备配置。 */
    terra_status_t configureInitialParameters()
    {
        if (!spectrometer_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }

        terra_status_t status = spectrometer_->setIntegrationTime(kInitialIntegrationTimeMs);
        if (status == TERRA_OK)
        {
            status = spectrometer_->setAverageTimes(1);
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->setFrameBufferNumber(kInitialFrameBufferNumber);
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->getCcdTecTemperature(initialCcdTecTemperature_);
        }
        return status;
    }

    /** 验证统一状态接口能够识别GODP的设备端多帧缓存并查询当前就绪状态。 */
    terra_status_t verifyUnifiedSpectrumStatus() const
    {
        int supported = 0;
        terra_status_t status = terra_spectrometer_supports_frame_buffer(handle_, &supported);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (supported != 1)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        int ready = 0;
        status = terra_spectrometer_is_spectrum_ready(handle_, &ready);
        if (status == TERRA_OK)
        {
            std::cout << "统一光谱状态：支持多缓存=" << supported << "，当前就绪=" << ready << '\n';
        }
        return status;
    }

    /** 验证getSpectrum始终使用单帧缓存语义。 */
    terra_status_t acquireSingleSpectrum()
    {
        std::vector<double> spectrum;
        const terra_status_t status = spectrometer_->getSpectrum(spectrum);
        if (status == TERRA_OK && static_cast<int>(spectrum.size()) != pixelCount_)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        if (status == TERRA_OK && spectrum.size() > 100)
        {
            std::cout << "acquireSingleSpectrum-size= " << spectrum.size() << ", 100px = " << spectrum[100] << '\n';
        }
        return status;
    }

    /** 连续采集10秒；第2秒并发提交参数设置和CCD TEC读取。 */
    terra_status_t runStreaming()
    {
        if (!spectrometer_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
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
        std::cout << "连续采集已启动\n";

        std::this_thread::sleep_for(std::chrono::seconds(kUpdateDelaySeconds));
        terra_status_t integrationStatus = TERRA_ERR_INTERNAL;
        terra_status_t tecStatus = TERRA_ERR_INTERNAL;
        float ccdTecTemperature = 0.0F;
        std::thread setter([this, &integrationStatus]()
        {
            integrationStatus = spectrometer_->setIntegrationTime(kUpdatedIntegrationTimeMs);
        });
        std::thread tecReader([this, &tecStatus, &ccdTecTemperature]()
        {
            tecStatus = spectrometer_->getCcdTecTemperature(ccdTecTemperature);
        });
        setter.join();
        tecReader.join();
        std::cout << "并发setIntegrationTime返回=" << integrationStatus
                  << "，并发getCcdTecTemperature返回=" << tecStatus
                  << "，设备温度=" << ccdTecTemperature << " ℃\n";
        if (integrationStatus != TERRA_OK || tecStatus != TERRA_OK)
        {
            return integrationStatus != TERRA_OK ? integrationStatus : tecStatus;
        }

        status = spectrometer_->setAverageTimes(1);
        std::cout << "setAverageTimes返回=" << status << '\n';
        if (status != TERRA_OK)
        {
            return status;
        }

        status = spectrometer_->setFrameBufferNumber(kUpdatedFrameBufferNumber);
        std::cout << "setFrameBufferNumber返回=" << status << '\n';
        if (status != TERRA_OK)
        {
            return status;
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

        std::cout << "连续采集回调帧数=" << callbackCount_.load() << "，设备TEC温度="
                  << ccdTecTemperature
                  << " ℃，更新后设备缓存帧数=" << kUpdatedFrameBufferNumber << '\n';
        return TERRA_OK;
    }

    /** 关闭全部设备并释放SDK资源；允许重复调用。 */
    void shutdown()
    {
        spectrometer_ = nullptr;
        handle_ = TERRA_INVALID_HANDLE;
        pixelCount_ = 0;
        if (initialized_)
        {
            terra_close_all_devices();
            terra_shutdown();
            initialized_ = false;
        }
    }

  private:
    // 标识SDK是否已经初始化。
    bool initialized_;
    // 保存SDK分配的设备句柄。
    terra_handle_t handle_;
    // 指向GODP驱动，不拥有驱动生命周期。
    terra::driver::GODPSpectrometer *spectrometer_;
    // 保存设备像素数，用于验证连续回调数据。
    int pixelCount_;
    // 连续采集前同步读取的CCD TEC温度。
    float initialCcdTecTemperature_ = 0.0F;
    // 统计连续采集回调次数。
    std::atomic<int> callbackCount_{0};
    // 统计像素数异常的连续采集回调次数。
    std::atomic<int> invalidSpectrumCount_{0};
};

} // namespace

int main()
{
    configureConsoleEncoding();
    GODPSpectrumStreamingTest test;

    std::cerr << "阶段：初始化SDK和GODP设备" << std::endl;
    terra_status_t status = test.initialize();
    std::cerr << "初始化结果=" << status << std::endl;
    if (status == TERRA_OK)
    {
        std::cerr << "阶段：设置初始采集参数" << std::endl;
        status = test.configureInitialParameters();
        std::cerr << "初始参数设置结果=" << status << std::endl;
    }
    if (status == TERRA_OK)
    {
        std::cerr << "阶段：验证统一光谱状态接口" << std::endl;
        status = test.verifyUnifiedSpectrumStatus();
        std::cerr << "统一光谱状态接口结果=" << status << std::endl;
    }
    if (status == TERRA_OK)
    {
        std::cerr << "阶段：单帧采集" << std::endl;
        status = test.acquireSingleSpectrum();
        std::cerr << "单帧采集结果=" << status << std::endl;
    }
    if (status == TERRA_OK)
    {
        std::cerr << "阶段：启动连续采集" << std::endl;
        status = test.runStreaming();
        std::cerr << "连续采集结果=" << status << std::endl;
    }
    if (status != TERRA_OK)
    {
        std::cerr << "GODP连续采集测试失败，状态码=" << status << '\n';
        test.shutdown();
        return 1;
    }

    std::cout << "GODP连续采集测试通过\n";
    test.shutdown();
    return 0;
}
