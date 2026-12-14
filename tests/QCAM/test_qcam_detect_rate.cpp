/**
 * @file test_qcam_detect_rate.cpp
 * @brief 使用QCAM设备端帧缓存测量网口光谱采集帧率。
 */

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "drivers/interfaces/IBufferedSpectrometer.hpp"
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
// 当前QCAM实机的默认远端IP地址；可通过测试代码中的常量统一修改。
const char kRemoteIp[] = "192.168.1.10";
// 当前PC用于接收QCAM UDP数据的本地IP地址。
const char kLocalIp[] = "192.168.1.109";
// QCAM网口设备的UDP服务端口。
const int kRemotePort = 5001;
// 每次读取时请求的设备端缓存帧数，与GODP帧率测试保持一致。
const int kFrameBufferNumber = 10;
// 仅周期性输出批次信息，避免控制台IO明显影响高帧率测试结果。
const int kLogIntervalBufferReads = 1000;
// 默认统计10秒，也可通过第一个命令行参数指定统计时长，单位毫秒。
const int kDefaultDurationMs = 10 * 1000;

/** 配置Windows控制台为UTF-8，保证中文日志正常显示。 */
void configureConsoleEncoding()
{
#ifdef _WIN32
    SetConsoleCP(CP_UTF8);
    SetConsoleOutputCP(CP_UTF8);
#endif
}

/** QCAM帧率测试结果。 */
struct ThroughputResult
{
    // 测量窗口内成功读取的总帧数。
    long long frames;
    // 实际测量时间，单位为毫秒。
    double elapsedMs;
    // 稳态时钟的理论量化误差，单位为毫秒。
    double timingErrorMs;
    // 成功读取的缓存批次数。
    int bufferReads;

    ThroughputResult() : frames(0), elapsedMs(0.0), timingErrorMs(0.0), bufferReads(0)
    {
    }
};

/** 封装QCAM网口设备连接、参数设置、预热和帧率测量流程。 */
class QCAMSpectrometerFrameRateTest
{
  public:
    /** 创建尚未连接设备的帧率测试对象。 */
    QCAMSpectrometerFrameRateTest()
        : initialized_(false), handle_(TERRA_INVALID_HANDLE), spectrometer_(nullptr), bufferedSpectrometer_(nullptr), pixelCount_(0),
          integrationTimeMs_(0.0)
    {
    }

    /** 确保测试退出时关闭已连接的设备并释放SDK资源。 */
    ~QCAMSpectrometerFrameRateTest()
    {
        shutdown();
    }

    /** 自动初始化SDK并连接固定地址的QCAM网口设备，取得缓存光谱仪接口。 */
    terra_status_t initialize()
    {
        terra_status_t status = TERRA_OK;
        initialized_ = true;

        std::memcpy(parameter_.remote_ip, kRemoteIp, sizeof(kRemoteIp));
        std::memcpy(parameter_.local_ip, kLocalIp, sizeof(kLocalIp));
        parameter_.remote_port = kRemotePort;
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

    /** 设置该QCAM子型号支持的最小积分时间、单次平均和设备端缓存帧数。 */
    terra_status_t configure()
    {
        if (!spectrometer_ || !bufferedSpectrometer_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }

        double maximumIntegrationTimeMs = 0.0;
        lastOperation_ = "terra_get_min_integration_time_ms";
        terra_status_t status = terra_get_min_integration_time_ms(handle_, &integrationTimeMs_);
        if (status == TERRA_OK)
        {
            lastOperation_ = "terra_get_max_integration_time_ms";
            status = terra_get_max_integration_time_ms(handle_, &maximumIntegrationTimeMs);
        }
        if (status == TERRA_OK && (integrationTimeMs_ <= 0.0 || maximumIntegrationTimeMs < integrationTimeMs_))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        if (status == TERRA_OK)
        {
            lastOperation_ = "setIntegrationTime";
            status = spectrometer_->setIntegrationTime(integrationTimeMs_);
        }
        if (status == TERRA_OK)
        {
            lastOperation_ = "setAverageTimes";
            status = spectrometer_->setAverageTimes(1);
        }
        if (status == TERRA_OK)
        {
            lastOperation_ = "setFrameBufferNumber";
            status = bufferedSpectrometer_->setFrameBufferNumber(kFrameBufferNumber);
        }
        if (status == TERRA_OK)
        {
            lastOperation_ = "clearFrameBuffer";
            status = bufferedSpectrometer_->clearFrameBuffer();
        }
        return status;
    }

    /** 预先读取一批缓存，排除首次网络通信和设备初始化对统计结果的影响。 */
    terra_status_t warmUp()
    {
        std::vector<std::vector<double>> spectra;
        lastOperation_ = "getSpectraFromFrameBuffer";
        const terra_status_t status = readFrameBuffer(spectra);
        if (status != TERRA_OK || spectra.empty())
        {
            return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
        }
        return TERRA_OK;
    }

    /** 在指定时间窗口内读取QCAM设备端帧缓存并累计实际返回的帧数。 */
    terra_status_t measure(int durationMs, ThroughputResult &result)
    {
        if (!bufferedSpectrometer_ || durationMs <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        typedef std::chrono::steady_clock Clock;
        result = ThroughputResult();
        const Clock::time_point start = Clock::now();
        const Clock::time_point deadline = start + std::chrono::milliseconds(durationMs);
        while (Clock::now() < deadline)
        {
            std::vector<std::vector<double>> spectra;
            const terra_status_t status = readFrameBuffer(spectra);
            if (status != TERRA_OK)
            {
                return status;
            }
            if (spectra.empty())
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
            if (spectra[0].empty())
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }

            result.frames += static_cast<long long>(spectra.size());
            ++result.bufferReads;
            if (result.bufferReads <= 3 || result.bufferReads % kLogIntervalBufferReads == 0)
            {
                const size_t sampleIndex = spectra[0].size() > 100 ? 100 : 0;
                std::cout << "---- batch=" << result.bufferReads << ", first=" << spectra[0][sampleIndex]
                          << ", frames=" << spectra.size() << " ----\n";
            }
        }

        const Clock::time_point end = Clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
        result.timingErrorMs = 3.0 * 1000.0 * Clock::period::num / Clock::period::den;
        return TERRA_OK;
    }

    /** 关闭设备并释放SDK资源；允许重复调用。 */
    void shutdown()
    {
        spectrometer_ = nullptr;
        bufferedSpectrometer_ = nullptr;
        pixelCount_ = 0;
        integrationTimeMs_ = 0.0;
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

    /** 返回当前设备的有效像素数量。 */
    int pixelCount() const
    {
        return pixelCount_;
    }

    /** 返回本次测试使用的最小积分时间，单位毫秒。 */
    double integrationTimeMs() const
    {
        return integrationTimeMs_;
    }

    /** 返回最近一次设备操作名称，用于定位测试失败阶段。 */
    const std::string &lastOperation() const
    {
        return lastOperation_;
    }

  private:
    /** 读取一批设备端缓存光谱，并等待设备报告缓存就绪。 */
    terra_status_t readFrameBuffer(std::vector<std::vector<double>> &spectra)
    {
        return bufferedSpectrometer_->getSpectraFromFrameBuffer(spectra, true);
    }

    // 标识SDK是否已成功初始化。
    bool initialized_;
    // 保存QCAM网口连接参数。
    terra_net_param_t parameter_ = {};
    // 保存SDK分配的设备句柄。
    terra_handle_t handle_;
    // 指向QCAM通用光谱仪接口，不拥有驱动生命周期。
    terra::driver::ISpectrometer *spectrometer_;
    // 指向QCAM缓存光谱仪接口，不拥有驱动生命周期。
    terra::driver::IBufferedSpectrometer *bufferedSpectrometer_;
    // 保存设备有效像素数量，用于输出测试信息。
    int pixelCount_;
    // 保存当前QCAM子型号支持的最小积分时间，单位毫秒。
    double integrationTimeMs_;
    // 保存最近一次调用的设备接口名称，便于输出准确失败位置。
    std::string lastOperation_;
};

} // namespace

int main(int argc, char **argv)
{
    configureConsoleEncoding();
    std::cout.setf(std::ios::unitbuf);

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

    QCAMSpectrometerFrameRateTest test;
    terra_status_t status = test.initialize();
    if (status == TERRA_OK)
    {
        status = test.configure();
    }
    if (status == TERRA_OK)
    {
        status = test.warmUp();
    }
    if (status != TERRA_OK)
    {
        std::cerr << "QCAM setup or warm-up failed at " << test.lastOperation() << ": " << status << '\n';
        test.shutdown();
        return 1;
    }

    std::cout << "---- WarmUp ----\n"
              << "Pixel count     : " << test.pixelCount() << '\n'
              << "Integration time: " << test.integrationTimeMs() << " ms\n"
              << "Frames/buffer   : " << kFrameBufferNumber << '\n';

    ThroughputResult result;
    status = test.measure(durationMs, result);
    if (status != TERRA_OK)
    {
        std::cerr << "QCAM throughput measurement failed: " << status << '\n';
        test.shutdown();
        return 1;
    }

    const double fps = result.elapsedMs > 0.0 ? result.frames / (result.elapsedMs / 1000.0) : 0.0;
    const double averageFrameMs = result.frames > 0 ? result.elapsedMs / result.frames : 0.0;
    std::cout << std::fixed << std::setprecision(3) << "---- Result ----\n"
              << "Duration target : " << durationMs << " ms\n"
              << "Duration actual : " << result.elapsedMs << " ms\n"
              << "Buffer reads    : " << result.bufferReads << '\n'
              << "Frames          : " << result.frames << '\n'
              << "FPS (avg)       : " << std::setprecision(2) << fps << '\n'
              << std::setprecision(3) << "Avg frame time  : " << averageFrameMs << " ms/frame\n"
              << "Timing error est: +/-" << result.timingErrorMs << " ms\n";
    const int exitCode = result.frames > 0 ? 0 : 1;
    test.shutdown();
    return exitCode;
}
