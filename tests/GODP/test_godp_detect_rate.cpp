/**
 * @file test_godp_detect_rate.cpp
 * @brief 使用GODP设备端帧缓存测量光谱采集帧率。
 */

#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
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
// Test.cs中的积分时间为0.01秒，SDK接口使用毫秒。
const double kIntegrationTimeMs = 0.0025;
// Test.cs每次使用100帧设备缓存进行批量采集。
const int kFrameBufferNumber = 10;
// 默认统计10秒，与Test.cs保持一致。
const int kDefaultDurationMs = 10 * 1000;

/** 配置Windows控制台为UTF-8，保证中文日志正常显示。 */
void configureConsoleEncoding()
{
#ifdef _WIN32
    SetConsoleCP(CP_UTF8);
    SetConsoleOutputCP(CP_UTF8);
#endif
}

/** GODP帧率测试结果。
 * 编译：
    cd /d D:\work\terra-sdk
    cmd /k '"C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"'
    cmake --build build --config Debug --target test_godp_detect_rate
    build\tests\test_godp_detect_rate.exe
 */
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

/**
 * 封装GODP设备查找、参数设置、预热和帧率测量流程。
 */
class GODPSpectrometerFrameRateTest
{
  public:
    // 创建尚未初始化的测试对象。
    GODPSpectrometerFrameRateTest() : initialized_(false), handle_(0), spectrometer_(nullptr), pixelCount_(0)
    {
    }

    // 确保测试退出时关闭SDK已经打开的设备。
    ~GODPSpectrometerFrameRateTest()
    {
        shutdown();
    }

    // 自动初始化SDK并连接 USB 设备，确认其驱动类型为GODPSpectrometer。
    terra_status_t initialize()
    {
        terra_status_t status = TERRA_OK;
        initialized_ = true;

        terra_handle_t handles[16] = {};
        int count = 0;
        status = terra_connect_usb_devices(handles, &count, 16);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (count != 1)
        {
            std::cerr << "Expected exactly 1 GODP device, count=" << count << '\n';
            return TERRA_ERR_DEVICE_NOT_FOUND;
        }

        handle_ = handles[0];
        terra_device_info_t info = {};
        status = terra_get_device_info(handle_, &info);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (info.pixel_count <= 0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        pixelCount_ = info.pixel_count;

        const std::shared_ptr<terra::core::LogicalDevice> logicalDevice = terra::facade::HandleRegistry::instance().get(handle_);
        spectrometer_ = logicalDevice ? dynamic_cast<terra::driver::GODPSpectrometer *>(logicalDevice->driver()) : nullptr;
        if (!spectrometer_)
        {
            std::cerr << "Detected device is not a GODPSpectrometer\n";
            return TERRA_ERR_NOT_SUPPORTED;
        }
        return TERRA_OK;
    }

    // 按Test.cs配置积分时间、平均次数和设备帧缓存数量。
    terra_status_t configure()
    {
        if (!spectrometer_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }

        bool supportsMotherboardControl = false;
        terra_status_t status = spectrometer_->isSupportMotherboardControl(supportsMotherboardControl);
        std::cout << "主板控制支持状态，status=" << status << "，supported=" << (supportsMotherboardControl ? 1 : 0) << '\n';

        bool motherboardPowered = false;
        if (status == TERRA_OK)
        {
            status = spectrometer_->getMotherboardPowerState(motherboardPowered);
            std::cout << "主板电源状态，status=" << status << "，powered=" << (motherboardPowered ? 1 : 0) << '\n';
        }

        // 与C#测试流程一致：先使用打开设备时默认的一帧缓存完成一次单帧采集，确保设备进入采集状态。
        std::vector<double> initialSpectrum;
        status = spectrometer_->getSpectrum(initialSpectrum);
        std::cout << "初始单帧采集，status=" << status << "，像素数=" << initialSpectrum.size() << '\n';
        if (status != TERRA_OK)
        {
            return status;
        }

        // GODP驱动在打开设备时已按设备实际支持能力完成主板初始化，测试不重复发送主板上电命令。
        status = spectrometer_->setFrameBufferNumber(kFrameBufferNumber);
        std::cout << "设置缓存帧数，status=" << status << '\n';
        if (status == TERRA_OK)
        {
            status = spectrometer_->setIntegrationTime(kIntegrationTimeMs);
            std::cout << "设置积分时间，status=" << status << '\n';
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->setAverageTimes(1);
            std::cout << "设置平均次数，status=" << status << '\n';
        }
        // C#设备初始化会在设置缓存帧数后清缓存，从一个完整采集周期开始。
        if (status == TERRA_OK)
        {
            status = spectrometer_->clearFrameBuffer();
            std::cout << "清空缓存，status=" << status << '\n';
        }
        return status;
    }

    // 预先读取一批缓存，排除首次分配及设备初始化对短时间测量的影响。
    terra_status_t warmUp()
    {
        std::vector<std::vector<double>> spectra;
        const terra_status_t status = waitAndReadBuffer(spectra);
        std::cout << "预热读取，status=" << status << "，帧数=" << spectra.size() << '\n';
        return status;
    }

    // 在指定时间窗口内循环读取GODP帧缓存并累计实际返回帧数。
    terra_status_t measure(int durationMs, ThroughputResult &result)
    {
        if (!spectrometer_ || durationMs <= 0)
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
            const terra_status_t status = waitAndReadBuffer(spectra);
            if (status != TERRA_OK)
            {
                return status;
            }
            if (!spectra.empty())
            {
                result.frames += static_cast<long long>(spectra.size());
                ++result.bufferReads;
                std::cout << "---- " << spectra[0][100] << ", " << spectra[1][100] << ", " << spectra[2][100] << ", " << spectra.size() << " ----\n";
            }
        }

        const Clock::time_point end = Clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(end - start).count();
        result.timingErrorMs = 3.0 * 1000.0 * Clock::period::num / Clock::period::den;
        return TERRA_OK;
    }

    // 关闭全部设备并释放SDK资源；允许重复调用。
    void shutdown()
    {
        if (spectrometer_ && spectrometer_->isOpen())
        {
            spectrometer_->setMotherboardPower(false);
        }
        spectrometer_ = nullptr;
        handle_ = 0;
        pixelCount_ = 0;
        if (initialized_)
        {
            terra_close_all_devices();
            terra_shutdown();
            initialized_ = false;
        }
    }

    // 返回当前测试设备的有效像素数量。
    int pixelCount() const
    {
        return pixelCount_;
    }

  private:
    // 读取整批缓存光谱，并由驱动内部自动检查缓存状态。
    terra_status_t waitAndReadBuffer(std::vector<std::vector<double>> &spectra)
    {
        bool complete = false;
        int frameCount = 0;
        const terra_status_t checkStatus = spectrometer_->checkFrameBuffer(complete, frameCount);
        std::cout << "缓存状态，status=" << checkStatus << "，complete=" << (complete ? 1 : 0)
                  << "，frameCount=" << frameCount << '\n';
        if (checkStatus != TERRA_OK)
        {
            return checkStatus;
        }
        return spectrometer_->getSpectraFromFrameBuffer(spectra, true);
    }

    // 记录SDK是否已经成功初始化。
    bool initialized_;
    // 保存扫描得到的GODP设备句柄。
    terra_handle_t handle_;
    // 指向句柄对应的独立GODP驱动对象，不拥有其生命周期。
    terra::driver::GODPSpectrometer *spectrometer_;
    // 保存设备有效像素数量，用于输出测试信息。
    int pixelCount_;
};

} // namespace

int main(int argc, char **argv)
{
    configureConsoleEncoding();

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

    GODPSpectrometerFrameRateTest test;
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
        std::cerr << "GODP setup or warm-up failed: " << status << '\n';
        test.shutdown();
        return 1;
    }

    std::cout << "---- WarmUp ----\n"
              << "Pixel count     : " << test.pixelCount() << '\n'
              << "Integration time: " << kIntegrationTimeMs << " ms\n"
              << "Frames/buffer   : " << kFrameBufferNumber << '\n';

    ThroughputResult result;
    status = test.measure(durationMs, result);
    if (status != TERRA_OK)
    {
        std::cerr << "GODP throughput measurement failed: " << status << '\n';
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
