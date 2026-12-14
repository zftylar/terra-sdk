/**
 * @file test_qmhs_detect_rate.cpp
 * @brief 使用QMHS设备端帧缓存测量光谱采集帧率。
 */

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <thread>
#include <vector>

#include "drivers/spectrometer/usb/QMHSSpectrometer.h"
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
// 与C# Test.cs一致，使用0.0025毫秒积分时间进行帧率测试。
const double kIntegrationTimeMs = 0.0025;
// 与C# Test.cs保持一致，每批使用10帧设备缓存。
const int kFrameBufferNumber = 10;
// 默认连续测量10秒，也可通过第一个命令行参数指定毫秒数。
const int kDefaultDurationMs = 10 * 1000;

/** QMHS帧率测量结果。
    * cd /d D:\work\terra-sdk
        cmd /k '"C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"'
        cmake --build build --config Debug --target test_qmhs_detect_rate
        build\tests\test_qmhs_detect_rate.exe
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

/** 封装QMHS设备查找、参数配置、预热与帧率测量流程。 */
class QMHSSpectrometerFrameRateTest
{
  public:
    // 创建尚未初始化的测试对象。
    QMHSSpectrometerFrameRateTest() : initialized_(false), handle_(0), spectrometer_(nullptr), pixelCount_(0)
    {
    }

    // 确保测试退出时关闭SDK已经打开的设备。
    ~QMHSSpectrometerFrameRateTest()
    {
        shutdown();
    }

    // 自动初始化SDK并连接 USB 设备，查找唯一QMHS设备并取得其内部驱动对象。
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
            std::cerr << "Expected exactly 1 QMHS device, count=" << count << '\n';
            return TERRA_ERR_DEVICE_NOT_FOUND;
        }

        handle_ = handles[0];
        terra_device_info_t info = {};
        status = terra_get_device_info(handle_, &info);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (std::strncmp(info.model, "QMHS", 4) != 0)
        {
            std::cerr << "Detected device model is not QMHS: " << info.model << '\n';
            return TERRA_ERR_NOT_SUPPORTED;
        }
        if (info.pixel_count <= 0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        pixelCount_ = info.pixel_count;

        const std::shared_ptr<terra::core::LogicalDevice> logicalDevice = terra::facade::HandleRegistry::instance().get(handle_);
        spectrometer_ = logicalDevice ? dynamic_cast<terra::driver::QMHSSpectrometer *>(logicalDevice->driver()) : nullptr;
        if (!spectrometer_)
        {
            std::cerr << "Detected device is not a QMHSSpectrometer\n";
            return TERRA_ERR_NOT_SUPPORTED;
        }
        return TERRA_OK;
    }

    // 配置主板电源、帧缓存数量、积分时间和平均次数。
    terra_status_t configure()
    {
        if (!spectrometer_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }

        terra_status_t status = spectrometer_->setMotherboardPower(true);
        if (status == TERRA_OK)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->setFrameBufferNumber(kFrameBufferNumber);
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->setIntegrationTime(kIntegrationTimeMs);
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->setAverageTimes(1);
        }
        if (status == TERRA_OK)
        {
            status = spectrometer_->clearFrameBuffer();
        }
        return status;
    }

    // 使用单帧接口预热10次，排除首次采集和内存分配对统计结果的影响。
    terra_status_t warmUp()
    {
        for (int i = 0; i < 1000; ++i)
        {
            std::vector<double> spectrum;
            const terra_status_t status = spectrometer_->getSpectrum(spectrum);
            if (status != TERRA_OK)
            {
                std::cerr << "Warm-up getSpectrum failed at iteration " << (i + 1) << ", status=" << status << '\n';
                return status;
            }
            if (spectrum.size() != static_cast<size_t>(pixelCount_))
            {
                std::cerr << "Warm-up spectrum size mismatch at iteration " << (i + 1)
                          << ": expected=" << pixelCount_ << ", actual=" << spectrum.size() << '\n';
                return TERRA_ERR_INVALID_RESPONSE;
            }
            std::cout << "Warm-up " << (i + 1) << "/1000: pixel[0]=" << spectrum[0]
                      << ", pixel[100]=" << spectrum[100] << ", pixel[last]=" << spectrum.back() << '\n';
        }

        terra_status_t status = spectrometer_->setFrameBufferNumber(kFrameBufferNumber);
        if (status != TERRA_OK)
        {
            std::cerr << "Warm-up failed to restore frame buffer number, status=" << status << '\n';
            return status;
        }
        return spectrometer_->clearFrameBuffer();
    }

    // 在指定时间窗口内循环读取QMHS帧缓存并累计实际返回帧数。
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
            const terra_status_t status = readFrameBuffer(spectra);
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

    // 关闭设备并释放SDK资源；允许重复调用。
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
    // 读取整批缓存光谱，并由驱动内部自动等待缓存状态就绪。
    terra_status_t readFrameBuffer(std::vector<std::vector<double>> &spectra)
    {
        return spectrometer_->getSpectraFromFrameBuffer(spectra, true);
    }

    // 记录SDK是否已经成功初始化。
    bool initialized_;
    // 保存扫描得到的QMHS设备句柄。
    terra_handle_t handle_;
    // 指向句柄对应的QMHS驱动对象，不拥有其生命周期。
    terra::driver::QMHSSpectrometer *spectrometer_;
    // 保存设备有效像素数量，用于输出测试信息。
    int pixelCount_;
};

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

    QMHSSpectrometerFrameRateTest test;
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
        std::cerr << "QMHS setup or warm-up failed: " << status << '\n';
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
        std::cerr << "QMHS throughput measurement failed: " << status << '\n';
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
              << "Timing error est: +/-" << result.timingErrorMs << " ms\n"
              << std::flush;

    const int exitCode = result.frames > 0 ? 0 : 1;
    test.shutdown();
    return exitCode;
}
