/** @file test_qcat_detect_rate.cpp
 * @brief 参照QCAM缓存采集流程测量QCAT的实际SDK吞吐帧率。
 */
#include "terra/terra.h"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <vector>
#include <algorithm>
#if defined(_WIN32)
#include <windows.h>
#endif

namespace
{
/** 打印实际加载DLL的绝对路径和修改时间，避免误认其他构建目录的版本。 */
void printLoadedSdk()
{
#if defined(_WIN32)
    HMODULE module = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCWSTR>(&terra_connect_net_device), &module))
    {
        std::cerr << "Cannot locate loaded SDK module: " << GetLastError() << '\n';
        return;
    }
    wchar_t path[32768] = {};
    const DWORD length = GetModuleFileNameW(module, path, 32768);
    WIN32_FILE_ATTRIBUTE_DATA attributes = {};
    if (length == 0 || length >= 32768 || !GetFileAttributesExW(path, GetFileExInfoStandard, &attributes))
    {
        std::cerr << "Cannot inspect loaded SDK file: " << GetLastError() << '\n';
        return;
    }
    char utf8[32768] = {};
    WideCharToMultiByte(CP_UTF8, 0, path, -1, utf8, sizeof(utf8), nullptr, nullptr);
    SYSTEMTIME time = {};
    FileTimeToSystemTime(&attributes.ftLastWriteTime, &time);
    std::cout << "SDK_DLL=" << utf8 << '\n' << "SDK_DLL_modified_UTC=" << time.wYear << '-'
              << time.wMonth << '-' << time.wDay << ' ' << time.wHour << ':' << time.wMinute << ':' << time.wSecond
              << " size=" << ((static_cast<unsigned long long>(attributes.nFileSizeHigh) << 32) | attributes.nFileSizeLow) << '\n';
#endif
}

const double INTEGRATION_MS = 0.02; // 实机测试积分时间，单位毫秒。
const int BUFFER_FRAMES = 20; // 每组返回帧数。

/** 封装TCP连接、预热和固定时间窗口的帧率测试。 */
class QCATSpectrometerFrameRateTest
{
  public:
    /** 初始化未连接状态。 */
    QCATSpectrometerFrameRateTest() : handle_(TERRA_INVALID_HANDLE), pixels_(0)
    {
    }

    /** 关闭测试设备并释放SDK资源，保留测试参数供复现。 */
    ~QCATSpectrometerFrameRateTest()
    {
        if (handle_ != TERRA_INVALID_HANDLE)
        {
            terra_close_device(handle_);
        }
        terra_shutdown();
    }

    /**
     * 连接指定设备并设置测试参数。
     * @param ip 设备IPv4地址。
     * @param port 设备TCP端口。
     * @return 连接或参数设置状态。
     */
    terra_status_t initialize(const char *ip, int port)
    {
        terra_net_param_t parameter = {};
        if (std::strlen(ip) >= sizeof(parameter.remote_ip) || port < 1 || port > 65535)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::memcpy(parameter.remote_ip, ip, std::strlen(ip) + 1);
        parameter.remote_port = port;
        // local_ip保持空字符串，验证统一网口接口自动选择TCP。
        terra_status_t status = terra_connect_net_device(&parameter, &handle_);
        if (status == TERRA_OK)
        {
            status = terra_spectrometer_get_pixel_count(handle_, &pixels_);
        }
        if (status == TERRA_OK)
        {
            status = terra_set_integration_time(handle_, INTEGRATION_MS);
        }
        double actual = 0;
        if (status == TERRA_OK)
        {
            status = terra_get_integration_time(handle_, &actual);
        }
        if (status == TERRA_OK)
        {
            double ratio = 0;
            status = terra_spectrometer_get_integration_ratio(handle_, &ratio);
            std::cout << std::setprecision(17) << "requested_integration_ms=" << INTEGRATION_MS
                      << " actual_integration_ms=" << actual << " ticks_per_ms=" << ratio << std::endl;
            if (status == TERRA_OK && (!std::isfinite(actual) || !std::isfinite(ratio) || ratio <= 0
                || std::fabs(actual - INTEGRATION_MS) > 0.5 / ratio + 1e-12))
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
        }
        if (status == TERRA_OK)
        {
            status = terra_spectrometer_set_trigger_mode(handle_, 0);
        }
        if (status == TERRA_OK)
        {
            status = terra_spectrometer_set_frame_buffer_count(handle_, BUFFER_FRAMES);
        }
        if (status == TERRA_OK && pixels_ > 0)
        {
            buffer_.resize(static_cast<size_t>(pixels_) * BUFFER_FRAMES);
        }
        std::cout << "integration_ms=" << actual << " frames_per_group=" << BUFFER_FRAMES << " pixels=" << pixels_ << '\n';
        return status;
    }

    /**
     * 预热后测量实际返回帧数，统计完整批次且不在循环内输出日志。
     * @param durationMs 测量窗口毫秒数。
     * @return 采集状态。
     */
    terra_status_t measure(int durationMs)
    {
        for (int i = 0; i < 3; ++i)
        {
            const terra_status_t status = read();
            if (status != TERRA_OK)
            {
                return status;
            }
        }
        typedef std::chrono::steady_clock Clock;
        const auto start = Clock::now();
        const auto deadline = start + std::chrono::milliseconds(durationMs);
        long long frames = 0;
        long long batches = 0;
        std::vector<double> batchTimes; // 保存完整批次耗时，统计长尾而不在循环打印。
        while (Clock::now() < deadline)
        {
            const auto batchStart = Clock::now();
            const terra_status_t status = read();
            if (status != TERRA_OK)
            {
                const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
                std::cerr << "completed_frames=" << frames << " elapsed_seconds=" << seconds
                          << " effective_fps_including_failure=" << frames / seconds << '\n';
                return status;
            }
            frames += BUFFER_FRAMES;
            batchTimes.push_back(std::chrono::duration<double, std::milli>(Clock::now() - batchStart).count());
            ++batches;
        }
        const double seconds = std::chrono::duration<double>(Clock::now() - start).count();
        std::sort(batchTimes.begin(), batchTimes.end());
        if (!batchTimes.empty())
        {
            std::cout << "batch_p50_ms=" << batchTimes[batchTimes.size() / 2]
                      << " batch_p99_ms=" << batchTimes[(batchTimes.size() - 1) * 99 / 100]
                      << " batch_max_ms=" << batchTimes.back()
                      << " batches_over_10ms=" << std::count_if(batchTimes.begin(), batchTimes.end(),
                          [](double ms) { return ms > 10; }) << '\n';
        }
        std::cout << std::fixed << std::setprecision(3) << "frames=" << frames << " batches=" << batches
                  << " seconds=" << seconds << " fps=" << frames / seconds << " batch_ms=" << seconds * 1000 / batches << '\n';
        return TERRA_OK;
    }

  private:
    /** 通过公共SDK接口读取并校验一整组光谱。 */
    terra_status_t read()
    {
        int frames = BUFFER_FRAMES;
        int pixels = pixels_;
        const terra_status_t status = terra_get_spectra_from_frame_buffer(handle_, buffer_.data(), &frames, &pixels, 1, nullptr);
        if (status != TERRA_OK)
        {
            return status;
        }
        return frames == BUFFER_FRAMES && pixels == pixels_ ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE;
    }

    terra_handle_t handle_; // SDK设备句柄。
    int pixels_; // 设备有效像素数。
    std::vector<double> buffer_; // 一组光谱输出缓冲。
};
}

/** 命令行参数依次为统计时长毫秒、IP和端口。 */
int main(int argc, char **argv)
{
    std::cout.setf(std::ios::unitbuf);
    printLoadedSdk();
    const int durationMs = argc > 1 ? std::atoi(argv[1]) : 10000;
    const char *ip = argc > 2 ? argv[2] : "192.168.1.10";
    const int port = argc > 3 ? std::atoi(argv[3]) : 5001;
    if (durationMs <= 0)
    {
        return 2;
    }
    QCATSpectrometerFrameRateTest test;
    terra_status_t status = test.initialize(ip, port);
    if (status == TERRA_OK)
    {
        status = test.measure(durationMs);
    }
    if (status != TERRA_OK)
    {
        std::cerr << "QCAT frame rate test failed: " << status << '\n';
        return 1;
    }
    return 0;
}
