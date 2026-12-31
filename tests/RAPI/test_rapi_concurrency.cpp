/** @file test_rapi_concurrency.cpp
 * @brief 连接 RAPI，逐帧设置 1.4 ms 积分时间，检查第 100 点强度并恢复原值。
 */
#include <terra/terra.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#endif

namespace
{
std::mutex outputMutex;
std::atomic<int> failures(0);

// 输出各线程的状态并统计失败次数。
void record(const char *operation, int iteration, terra_status_t status)
{
    std::lock_guard<std::mutex> lock(outputMutex);
    std::cout << (status == TERRA_OK ? "[PASS] " : "[FAIL] ") << operation << " #" << iteration << " status=" << status << std::endl;
    if (status != TERRA_OK)
    {
        ++failures;
    }
}


}

int main(int argc, char **argv)
{
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
    // 开启 SDK DEBUG 日志，记录全部等级信息到当前工作目录的 logs/terra.log。
    terra_set_log_level(4);
    terra_handle_t handles[16] = {};
    int count = 0;
    terra_status_t status = terra_connect_usb_devices(handles, &count, 16);
    if (status != TERRA_OK || count != 1)
    {
        std::cerr << "连接失败或设备数量不为1: status=" << status << " count=" << count << std::endl;
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }
    const terra_handle_t handle = handles[0];
    terra_device_info_t info{};
    status = terra_get_device_info(handle, &info);
    if (status != TERRA_OK || (argc != 2 || std::strcmp(info.serial_number, argv[1]) != 0) || info.pixel_count <= 0)
    {
        std::cerr << "未找到 RAPI 设备: status=" << status << " serial=" << info.serial_number << std::endl;
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }
    std::cout << "设备=" << info.serial_number << " 像素=" << info.pixel_count << std::endl;
    double original = 0;
    status = terra_get_integration_time(handle, &original);
    if (status != TERRA_OK || !std::isfinite(original) || original <= 0)
    {
        std::cerr << "读取原积分时间失败: " << status << std::endl;
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }
    std::cout << "原积分时间=" << original << " ms" << std::endl;
    const double integrationMs = 1.4; // 每次采集前重新设置的积分时间。
    const size_t observedIndex = 99; // 第 100 个光谱点，使用从零开始的下标。
    const double minimumIntensity = 3300.0; // 第 100 点允许的强度下限。
    const double maximumIntensity = 6000.0; // 第 100 点允许的强度上限。
    record("初始积分时间", 1, terra_set_integration_time(handle, integrationMs));
    record("设置自由运行", 1, terra_spectrometer_set_trigger_mode(handle, 0));
    record("设置平均次数", 1, terra_spectrometer_set_average_count(handle, 1));
    // 与 C# 对比测试统一为五分钟；异常点只计数，不提前停止。
    const auto testStart = std::chrono::steady_clock::now();
    int iteration = 0;
    int anomalies = 0;
    while (std::chrono::steady_clock::now() - testStart < std::chrono::minutes(5) && failures == 0)
    {
        ++iteration;
        // 每次采集前设置积分时间，然后读取光谱。
        status = terra_set_integration_time(handle, integrationMs);
       // record("设置积分时间 1.4 ms", iteration, status);
        if (status != TERRA_OK)
        {
            break;
        }
        std::vector<double> pixels(static_cast<size_t>(info.pixel_count));
        int length = info.pixel_count;
        status = terra_get_spectrum(handle, pixels.data(), &length, nullptr);
        if (status == TERRA_OK && (length != info.pixel_count || pixels.size() <= observedIndex))
        {
            status = TERRA_ERR_INVALID_RESPONSE;
        }
       // record("采集光谱", iteration, status);
        if (status != TERRA_OK)
        {
            break;
        }
        const double intensity = pixels[observedIndex];
        //std::cout << "第100点 #" << iteration << " value=" << intensity << std::endl;
        if (!std::isfinite(intensity) || intensity < minimumIntensity || intensity > maximumIntensity)
        {
            ++anomalies;
            std::cout << "ANOMALY sample=" << iteration << " point100=" << intensity << std::endl;
        }
    }
    std::cout << "SUMMARY samples=" << iteration << " anomalies=" << anomalies << std::endl;
    status = terra_set_integration_time(handle, original);
    record("恢复积分时间", 1, status);
    double restored = 0;
    if (status == TERRA_OK)
    {
        status = terra_get_integration_time(handle, &restored);
        if (status == TERRA_OK && std::fabs(restored - original) > 0.001)
        {
            status = TERRA_ERR_INVALID_RESPONSE;
        }
        record("验证积分时间恢复", 1, status);
    }
    record("关闭设备", 1, terra_close_device(handle));
    record("关闭 SDK", 1, terra_shutdown());
    std::cout << "失败数=" << failures.load() << std::endl;
    return failures == 0 ? 0 : 1;
}
