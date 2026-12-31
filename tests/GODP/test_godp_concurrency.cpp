/** @file test_godp_concurrency.cpp
 * @brief 连接 GODP，验证并发采谱、读取和积分时间设置，并恢复原值。
 */
#include <terra/terra.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <mutex>
#include <thread>
#include <set>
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

// 接收光谱回调，仅统计次数。
void onSpectrum(terra_handle_t, const double *, int32_t length, const terra_spectrum_processing_info_t *, void *context)
{
    if (length > 0)
    {
        ++(*static_cast<std::atomic<int> *>(context));
    }
}
}

int main()
{
#ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
#endif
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
    if (status != TERRA_OK || std::strncmp(info.serial_number, "GODP", 4) != 0 || info.pixel_count <= 0)
    {
        std::cerr << "未找到 GODP 设备: status=" << status << " serial=" << info.serial_number << std::endl;
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }
    std::cout << "设备=" << info.serial_number << " 像素=" << info.pixel_count << std::endl;
    double original = 0;
    status = terra_get_integration_time(handle, &original);
    if (status != TERRA_OK || !std::isfinite(original) || original < 0)
    {
        std::cerr << "读取原积分时间失败: " << status << std::endl;
        terra_close_all_devices();
        terra_shutdown();
        return 1;
    }
    std::cout << "原积分时间=" << original << " ms" << std::endl;
    // 使用同一句柄测试虚拟映射的并发分配和释放，不执行激光或拉曼设备操作。
    std::mutex handlesMutex;
    std::set<terra_handle_t> generatedHandles;
    std::atomic<int> mappingErrors(0);
    std::vector<std::thread> mappingThreads;
    for (int index = 0; index < 8; ++index)
    {
        mappingThreads.emplace_back([&]()
        {
            for (int attempt = 0; attempt < 100; ++attempt)
            {
                terra_handle_t virtualHandle = TERRA_INVALID_HANDLE;
                if (terra_raman_create_system(handle, handle, &virtualHandle) != TERRA_OK)
                {
                    ++mappingErrors;
                    continue;
                }
                {
                    std::lock_guard<std::mutex> lock(handlesMutex);
                    if (!generatedHandles.insert(virtualHandle).second)
                    {
                        ++mappingErrors;
                    }
                }
                if (terra_raman_destroy_system(virtualHandle) != TERRA_OK)
                {
                    ++mappingErrors;
                }
            }
        });
    }
    for (size_t index = 0; index < mappingThreads.size(); ++index)
    {
        mappingThreads[index].join();
    }
    record("并发创建和释放组合拉曼映射", 1,
           mappingErrors == 0 && generatedHandles.size() == 800 ? TERRA_OK : TERRA_ERR_INTERNAL);
    const bool canRestoreOriginal = original > 0;
    if (!canRestoreOriginal)
    {
        std::cout << "设备原积分时间为 0，低于允许范围；测试结束后保留最后的有效测试值。" << std::endl;
    }
    status = terra_spectrometer_set_frame_buffer_count(handle, 4);
    record("设置缓存帧数", 1, status);
    if (status == TERRA_OK)
    {
        status = terra_set_integration_time(handle, 10.0);
    }
    record("初始积分时间", 1, status);
    if (status == TERRA_OK)
    {
        std::thread first([&]()
        {
            for (int i = 0; i < 5; ++i)
            {
                std::vector<double> pixels(static_cast<size_t>(info.pixel_count) * 4);
                int frameCount = 4;
                int pixelCount = info.pixel_count;
                terra_status_t result = terra_get_spectra_from_frame_buffer(handle, pixels.data(), &frameCount, &pixelCount, 1, nullptr);
                if (result == TERRA_OK && (pixelCount != info.pixel_count || frameCount != 4))
                {
                    result = TERRA_ERR_INVALID_RESPONSE;
                }
                record("缓存采谱 A", i + 1, result);
            }
        });
        std::thread second([&]()
        {
            for (int i = 0; i < 5; ++i)
            {
                std::vector<double> pixels(static_cast<size_t>(info.pixel_count) * 4);
                int frameCount = 4;
                int pixelCount = info.pixel_count;
                terra_status_t result = terra_get_spectra_from_frame_buffer(handle, pixels.data(), &frameCount, &pixelCount, 1, nullptr);
                if (result == TERRA_OK && (pixelCount != info.pixel_count || frameCount != 4))
                {
                    result = TERRA_ERR_INVALID_RESPONSE;
                }
                record("缓存采谱 B", i + 1, result);
            }
        });
        std::thread reader([&]()
        {
            for (int i = 0; i < 5; ++i)
            {
                double ms = 0;
                terra_status_t result = terra_get_integration_time(handle, &ms);
                if (result == TERRA_OK && (!std::isfinite(ms) || ms <= 0))
                {
                    result = TERRA_ERR_INVALID_RESPONSE;
                }
                record("读取积分时间", i + 1, result);
            }
        });
        std::thread writer([&]()
        {
            for (int i = 0; i < 5; ++i)
            {
                const double target = i % 2 ? 20.0 : 10.0;
                record("设置积分时间", i + 1, terra_set_integration_time(handle, target));
            }
        });
        first.join();
        second.join();
        reader.join();
        writer.join();

        std::atomic<int> callbacks(0);
        status = terra_start_spectrum_streaming(handle, onSpectrum, &callbacks);
        record("启动连续采集", 1, status);
        if (status == TERRA_OK)
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (callbacks == 0 && std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            record("接收连续采集回调", 1, callbacks > 0 ? TERRA_OK : TERRA_ERR_TIMEOUT);
            std::vector<double> pixels(static_cast<size_t>(info.pixel_count));
            int length = info.pixel_count;
            const terra_status_t conflict = terra_get_spectrum(handle, pixels.data(), &length, nullptr);
            record("连续采集期间拒绝单次采谱", 1, conflict == TERRA_ERR_STREAM_ACTIVE ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            length = info.pixel_count;
            const terra_status_t freshConflict = terra_get_fresh_spectrum(handle, pixels.data(), &length, nullptr);
            record("连续采集期间拒绝清缓存采谱", 1,
                   freshConflict == TERRA_ERR_STREAM_ACTIVE ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            terra_spectrum_stream_status_t stream{};
            const terra_status_t streamStatus = terra_get_spectrum_stream_status(handle, &stream);
            record("读取连续采集状态", 1, streamStatus == TERRA_OK && stream.running ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            record("停止连续采集", 1, terra_stop_spectrum_streaming(handle));
            const int stoppedCount = callbacks;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            record("停止后无回调", 1, callbacks == stoppedCount ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            length = info.pixel_count;
            const terra_status_t freshStatus = terra_get_fresh_spectrum(handle, pixels.data(), &length, nullptr);
            record("停止后清缓存采谱", 1,
                   freshStatus == TERRA_OK && length == info.pixel_count ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
        }
    }
    status = canRestoreOriginal ? terra_set_integration_time(handle, original) : TERRA_OK;
    if (canRestoreOriginal)
    {
        record("恢复积分时间", 1, status);
    }
    double restored = 0;
    if (status == TERRA_OK)
    {
        status = terra_get_integration_time(handle, &restored);
        const double expected = canRestoreOriginal ? original : 10.0;
        if (status == TERRA_OK && std::fabs(restored - expected) > 0.001)
        {
            status = TERRA_ERR_INVALID_RESPONSE;
        }
        record(canRestoreOriginal ? "验证积分时间恢复" : "验证当前积分时间", 1, status);
    }
    record("关闭设备", 1, terra_close_device(handle));
    record("关闭 SDK", 1, terra_shutdown());
    std::cout << "失败数=" << failures.load() << std::endl;
    return failures == 0 ? 0 : 1;
}
