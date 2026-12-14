/**
 * @file main.cpp
 * @brief 演示如何使用公开 C++ SDK 扫描单帧光谱仪并测量采集帧率。
 */
#include "SingleFrameSpectrometerExample.h"

#include <cstdlib>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <utility>
#include <thread>

namespace
{
/** 用户未传入命令行参数时，默认测量 10 秒。 */
constexpr int kDefaultDurationMs = 10 * 1000;

/**
 * 判断设备是否可能为光谱仪；最终通过帧缓存能力判断是否适用于本示例。
 *
 * 拉曼一体机也实现光谱仪接口，因此纳入候选。独立激光器不会进入后续判断。
 */
bool isSpectrometerDevice(const terra_device_info_t &info)
{
    return info.type == TERRA_DEV_SPECTROMETER_USB || info.type == TERRA_DEV_SPECTROMETER_NET
        || info.type == TERRA_DEV_RAMAN_USB;
}
} // namespace

/**
 * @brief 执行单帧采谱测试，并在返回前释放设备和 SDK 资源。
 * @param argc 命令行参数个数。
 * @param argv 命令行参数列表。
 * @return 测试退出码。
 */
int runSample(int argc, char **argv)
{
    // 连接前启用 INFO 日志，记录 USB 枚举、设备连接及失败原因。
    terra_set_log_level(3);
    // 第一个可选参数表示帧率测量时间，例如 2000 表示测量 2 秒。
    const int durationMs = argc > 1 ? std::atoi(argv[1]) : kDefaultDurationMs;
    if (durationMs <= 0)
    {
        std::cerr << "Usage: example_single_frame_spectrometer [duration_ms]\n";
        return 2;
    }

    // Sdk 是进程级 RAII 对象；连接设备时由 SDK 自动初始化，析构时调用 terra_shutdown。
    auto sdkResult = terra::Sdk::create();
    if (!sdkResult)
    {
        std::cerr << "SDK initialization failed: " << sdkResult.status().message() << '\n';
        return 1;
    }
    // Sdk 和 Device 都是 move-only 类型，需要显式转移 Result 中的所有权。
    auto sdk = std::move(sdkResult.value());

    // connectUsbDevices() 返回已经打开的设备对象。设备对象析构时会自动关闭对应句柄。
    auto connectResult = sdk.connectUsbDevices();
    if (!connectResult)
    {
        std::cerr << "USB device connection failed: " << connectResult.status().message() << '\n';
        return 1;
    }
    auto devices = std::move(connectResult.value());

    for (auto &device : devices)
    {
        // 读取公共设备信息并跳过非光谱仪设备，不接触任何内部驱动类型。
        const auto infoResult = device.info();
        if (!infoResult || !isSpectrometerDevice(infoResult.value()))
        {
            continue;
        }

        int supportsFrameBuffer = 0;
        const terra_status_t supportStatus =
            terra_spectrometer_supports_frame_buffer(device.handle(), &supportsFrameBuffer);
        if (supportStatus != TERRA_OK || supportsFrameBuffer != 0)
        {
            continue;
        }

        const auto &info = infoResult.value();
        std::cout << "Single-frame spectrometer found\n"
                  << "  Serial : " << info.serial_number << '\n'
                  << "  Pixels : " << info.pixel_count << '\n';

        // 将匹配设备的所有权交给单帧示例类；原 device 随后处于无句柄状态。
        SingleFrameSpectrometerExample example(std::move(device));
        // initialize() 包含积分时间设置、按能力上电和首帧预热。
        auto status = example.initialize();
        if (!status)
        {
            std::cerr << "Device initialization failed: " << status.message() << '\n';
            example.close();
            return 1;
        }

        // 正式帧率统计只计算成功返回且数据非空的单帧光谱。
        const auto result = example.measureFrameRate(durationMs);
        if (!result)
        {
            std::cerr << "Acquisition failed: " << result.status().message() << '\n';
            example.close();
            return 1;
        }

        const auto &rate = result.value();
        std::cout << std::fixed << std::setprecision(3) << "---- Frame-rate result ----\n"
                  << "Duration target : " << durationMs << " ms\n"
                  << "Duration actual : " << rate.elapsedMs << " ms\n"
                  << "Frames          : " << rate.frames << '\n'
                  << std::setprecision(2) << "FPS (average)   : " << rate.fps << '\n'
                  << std::setprecision(3) << "Average frame   : " << rate.averageFrameMs << " ms/frame\n";

        // 显式关闭便于向用户报告关闭错误；即使省略，RAII 仍会释放设备。
        status = example.close();
        return status ? 0 : 1;
    }

    std::cerr << "No single-frame spectrometer was found.\n";
    return 1;
}

/**
 * @brief 执行测试后等待完整十秒，便于查看控制台结果。
 * @param argc 命令行参数个数。
 * @param argv 命令行参数列表。
 * @return 测试退出码。
 */
int main(int argc, char **argv)
{
    const int exitCode = runSample(argc, argv);
    std::cout << "Program finished. Exiting in 10 seconds..." << std::endl;
    std::this_thread::sleep_for(std::chrono::seconds(10));
    return exitCode;
}
