/**
 * @file main.cpp
 * @brief 测试 QCAM、QMHS 或 GODP 多帧缓存光谱仪的单次及连续采集。
 *
 * 通过命令行指定 QCAM 网口地址，或扫描 QMHS/GODP USB 多帧缓存光谱仪。
 */
#include <terra/terra.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace
{
constexpr int kIntegrationTimeMs = 10;
constexpr int kAverageCount = 1;
constexpr int kFrameBufferCount = 10;
constexpr int kStreamDurationSeconds = 10;
constexpr int kMaxUsbDevices = 16;

// 用户传入的 QCAM 网口连接参数。
struct QcamConnectionParameters
{
    // QCAM 设备所在的 IPv4 地址。
    std::string remoteIp;
    // QCAM UDP 服务端口。
    int remotePort = 0;
    // 运行 SDK 的 Linux 主机同网段 IPv4 地址。
    std::string localIp;
};

struct Session
{
    terra_handle_t handle = TERRA_INVALID_HANDLE;
    std::vector<terra_handle_t> openedHandles;
    bool streaming = false;

    // 释放已启动的采集、设备句柄和 SDK 资源，确保失败路径也能清理。
    terra_status_t close()
    {
        terra_status_t result = TERRA_OK;
        if (streaming && handle != TERRA_INVALID_HANDLE)
        {
            const terra_status_t status = terra_stop_spectrum_streaming(handle);
            streaming = false;
            if (status != TERRA_OK)
            {
                result = status;
            }
        }

        for (terra_handle_t openedHandle : openedHandles)
        {
            const terra_status_t status = terra_close_device(openedHandle);
            if (status != TERRA_OK && result == TERRA_OK)
            {
                result = status;
            }
        }
        openedHandles.clear();
        handle = TERRA_INVALID_HANDLE;

        const terra_status_t shutdownStatus = terra_shutdown();
        if (shutdownStatus != TERRA_OK && result == TERRA_OK)
        {
            result = shutdownStatus;
        }
        return result;
    }

    // 对所有提前返回路径执行兜底清理。
    ~Session()
    {
        if (!openedHandles.empty() || streaming)
        {
            close();
        }
    }
};

struct StreamStats
{
    std::atomic<int> frameCount{0};
    std::atomic<int> lastPixelCount{0};
    std::atomic<int> invalidFrameCount{0};
};

// 输出 SDK 错误文本，便于区分连接、参数和设备协议错误。
bool checkStatus(const char *operation, terra_status_t status)
{
    if (status == TERRA_OK)
    {
        std::cout << "[PASS] " << operation << '\n';
        return true;
    }

    char message[128] = {};
    terra_get_error_string(status, message, static_cast<int>(sizeof(message)));
    std::cerr << "[FAIL] " << operation << " (status=" << status << ", " << message << ")\n";
    return false;
}

// 统计连续采集回调，不在设备回调线程中打印或执行耗时操作。
void onSpectrum(terra_handle_t handle, const double *data, int32_t length, const terra_spectrum_processing_info_t *, void *userData)
{
    (void)handle;
    StreamStats *stats = static_cast<StreamStats *>(userData);
    if (stats == nullptr || data == nullptr || length <= 0)
    {
        if (stats != nullptr)
        {
            stats->invalidFrameCount.fetch_add(1);
        }
        return;
    }
    stats->lastPixelCount.store(static_cast<int>(length));
    stats->frameCount.fetch_add(1);
}

// 将定长设备型号安全转换为字符串。
std::string getModelName(const terra_device_info_t &info)
{
    const char *end = std::find(info.model, info.model + sizeof(info.model), '\0');
    std::string model(info.model, end);
    std::transform(model.begin(), model.end(), model.begin(), [](unsigned char value) {
        return static_cast<char>(std::toupper(value));
    });
    return model;
}

// 使用用户明确提供的网络参数连接 QCAM，避免在示例代码中固化部署环境的 IP。
bool connectQcam(Session &session, const QcamConnectionParameters &connection)
{
    terra_net_param_t parameters{};
    std::snprintf(parameters.remote_ip, sizeof(parameters.remote_ip), "%s", connection.remoteIp.c_str());
    std::snprintf(parameters.local_ip, sizeof(parameters.local_ip), "%s", connection.localIp.c_str());
    parameters.remote_port = connection.remotePort;

    if (!checkStatus("terra_connect_net_device()", terra_connect_net_device(&parameters, &session.handle)))
    {
        return false;
    }
    session.openedHandles.push_back(session.handle);

    terra_device_info_t info{};
    if (!checkStatus("terra_get_device_info()", terra_get_device_info(session.handle, &info)))
    {
        return false;
    }
    std::cout << "Connected network device: " << getModelName(info) << ", serial=" << info.serial_number << '\n';
    return info.type == TERRA_DEV_SPECTROMETER_NET;
}

// 扫描 USB 设备，并按型号选择支持帧缓存的 QMHS 或 GODP。
bool connectUsb(Session &session, const std::string &requestedModel)
{
    terra_handle_t handles[kMaxUsbDevices] = {};
    int count = 0;
    if (!checkStatus("terra_connect_usb_devices()", terra_connect_usb_devices(handles, &count, kMaxUsbDevices)))
    {
        return false;
    }

    const int boundedCount = std::max(0, std::min(count, kMaxUsbDevices));
    session.openedHandles.assign(handles, handles + boundedCount);
    for (int index = 0; index < boundedCount; ++index)
    {
        terra_device_info_t info{};
        if (terra_get_device_info(handles[index], &info) != TERRA_OK || info.type != TERRA_DEV_SPECTROMETER_USB)
        {
            continue;
        }

        int supportsFrameBuffer = 0;
        if (terra_spectrometer_supports_frame_buffer(handles[index], &supportsFrameBuffer) != TERRA_OK ||
            supportsFrameBuffer == 0)
        {
            continue;
        }

        const std::string model = getModelName(info);
        if (model.find(requestedModel) == std::string::npos)
        {
            continue;
        }

        session.handle = handles[index];
        std::cout << "Connected USB device: " << model << ", serial=" << info.serial_number << '\n';
        return true;
    }

    std::cerr << "No USB multi-frame device matched " << requestedModel
              << ". Check that device info model contains QMHS or GODP.\n";
    return false;
}

// 读取一次缓存批次并输出帧数、像素数和首帧首像素供快速检查。
bool acquireOneBatch(terra_handle_t handle, int pixelCapacity)
{
    const int frameCapacity = kFrameBufferCount;
    std::vector<double> spectra(static_cast<size_t>(frameCapacity) * static_cast<size_t>(pixelCapacity), 0.0);
    int frameCount = frameCapacity;
    int pixels = 0;
    const terra_status_t status = terra_get_spectra_from_frame_buffer(
        handle, spectra.data(), &frameCount, &pixels, 1, nullptr);
    if (!checkStatus("terra_get_spectra_from_frame_buffer()", status))
    {
        return false;
    }
    if (frameCount <= 0 || pixels <= 0 || frameCount > frameCapacity || pixels > pixelCapacity)
    {
        std::cerr << "Invalid spectrum dimensions: frames=" << frameCount << ", pixels=" << pixels << '\n';
        return false;
    }

    std::cout << "Single batch: frames=" << frameCount << ", pixels=" << pixels
              << ", first_intensity=" << spectra[0] << '\n';
    return true;
}

// 运行设备测试流程；selector 为空时使用明确传入的 QCAM 参数，否则扫描指定 USB 型号。
int runExample(const std::string &selector, const QcamConnectionParameters &qcamConnection)
{
    Session session;
    const bool connected = selector.empty() ? connectQcam(session, qcamConnection) : connectUsb(session, selector);
    if (!connected)
    {
        session.close();
        return 1;
    }

    terra_device_info_t info{};
    bool succeeded = checkStatus("terra_get_device_info()", terra_get_device_info(session.handle, &info));
    if (!succeeded || info.pixel_count <= 0)
    {
        std::cerr << "Device reported an invalid pixel count: " << info.pixel_count << '\n';
        session.close();
        return 1;
    }
    succeeded = checkStatus("terra_set_integration_time(10 ms)",
                            terra_set_integration_time(session.handle, kIntegrationTimeMs)) && succeeded;
    succeeded = checkStatus("terra_spectrometer_set_average_count(1)",
                            terra_spectrometer_set_average_count(session.handle, kAverageCount)) && succeeded;
    succeeded = checkStatus("terra_spectrometer_set_frame_buffer_count(10)",
                            terra_spectrometer_set_frame_buffer_count(session.handle, kFrameBufferCount)) && succeeded;
    if (!succeeded)
    {
        session.close();
        return 1;
    }

    std::cout << "Configured integration=" << kIntegrationTimeMs << " ms, average=" << kAverageCount
              << ", frame_buffer=" << kFrameBufferCount << '\n';
    if (!acquireOneBatch(session.handle, info.pixel_count))
    {
        session.close();
        return 1;
    }

    StreamStats stats;
    const terra_status_t startStatus = terra_start_spectrum_streaming(session.handle, onSpectrum, &stats);
    if (!checkStatus("terra_start_spectrum_streaming()", startStatus))
    {
        session.close();
        return 1;
    }
    session.streaming = true;

    std::cout << "Streaming for " << kStreamDurationSeconds << " seconds...\n";
    std::this_thread::sleep_for(std::chrono::seconds(kStreamDurationSeconds));

    const terra_status_t stopStatus = terra_stop_spectrum_streaming(session.handle);
    session.streaming = false;
    succeeded = checkStatus("terra_stop_spectrum_streaming()", stopStatus);
    std::cout << "Stream callback frames=" << stats.frameCount.load()
              << ", last_pixels=" << stats.lastPixelCount.load()
              << ", invalid_callbacks=" << stats.invalidFrameCount.load() << '\n';

    const terra_status_t closeStatus = session.close();
    succeeded = checkStatus("close device and terra_shutdown()", closeStatus) && succeeded;
    return succeeded ? 0 : 1;
}

// 将用户传入的端口文本转换为合法 UDP 端口号。
bool parsePort(const char *text, int &port)
{
    if (text == nullptr || *text == '\0')
    {
        return false;
    }

    char *end = nullptr;
    const long value = std::strtol(text, &end, 10);
    if (end == text || *end != '\0' || value <= 0 || value > 65535)
    {
        return false;
    }

    port = static_cast<int>(value);
    return true;
}
} // namespace

int main(int argc, char **argv)
{
    if (argc == 5 && std::string(argv[1]) == "--qcam")
    {
        QcamConnectionParameters connection;
        connection.remoteIp = argv[2];
        connection.localIp = argv[4];
        if (!parsePort(argv[3], connection.remotePort))
        {
            std::cerr << "Invalid QCAM UDP port: " << argv[3] << '\n';
            return 2;
        }
        return runExample(std::string(), connection);
    }
    if (argc == 3 && std::string(argv[1]) == "--usb")
    {
        std::string model(argv[2]);
        std::transform(model.begin(), model.end(), model.begin(), [](unsigned char value) {
            return static_cast<char>(std::toupper(value));
        });
        if (model == "QMHS" || model == "GODP")
        {
            return runExample(model, QcamConnectionParameters{});
        }
    }

    std::cerr << "Usage:\n"
              << "  multi_frame_spectrometer_example --usb QMHS|GODP\n"
              << "  multi_frame_spectrometer_example --qcam <remote_ip> <port> <local_ip>\n";
    return 2;
}
