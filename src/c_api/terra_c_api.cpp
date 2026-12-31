#include <terra/terra_export.h>
#include <terra/terra_status.h>
#include <terra/terra_types.h>
#include <terra/terra_version.h>

#include <facade/HandleRegistry.h>
#include <facade/SdkContext.h>

#include <drivers/interfaces/IBufferedSpectrometer.hpp>
#include <drivers/interfaces/ILaser.hpp>
#include <drivers/interfaces/IRaman.hpp>
#include <drivers/interfaces/ISpectrometer.hpp>
#include <utils/Logger.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

namespace
{
// 标记当前线程正在执行用户光谱回调，避免关闭时等待当前回调自身。
thread_local bool inSpectrumCallback = false;
std::map<terra_handle_t, std::pair<terra_handle_t, terra_handle_t>> g_ramanSystems; // 虚拟拉曼句柄映射。
terra_handle_t g_ramanNextHandle = 10000; // 下一个虚拟拉曼句柄。
std::mutex g_ramanSystemsMutex; // 保护映射和句柄计数。

// 自动恢复回调标记，兼容回调嵌套和异常退出。
class SpectrumCallbackScope
{
  public:
    SpectrumCallbackScope() : previous_(inSpectrumCallback)
    {
        inSpectrumCallback = true;
    }

    ~SpectrumCallbackScope()
    {
        inSpectrumCallback = previous_;
    }

  private:
    bool previous_; // 进入当前回调之前的标记。
};

/** 通过逻辑设备代理执行完整操作，未接入的设备沿用原驱动执行路径。 */
terra_status_t executeDeviceOperation(terra_handle_t handle, const std::function<terra_status_t()> &operation)
{
    const auto device = terra::facade::HandleRegistry::instance().get(handle);
    if (!device)
    {
        return TERRA_ERR_INVALID_HANDLE;
    }
    return device->executeOperation([&operation](terra::driver::IDevice &) { return operation(); });
}

/** 执行设备自行管理调度的采集、停止和状态读取入口。 */
terra_status_t executeDeviceEntry(terra_handle_t handle, const std::function<terra_status_t()> &operation)
{
    const auto device = terra::facade::HandleRegistry::instance().get(handle);
    if (!device)
    {
        return TERRA_ERR_INVALID_HANDLE;
    }
    return device->executeEntry([&operation](terra::driver::IDevice &) { return operation(); });
}

std::shared_ptr<terra::driver::ISpectrometer> getSpectrometer(terra_handle_t handle)
{
    const auto device = terra::facade::HandleRegistry::instance().get(handle);
    auto *driver = device ? dynamic_cast<terra::driver::ISpectrometer *>(device->driver()) : nullptr;
    return driver ? std::shared_ptr<terra::driver::ISpectrometer>(device, driver) : nullptr;
}

// 获取支持设备端多帧缓存的光谱仪接口。
std::shared_ptr<terra::driver::IBufferedSpectrometer> getBufferedSpectrometer(terra_handle_t handle)
{
    const auto device = terra::facade::HandleRegistry::instance().get(handle);
    auto *driver = device ? dynamic_cast<terra::driver::IBufferedSpectrometer *>(device->driver()) : nullptr;
    return driver ? std::shared_ptr<terra::driver::IBufferedSpectrometer>(device, driver) : nullptr;
}

// 获取拉曼一体机接口；B7BP 的激光控制作为 IRaman 专属能力实现。
std::shared_ptr<terra::driver::IRaman> getRaman(terra_handle_t handle)
{
    const auto device = terra::facade::HandleRegistry::instance().get(handle);
    auto *driver = device ? dynamic_cast<terra::driver::IRaman *>(device->driver()) : nullptr;
    return driver ? std::shared_ptr<terra::driver::IRaman>(device, driver) : nullptr;
}

// 获取独立激光器接口。
std::shared_ptr<terra::driver::ILaser> getLaser(terra_handle_t handle)
{
    const auto device = terra::facade::HandleRegistry::instance().get(handle);
    auto *driver = device ? dynamic_cast<terra::driver::ILaser *>(device->driver()) : nullptr;
    return driver ? std::shared_ptr<terra::driver::ILaser>(device, driver) : nullptr;
}

terra_status_t copyStringResult(const std::string &value, char *output, int capacity)
{
    if (!output || capacity <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const auto count = std::min(value.size(), static_cast<size_t>(capacity - 1));
    std::memcpy(output, value.data(), count);
    output[count] = '\0';
    return count == value.size() ? TERRA_OK : TERRA_ERR_INVALID_PARAM;
}

} // namespace

extern "C"
{
    TERRA_API terra_status_t terra_set_factory_mode(int enabled)
    {
        if (enabled != 0 && enabled != 1)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return terra::facade::SdkContext::setFactoryMode(enabled != 0);
    }

    TERRA_API terra_status_t terra_shutdown(void)
    {
        if (inSpectrumCallback)
        {
            return TERRA_ERR_BUSY;
        }
        const terra_status_t status = terra::facade::SdkContext::shutdown();
        if (status == TERRA_OK)
        {
            std::lock_guard<std::mutex> lock(g_ramanSystemsMutex);
            g_ramanSystems.clear();
        }
        return status;
    }

    TERRA_API const char *terra_version(void)
    {
        return TERRA_VERSION_STR;
    }

    TERRA_API void terra_set_log_level(int level)
    {
        terra::logging::setLevel(level);
    }

    TERRA_API void terra_get_error_string(terra_status_t code, char *buf, int buf_len)
    {
        if (!buf || buf_len <= 0)
        {
            return;
        }

        const char *s = "unknown";
        switch (code)
        {
        case TERRA_OK:
            s = "OK";
            break;
        case TERRA_STATUS_PENDING:
            s = "PENDING";
            break;
        case TERRA_ERR_NOT_INITIALIZED:
            s = "NOT_INITIALIZED";
            break;
        case TERRA_ERR_INVALID_PARAM:
            s = "INVALID_PARAM";
            break;
        case TERRA_ERR_INVALID_HANDLE:
            s = "INVALID_HANDLE";
            break;
        case TERRA_ERR_TIMEOUT:
            s = "TIMEOUT";
            break;
        case TERRA_ERR_BUSY:
            s = "BUSY";
            break;
        case TERRA_ERR_INVALID_RESPONSE:
            s = "INVALID_RESPONSE";
            break;
        case TERRA_ERR_DEVICE_OPEN_FAIL:
            s = "DEVICE_OPEN_FAIL";
            break;
        case TERRA_ERR_DEVICE_CLOSED:
            s = "DEVICE_CLOSED";
            break;
        case TERRA_ERR_DEVICE_IO:
            s = "DEVICE_IO";
            break;
        case TERRA_ERR_DEVICE_NOT_FOUND:
            s = "DEVICE_NOT_FOUND";
            break;
        case TERRA_ERR_NOT_SUPPORTED:
            s = "NOT_SUPPORTED";
            break;
        case TERRA_ERR_STREAM_ACTIVE:
            s = "STREAM_ACTIVE";
            break;
        case TERRA_ERR_INTERNAL:
            s = "INTERNAL";
            break;
        default:
            s = "unknown";
            break;
        }

        std::strncpy(buf, s, static_cast<size_t>(buf_len - 1));
        buf[buf_len - 1] = '\0';
    }

    TERRA_API terra_status_t terra_connect_usb_device_at(int bus, int address, const char *serial, terra_handle_t *handle)
    {
        return terra::facade::SdkContext::connectUsbDeviceAt(bus, address, serial, handle);
    }

    TERRA_API terra_status_t terra_connect_usb_device_by_port(int bus, const uint8_t *ports, int port_count,
                                                           const char *serial, terra_handle_t *handle)
    {
        return terra::facade::SdkContext::connectUsbDeviceByPort(bus, ports, port_count, serial, handle);
    }

    TERRA_API terra_status_t terra_connect_usb_device_by_serial(const char *serial, terra_handle_t *handle)
    {
        return terra::facade::SdkContext::connectUsbDeviceBySerial(serial, handle);
    }

    TERRA_API terra_status_t terra_connect_usb_devices(terra_handle_t *handles, int *count, int max_count)
    {
        return terra::facade::SdkContext::connectUsbDevices(handles, count, max_count);
    }

    TERRA_API terra_status_t terra_connect_net_device(const terra_net_param_t *param, terra_handle_t *handle)
    {
        return terra::facade::SdkContext::connectNetDevice(param, handle);
    }

    TERRA_API terra_status_t terra_connect_tcp_device(const terra_net_param_t *param, terra_handle_t *handle)
    {
        return terra::facade::SdkContext::connectTcpDevice(param, handle);
    }

    // 在设备命令队列中重建 TCP 会话。
    TERRA_API terra_status_t terra_reconnect_tcp_device(terra_handle_t handle)
    {
        if (inSpectrumCallback)
        {
            return TERRA_ERR_BUSY;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->reconnectTcp(); }) : TERRA_ERR_INVALID_HANDLE;
    }

    // 立即发送一次全零心跳并校验回显。
    TERRA_API terra_status_t terra_net_heartbeat(terra_handle_t handle)
    {
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->heartbeat(); });
    }

    // 设置设备心跳使能并同步启动或停止 SDK 定时发送。
    TERRA_API terra_status_t terra_net_set_heartbeat_enabled(terra_handle_t handle, int enabled)
    {
        if (enabled != 0 && enabled != 1)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setHeartbeatEnabled(enabled); });
    }

    // 设置设备端心跳超时时间。
    TERRA_API terra_status_t terra_net_set_heartbeat_timeout(terra_handle_t handle, int seconds)
    {
        if (seconds < 5 || seconds > 65535)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setHeartbeatTimeout(seconds); });
    }

    // 读取设备当前的心跳配置。
    TERRA_API terra_status_t terra_net_get_heartbeat_config(terra_handle_t handle, int *enabled, int *seconds)
    {
        if (!enabled || !seconds)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->getHeartbeatConfig(enabled, seconds); });
    }

    // 查询 SDK 心跳状态，不发送网络请求。
    TERRA_API terra_status_t terra_net_get_heartbeat_status(terra_handle_t handle, terra_heartbeat_status_t *status)
    {
        if (!status)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceEntry(handle, [&]() { return driver->getHeartbeatStatus(status); });
    }

    TERRA_API terra_status_t terra_connect_serial_laser(const terra_serial_laser_param_t *param, terra_handle_t *handle)
    {
        return terra::facade::SdkContext::connectSerialLaser(param, handle);
    }

    TERRA_API terra_status_t terra_close_device(terra_handle_t handle)
    {
        if (inSpectrumCallback)
        {
            return TERRA_ERR_BUSY;
        }
        return terra::facade::SdkContext::closeDevice(handle);
    }

    TERRA_API terra_status_t terra_close_all_devices(void)
    {
        if (inSpectrumCallback)
        {
            return TERRA_ERR_BUSY;
        }
        return terra::facade::SdkContext::closeAllDevices();
    }

    TERRA_API terra_status_t terra_get_device_info(terra_handle_t handle, terra_device_info_t *info)
    {
        if (!terra::facade::SdkContext::isInitialized())
        {
            return TERRA_ERR_NOT_INITIALIZED;
        }
        if (!info)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return terra::facade::SdkContext::getDeviceInfo(handle, info);
    }

    TERRA_API terra_status_t terra_get_device_type(terra_handle_t handle, terra_device_type_t *outType)
    {
        if (!terra::facade::SdkContext::isInitialized())
        {
            return TERRA_ERR_NOT_INITIALIZED;
        }
        if (!outType)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        *outType = device->deviceType();
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_capabilities(terra_handle_t handle, terra_capability_t *caps)
    {
        if (!terra::facade::SdkContext::isInitialized())
        {
            return TERRA_ERR_NOT_INITIALIZED;
        }
        if (!caps)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return terra::facade::SdkContext::getCapabilities(handle, caps);
    }

    TERRA_API terra_status_t terra_get_vid(terra_handle_t handle, uint16_t *outVid)
    {
        if (!terra::facade::SdkContext::isInitialized())
        {
            return TERRA_ERR_NOT_INITIALIZED;
        }
        if (!outVid)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        return device->getVendorId(*outVid);
    }

    TERRA_API terra_status_t terra_get_pid(terra_handle_t handle, uint16_t *outPid)
    {
        if (!terra::facade::SdkContext::isInitialized())
        {
            return TERRA_ERR_NOT_INITIALIZED;
        }
        if (!outPid)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        return device->getProductId(*outPid);
    }

    TERRA_API terra_status_t terra_find_by_serial(const char *sn, terra_handle_t *handle)
    {
        if (!terra::facade::SdkContext::isInitialized())
        {
            return TERRA_ERR_NOT_INITIALIZED;
        }
        if (!sn || !handle)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return terra::facade::SdkContext::findBySerial(sn, handle);
    }
    // ============================================================
    //  下面开始是你原来的 API（不要动）
    // ============================================================

    // 你原文件的第一个函数从这里开始：
    TERRA_API terra_status_t terra_set_net_ip(terra_handle_t handle, const char *ip)
    {
        if (!ip)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getBufferedSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setNetDeviceIp(ip); });
    }

    TERRA_API terra_status_t terra_get_net_ip(terra_handle_t handle, char *ip, int ipCapacity)
    {
        auto driver = getBufferedSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::string value;
        const terra_status_t status = executeDeviceOperation(handle, [&]() { return driver->getNetDeviceIp(value); });
        return status == TERRA_OK ? copyStringResult(value, ip, ipCapacity) : status;
    }

    // ...（保持你后面 terra_get_wavelengths/terra_get_spectrum/... 全部原样不变）

    TERRA_API terra_status_t terra_set_net_port(terra_handle_t handle, int port)
    {
        auto driver = getBufferedSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setNetDevicePort(port); });
    }

    TERRA_API terra_status_t terra_get_net_port(terra_handle_t handle, int *port)
    {
        if (!port)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getBufferedSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->getNetDevicePort(*port); });
    }

    TERRA_API terra_status_t terra_get_serial_number(terra_handle_t handle, char *outSerialNumber)
    {
        if (!outSerialNumber)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dev->driver();
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::string sn;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getSerialNumber(sn); });
        if (st != TERRA_OK)
        {
            return st;
        }

        strncpy(outSerialNumber, sn.c_str(), 16);
        outSerialNumber[16] = '\0';
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_set_serial_number(terra_handle_t handle, const char *serialNumber)
    {
        if (!serialNumber)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dev->driver();
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::string serialStr(serialNumber);
        return executeDeviceOperation(handle, [&]() { return driver->setSerialNumber(serialStr); });
    }

    TERRA_API terra_status_t terra_get_firmware_version(terra_handle_t handle, char *outFirmwareVersion)
    {
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dev->driver();
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::string fv;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getFirmwareVersion(fv); });
        if (st != TERRA_OK)
        {
            return st;
        }

        strncpy(outFirmwareVersion, fv.c_str(), 16);
        outFirmwareVersion[16] = '\0';
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_set_firmware_version(terra_handle_t handle, const char *firmwareVersion)
    {
        if (!firmwareVersion)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dev->driver();
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::string serialStr(firmwareVersion);
        return executeDeviceOperation(handle, [&]() { return driver->setFirmwareVersion(serialStr); });
    }

    TERRA_API terra_status_t terra_get_fpga_version(terra_handle_t handle, char *outFpgaVersion)
    {
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::string fpga;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getFpgaVersion(fpga); });
        if (st != TERRA_OK)
        {
            return st;
        }

        strncpy(outFpgaVersion, fpga.c_str(), 16);
        outFpgaVersion[16] = '\0';
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_spectrometer_get_raman_shift_gap(terra_handle_t handle, int *gap)
    {
        if (!gap)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->getRamanShiftGap(*gap); });
    }

    TERRA_API terra_status_t terra_spectrometer_set_raman_shift_gap(terra_handle_t handle, int gap)
    {
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setRamanShiftGap(gap); });
    }

    TERRA_API terra_status_t terra_spectrometer_get_zynq_firmware_version(
        terra_handle_t handle, char *version, int versionCapacity)
    {
        auto driver = getBufferedSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        std::string value;
        const terra_status_t status = executeDeviceOperation(handle, [&]() { return driver->getZynqFirmwareVersion(value); });
        return status == TERRA_OK ? copyStringResult(value, version, versionCapacity) : status;
    }

    TERRA_API terra_status_t terra_set_integration_time(terra_handle_t handle, double integrationTime)
    {
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        // 积分时间设置不改变软件背景及处理开关，继续使用用户之前设置的背景。
        return dev->executeOperation([integrationTime](terra::driver::IDevice &device)
        {
            auto *spectrometer = dynamic_cast<terra::driver::ISpectrometer *>(&device);
            return spectrometer ? spectrometer->setIntegrationTime(integrationTime) : TERRA_ERR_INVALID_PARAM;
        });
    }

    TERRA_API terra_status_t terra_get_integration_time(terra_handle_t handle, double *outIntegrationTime)
    {
        // 参数检查
        if (!outIntegrationTime)
        {
            return TERRA_ERR_INVALID_PARAM; // ✅ 建议添加
        }

        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto st = dev->executeOperation([outIntegrationTime](terra::driver::IDevice &device) {
            auto *spectrometer = dynamic_cast<terra::driver::ISpectrometer *>(&device);
            return spectrometer ? spectrometer->getIntegrationTime(*outIntegrationTime) : TERRA_ERR_INVALID_PARAM;
        });
        if (st != TERRA_OK)
        {
            return st;
        }

        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_min_integration_time_ms(terra_handle_t handle, double *out_min_integration_time_ms)
    {
        if (!out_min_integration_time_ms)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        double maxIntegrationTimeMs = 0.0;
        return executeDeviceOperation(handle, [&]() { return driver->getMinMaxIntegrationTime(*out_min_integration_time_ms, maxIntegrationTimeMs); });
    }

    TERRA_API terra_status_t terra_get_max_integration_time_ms(terra_handle_t handle, double *out_max_integration_time_ms)
    {
        if (!out_max_integration_time_ms)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        double minIntegrationTimeMs = 0.0;
        return executeDeviceOperation(handle, [&]() { return driver->getMinMaxIntegrationTime(minIntegrationTimeMs, *out_max_integration_time_ms); });
    }

    TERRA_API terra_status_t terra_spectrometer_get_pixel_count(terra_handle_t handle, int *outPixelCount)
    {
        if (!outPixelCount)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getPixelCount(*outPixelCount); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_max_intensity(terra_handle_t handle, double *outMaxIntensity)
    {
        if (!outMaxIntensity)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getMaxIntensity(*outMaxIntensity); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_min_read_data_time_ms(terra_handle_t handle,
                                                                            double *outMinReadDataTimeMs)
    {
        if (!outMinReadDataTimeMs)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getMinReadDataTime(*outMinReadDataTimeMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_integration_ratio(terra_handle_t handle,
                                                                        double *outIntegrationRatio)
    {
        if (!outIntegrationRatio)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getIntegrationRatio(*outIntegrationRatio); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_motherboard_power(terra_handle_t handle, int enabled)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setMotherboardPower(enabled != 0); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_motherboard_power_state(terra_handle_t handle, int *enabled)
    {
        if (!enabled)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        bool value = false;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getMotherboardPowerState(value); });
        if (status == TERRA_OK)
        {
            *enabled = value ? 1 : 0;
        }
        return status;
    }

    TERRA_API terra_status_t terra_spectrometer_set_average_count(terra_handle_t handle, int count)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setAverageTimes(count); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_trigger_mode(terra_handle_t handle, int mode)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setTriggerMode(mode); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_frame_buffer_count(terra_handle_t handle, int count)
    {
        if (!getSpectrometer(handle))
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        auto driver = getBufferedSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setFrameBufferNumber(count); }) : TERRA_ERR_NOT_SUPPORTED;
    }

    TERRA_API terra_status_t terra_spectrometer_clear_frame_buffer(terra_handle_t handle)
    {
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceOperation(handle, [&]() { return driver->clearFrameBuffer(); });
    }

    TERRA_API terra_status_t terra_spectrometer_check_frame_buffer(terra_handle_t handle, int *complete, int *frameCount)
    {
        if (!complete || !frameCount)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        if (!getSpectrometer(handle))
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        auto driver = getBufferedSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        bool value = false;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->checkFrameBuffer(value, *frameCount); });
        if (status == TERRA_OK)
        {
            *complete = value ? 1 : 0;
        }
        return status;
    }

    // 统一查询单缓存或多缓存设备的当前光谱就绪状态。
    TERRA_API terra_status_t terra_spectrometer_is_spectrum_ready(terra_handle_t handle, int *outReady)
    {
        if (!outReady)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        bool ready = false;
        terra_status_t status = executeDeviceOperation(handle, [&]() { return driver->isSpectrumReady(ready); });
        if (status == TERRA_ERR_NOT_SUPPORTED)
        {
            auto *bufferedDriver = dynamic_cast<terra::driver::IBufferedSpectrometer *>(driver.get());
            if (!bufferedDriver)
            {
                return TERRA_ERR_NOT_SUPPORTED;
            }
            int frameCount = 0;
            status = bufferedDriver->checkFrameBuffer(ready, frameCount);
        }
        if (status == TERRA_OK)
        {
            *outReady = ready ? 1 : 0;
        }
        return status;
    }

    // 查询驱动是否实现设备端多帧缓存接口。
    TERRA_API terra_status_t terra_spectrometer_supports_frame_buffer(terra_handle_t handle, int *outSupported)
    {
        if (!outSupported)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        *outSupported = dynamic_cast<terra::driver::IBufferedSpectrometer *>(driver.get()) ? 1 : 0;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_set_excitation_wavelength(terra_handle_t handle, const char *wavelengths)
    {
        if (!wavelengths)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto *driver = device->driver();
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setExcitedWaveLength(wavelengths); }) : TERRA_ERR_NOT_SUPPORTED;
    }

    TERRA_API terra_status_t terra_get_excitation_wavelength(terra_handle_t handle, int *nm)
    {
        if (!nm)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto *driver = device->driver();
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getExcitedWaveLength(*nm); }) : TERRA_ERR_NOT_SUPPORTED;
    }

    TERRA_API terra_status_t terra_set_laser_power_calibration(
        terra_handle_t handle,
        const int32_t *coeffs,
        int n)
    {
        if (!coeffs || n != 4)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        const std::vector<int> values(coeffs, coeffs + n);
        auto *driver = device->driver();
        if (auto *raman = dynamic_cast<terra::driver::IRaman *>(driver))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserPowerCalibrationCoefficient(values); });
        }
        if (auto *spectrometer = dynamic_cast<terra::driver::ISpectrometer *>(driver))
        {
            return executeDeviceOperation(handle, [&]() { return spectrometer->setLaserPowerCalibrationCoefficient(values); });
        }
        if (auto *laser = dynamic_cast<terra::driver::ILaser *>(driver))
        {
            return executeDeviceOperation(handle, [&]() { return laser->setLaserPowerCalibrationCoefficient(values); });
        }

        return TERRA_ERR_NOT_SUPPORTED;
    }

    TERRA_API terra_status_t terra_get_laser_power_calibration(terra_handle_t handle, int32_t *coeffs, int *n)
    {
        if (!coeffs || !n || *n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        std::vector<int> values;
        auto *driver = device->driver();
        terra_status_t status = TERRA_ERR_NOT_SUPPORTED;
        if (auto *raman = dynamic_cast<terra::driver::IRaman *>(driver))
        {
            status = executeDeviceOperation(handle, [&]() { return raman->getLaserPowerCalibrationCoefficient(values); });
        }
        else if (auto *spectrometer = dynamic_cast<terra::driver::ISpectrometer *>(driver))
        {
            status = executeDeviceOperation(handle, [&]() { return spectrometer->getLaserPowerCalibrationCoefficient(values); });
        }
        else if (auto *laser = dynamic_cast<terra::driver::ILaser *>(driver))
        {
            status = executeDeviceOperation(handle, [&]() { return laser->getLaserPowerCalibrationCoefficient(values); });
        }

        if (status != TERRA_OK)
        {
            return status;
        }

        const int count = std::min(*n, static_cast<int>(values.size()));
        for (int index = 0; index < count; ++index)
        {
            coeffs[index] = static_cast<int32_t>(values[static_cast<size_t>(index)]);
        }
        *n = count;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_set_laser_power_calibration_anchors(
        terra_handle_t handle,
        const int32_t *anchors,
        int n)
    {
        if (!anchors || n != 4)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto *laser = dynamic_cast<terra::driver::ILaser *>(device->driver());
        if (!laser)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }

        const std::vector<int> values(anchors, anchors + n);
        return executeDeviceOperation(handle, [&]() { return laser->setLaserPowerCalibrationAnchors(values); });
    }

    TERRA_API terra_status_t terra_get_laser_power_calibration_anchors(terra_handle_t handle, int32_t *anchors, int *n)
    {
        if (!anchors || !n || *n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto *laser = dynamic_cast<terra::driver::ILaser *>(device->driver());
        if (!laser)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }

        std::vector<int> values;
        const terra_status_t status = executeDeviceOperation(handle, [&]() { return laser->getLaserPowerCalibrationAnchors(values); });
        if (status != TERRA_OK)
        {
            return status;
        }

        const int count = std::min(*n, static_cast<int>(values.size()));
        for (int index = 0; index < count; ++index)
        {
            anchors[index] = static_cast<int32_t>(values[static_cast<size_t>(index)]);
        }
        *n = count;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_spectrometer_set_slit(terra_handle_t handle, const char *slit)
    {
        if (!slit)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setSlit(slit); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_slit(terra_handle_t handle, char *slit, int slitCapacity)
    {
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::string value;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getSlit(value); });
        return status == TERRA_OK ? copyStringResult(value, slit, slitCapacity) : status;
    }

    TERRA_API terra_status_t terra_spectrometer_set_motherboard_control_support(terra_handle_t handle, int supported)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setSupportMotherboardControl(supported != 0); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_motherboard_control_support(terra_handle_t handle, int *supported)
    {
        if (!supported)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        bool value = false;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->isSupportMotherboardControl(value); });
        if (status == TERRA_OK)
        {
            *supported = value ? 1 : 0;
        }
        return status;
    }

    TERRA_API terra_status_t terra_spectrometer_set_trigger_delay_enabled(terra_handle_t handle, int enabled)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setTriggerDelayEnable(enabled != 0); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_trigger_delay(terra_handle_t handle, double delayMs)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setTriggerDelayTime(delayMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_trigger_delay(terra_handle_t handle, double *delayMs)
    {
        if (!delayMs)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getTriggerDelayTime(*delayMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_lamp_enabled(terra_handle_t handle, int enabled)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLampEnable(enabled != 0); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_lamp_delay(terra_handle_t handle, double delayMs)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLampDelayTime(delayMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_lamp_delay(terra_handle_t handle, double *delayMs)
    {
        if (!delayMs)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getLampDelayTime(*delayMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_lamp_interval(terra_handle_t handle, double intervalMs)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLampInterval(intervalMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_lamp_interval(terra_handle_t handle, double *intervalMs)
    {
        if (!intervalMs)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getLampInterval(*intervalMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_lamp_width(terra_handle_t handle, double widthMs)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLampWidth(widthMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_lamp_width(terra_handle_t handle, double *widthMs)
    {
        if (!widthMs)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getLampWidth(*widthMs); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_ccd_tec_enabled(terra_handle_t handle, int enabled)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setCcdTecEnable(enabled != 0); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_ccd_tec_temperature(terra_handle_t handle, int celsius)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setCcdTecTemperature(celsius); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_ccd_tec_state(terra_handle_t handle, uint8_t *state, int *stateLength)
    {
        if (!state || !stateLength || *stateLength <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::vector<uint8_t> value;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getCcdTecState(value); });
        if (status != TERRA_OK)
        {
            return status;
        }
        const int count = std::min(*stateLength, static_cast<int>(value.size()));
        std::memcpy(state, value.data(), static_cast<size_t>(count));
        *stateLength = count;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_spectrometer_get_ccd_tec_temperature(terra_handle_t handle, float *temperature)
    {
        if (!temperature)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getCcdTecTemperature(*temperature); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_ccd_model(terra_handle_t handle, const char *model)
    {
        if (!model)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setCCDModel(model); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_ccd_model(terra_handle_t handle, char *model, int modelCapacity)
    {
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::string value;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getCCDModel(value); });
        return status == TERRA_OK ? copyStringResult(value, model, modelCapacity) : status;
    }

    TERRA_API terra_status_t terra_spectrometer_set_ccd_frequency(terra_handle_t handle, const char *frequency)
    {
        if (!frequency)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setCCDFrequency(frequency); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_ccd_frequency(terra_handle_t handle, char *frequency, int frequencyCapacity)
    {
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::string value;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getCCDFrequency(value); });
        return status == TERRA_OK ? copyStringResult(value, frequency, frequencyCapacity) : status;
    }

    TERRA_API terra_status_t terra_spectrometer_set_ccd_adc_bits(terra_handle_t handle, int adcBits)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setCCDAdcBits(adcBits); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_get_ccd_adc_bits(terra_handle_t handle, int *adcBits)
    {
        if (!adcBits)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getCCDAdcBits(*adcBits); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_set_spectrum_inversion(terra_handle_t handle, int inverted)
    {
        const auto dev = terra::facade::HandleRegistry::instance().get(handle);
        auto *driver = dev ? dynamic_cast<terra::driver::ISpectrometer *>(dev->driver()) : nullptr;
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return dev->executeOperation([&](terra::driver::IDevice &)
        {
            const terra_status_t status = driver->setSpectrumInversion(inverted != 0);
            if (status == TERRA_OK)
            {
                dev->updateBadPixelInversion(inverted != 0);
            }
            return status;
        });
    }

    TERRA_API terra_status_t terra_spectrometer_get_spectrum_inversion(terra_handle_t handle, int *inverted)
    {
        if (!inverted)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const auto dev = terra::facade::HandleRegistry::instance().get(handle);
        auto *driver = dev ? dynamic_cast<terra::driver::ISpectrometer *>(dev->driver()) : nullptr;
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        bool value = false;
        const auto status = dev->executeOperation([&](terra::driver::IDevice &)
        {
            const terra_status_t result = driver->getSpectrumInversion(value);
            if (result == TERRA_OK)
            {
                dev->updateBadPixelInversion(value);
            }
            return result;
        });
        if (status == TERRA_OK)
        {
            *inverted = value ? 1 : 0;
        }
        return status;
    }

    TERRA_API terra_status_t terra_spectrometer_write_user_data(terra_handle_t handle, const uint8_t *data, int length)
    {
        if (!data || length <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->universalWrite(std::vector<uint8_t>(data, data + length)); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_spectrometer_read_user_data(terra_handle_t handle, uint8_t *data, int *length)
    {
        if (!data || !length || *length <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::vector<uint8_t> value;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->universalRead(value); });
        if (status != TERRA_OK)
        {
            return status;
        }
        const int count = std::min(*length, static_cast<int>(value.size()));
        std::memcpy(data, value.data(), static_cast<size_t>(count));
        *length = count;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_wavelengths(terra_handle_t handle, double *buf, int *length)
    {
        if (!buf || !length || *length <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> wl;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getWavelengths(wl); });
        if (st != TERRA_OK)
        {
            return st;
        }

        int copyLen = std::min(static_cast<int>(wl.size()), *length);
        std::memcpy(buf, wl.data(), copyLen * sizeof(double));
        *length = copyLen;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_wavenumbers(terra_handle_t handle, double *buf, int *length)
    {
        if (!buf || !length || *length <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> wn;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getWavenumbers(wn); });
        if (st != TERRA_OK)
        {
            return st;
        }

        int copyLen = std::min(static_cast<int>(wn.size()), *length);
        std::memcpy(buf, wn.data(), copyLen * sizeof(double));
        *length = copyLen;
        return TERRA_OK;
    }

    // ============================================================
    //  光谱仪 - 采谱
    // ============================================================

    TERRA_API terra_status_t terra_spectrum_set_background(terra_handle_t handle, const double *spectrum, int length, int enabled)
    {
        if (enabled != 0 && enabled != 1)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return device->executeOperation([&](terra::driver::IDevice &target)
        {
            auto *spectrometer = dynamic_cast<terra::driver::ISpectrometer *>(&target);
            if (!spectrometer)
            {
                return TERRA_ERR_NOT_SUPPORTED;
            }
            bool inverted = false;
            int pixels = 0;
            if (spectrum)
            {
                terra_status_t status = spectrometer->getPixelCount(pixels);
                if (status == TERRA_OK)
                {
                    status = spectrometer->getSpectrumInversion(inverted);
                }
                if (status != TERRA_OK)
                {
                    return status;
                }
            }
            return device->processing.setBackground(spectrum, length, enabled != 0, inverted, pixels);
        });
    }

    TERRA_API terra_status_t terra_spectrum_set_nonlinear_enabled(terra_handle_t handle, int enabled)
    {
        if (enabled != 0 && enabled != 1)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        if (!dynamic_cast<terra::driver::ISpectrometer *>(device->driver()))
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        device->processing.setEnabled(TERRA_PROCESS_NONLINEAR, enabled != 0);
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_spectrum_set_dark_current_enabled(terra_handle_t handle, int enabled)
    {
        if (enabled != 0 && enabled != 1)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        if (!dynamic_cast<terra::driver::ISpectrometer *>(device->driver()))
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        device->processing.setEnabled(TERRA_PROCESS_DARK_CURRENT, enabled != 0);
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_spectrum_set_stray_light_enabled(terra_handle_t handle, int enabled)
    {
        if (enabled != 0 && enabled != 1)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        if (!dynamic_cast<terra::driver::ISpectrometer *>(device->driver()))
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        device->processing.setEnabled(TERRA_PROCESS_STRAY_LIGHT, enabled != 0);
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_calib_set_stray_light_points(terra_handle_t handle, const int *points, int count)
    {
        if (count < 0 || count > 4 || (count > 0 && !points))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::vector<int> values;
        if (count)
        {
            values.assign(points, points + count);
        }
        return executeDeviceOperation(handle, [&]() { return driver->setStrayLightPoints(values); });
    }

    TERRA_API terra_status_t terra_calib_get_stray_light_points(terra_handle_t handle, int *points, int *count)
    {
        if (!count || *count < 0 || (*count > 0 && !points))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::vector<int> values;
        const terra_status_t status = executeDeviceOperation(handle, [&]() { return driver->getStrayLightPoints(values); });
        if (status != TERRA_OK)
        {
            return status;
        }
        const int capacity = *count;
        *count = static_cast<int>(values.size());
        if (capacity < *count)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::copy(values.begin(), values.end(), points);
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info)
    {
        if (processing_info)
        {
            *processing_info = {};
        }
        if (!buf || !length || *length <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> spectrum;
        terra::core::SpectrumProcessor::Snapshot processingSnapshot;
        terra_spectrum_processing_info_t initialInfo = {};
        const terra_status_t processingStatus = dev->prepareProcessing(processingSnapshot, initialInfo);
        if (processing_info)
        {
            *processing_info = initialInfo;
        }
        if (processingStatus != TERRA_OK)
        {
            return processingStatus;
        }
        dev->prepareBadPixelCorrection();
        auto st = executeDeviceEntry(handle, [&]() { return driver->getSpectrum(spectrum); });
        if (st != TERRA_OK)
        {
            return st;
        }

        dev->correctBadPixels(spectrum);
        terra_spectrum_processing_info_t info = {};
        dev->processSpectrum(processingSnapshot, spectrum, info);
        if (processing_info)
        {
            *processing_info = info;
        }
        int copyLen = std::min(static_cast<int>(spectrum.size()), *length);
        std::memcpy(buf, spectrum.data(), copyLen * sizeof(double));
        *length = copyLen;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_fresh_spectrum(terra_handle_t handle, double *buf, int *length,
                                            terra_spectrum_processing_info_t *processing_info)
    {
        if (processing_info)
        {
            *processing_info = {};
        }
        if (!buf || !length || *length <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> spectrum;
        terra::core::SpectrumProcessor::Snapshot processingSnapshot;
        terra_spectrum_processing_info_t initialInfo = {};
        const terra_status_t processingStatus = dev->prepareProcessing(processingSnapshot, initialInfo);
        if (processing_info)
        {
            *processing_info = initialInfo;
        }
        if (processingStatus != TERRA_OK)
        {
            return processingStatus;
        }
        dev->prepareBadPixelCorrection();
        // 在同一个设备事务中检查连续采集状态、清缓存并采谱。
        const terra_status_t st = dev->executeOperation([&](terra::driver::IDevice &device)
        {
            auto *spectrometer = dynamic_cast<terra::driver::ISpectrometer *>(&device);
            if (!spectrometer)
            {
                return TERRA_ERR_INVALID_PARAM;
            }
            terra_spectrum_stream_status_t stream{};
            const terra_status_t streamStatus = spectrometer->getSpectrumStreamStatus(stream);
            if (streamStatus == TERRA_OK && stream.running)
            {
                return TERRA_ERR_STREAM_ACTIVE;
            }
            if (streamStatus != TERRA_OK && streamStatus != TERRA_ERR_NOT_SUPPORTED)
            {
                return streamStatus;
            }
            const terra_status_t clearStatus = spectrometer->clearFrameBuffer();
            return clearStatus == TERRA_OK ? spectrometer->getSpectrum(spectrum) : clearStatus;
        });
        if (st != TERRA_OK)
        {
            return st;
        }

        dev->correctBadPixels(spectrum);
        terra_spectrum_processing_info_t info = {};
        dev->processSpectrum(processingSnapshot, spectrum, info);
        if (processing_info)
        {
            *processing_info = info;
        }
        int copyLen = std::min(static_cast<int>(spectrum.size()), *length);
        std::memcpy(buf, spectrum.data(), copyLen * sizeof(double));
        *length = copyLen;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_spectra_from_frame_buffer(terra_handle_t handle, double *buf, int *frame_count, int *pixels, int auto_check,
                                            terra_spectrum_processing_info_t *processing_info)
    {
        if (processing_info)
        {
            *processing_info = {};
        }
        if (!buf || !frame_count || !pixels || *frame_count <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }

        std::vector<std::vector<double>> spectra;
        terra::core::SpectrumProcessor::Snapshot processingSnapshot;
        terra_spectrum_processing_info_t initialInfo = {};
        const terra_status_t processingStatus = dev->prepareProcessing(processingSnapshot, initialInfo);
        if (processing_info)
        {
            *processing_info = initialInfo;
        }
        if (processingStatus != TERRA_OK)
        {
            return processingStatus;
        }
        dev->prepareBadPixelCorrection();
        auto st = executeDeviceEntry(handle, [&]() { return driver->getSpectraFromFrameBuffer(spectra, auto_check != 0); });
        if (st != TERRA_OK)
        {
            return st;
        }

        if (spectra.empty())
        {
            *frame_count = 0;
            *pixels = 0;
            return TERRA_OK;
        }

        *pixels = static_cast<int>(spectra[0].size());
        int copyFrames = std::min(static_cast<int>(spectra.size()), *frame_count);

        for (int i = 0; i < copyFrames; ++i)
        {
            dev->correctBadPixels(spectra[i]);
            terra_spectrum_processing_info_t info = {};
            dev->processSpectrum(processingSnapshot, spectra[i], info);
            if (processing_info)
            {
                processing_info[i] = info;
            }
            std::memcpy(buf + i * (*pixels), spectra[i].data(), spectra[i].size() * sizeof(double));
        }
        *frame_count = copyFrames;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_get_spectra_info_from_frame_buffer(terra_handle_t handle, double *spectra,
                                                                        terra_spectrum_frame_info_t *frameInfos,
                                                                        int *frameCount, int *pixels, int autoCheck, terra_spectrum_processing_info_t *processing_info)
    {
        if (processing_info)
        {
            *processing_info = {};
        }
        if (!spectra || !frameInfos || !frameCount || !pixels || *frameCount < 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::IBufferedSpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }

        std::vector<terra::driver::SpectrumFrameInfo> frames;
        terra::core::SpectrumProcessor::Snapshot processingSnapshot;
        terra_spectrum_processing_info_t initialInfo = {};
        const terra_status_t processingStatus = dev->prepareProcessing(processingSnapshot, initialInfo);
        if (processing_info)
        {
            *processing_info = initialInfo;
        }
        if (processingStatus != TERRA_OK)
        {
            return processingStatus;
        }
        dev->prepareBadPixelCorrection();
        const terra_status_t status = executeDeviceEntry(handle, [&]() { return driver->getSpectraInfoFromFrameBuffer(frames, autoCheck != 0); });
        if (status != TERRA_OK)
        {
            return status;
        }

        if (frames.empty())
        {
            *frameCount = 0;
            return TERRA_OK;
        }

        *pixels = static_cast<int>(frames[0].spectrum.size());
        const int copyFrames = std::min(static_cast<int>(frames.size()), *frameCount);
        for (int index = 0; index < copyFrames; ++index)
        {
            terra::driver::SpectrumFrameInfo &frame = frames[static_cast<size_t>(index)];
            if (static_cast<int>(frame.spectrum.size()) != *pixels)
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
            dev->correctBadPixels(frame.spectrum);
            terra_spectrum_processing_info_t info = {};
            dev->processSpectrum(processingSnapshot, frame.spectrum, info);
            if (processing_info)
            {
                processing_info[index] = info;
            }
            std::memcpy(spectra + index * (*pixels), frame.spectrum.data(), frame.spectrum.size() * sizeof(double));
            frameInfos[index].integration_time_ms = frame.integrationTimeMs;
            frameInfos[index].frame_index = frame.frameIndex;
        }
        *frameCount = copyFrames;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_start_spectrum_streaming(terra_handle_t handle, terra_spectrum_cb_t cb, void *user_data)
    {
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        terra::core::SpectrumProcessor::Snapshot processingSnapshot;
        terra_spectrum_processing_info_t initialInfo = {};
        const terra_status_t processingStatus = dev->prepareProcessing(processingSnapshot, initialInfo);
        if (processingStatus != TERRA_OK)
        {
            return processingStatus;
        }
        dev->prepareBadPixelCorrection();
        const std::weak_ptr<terra::core::LogicalDevice> weakDevice = dev;
        return executeDeviceEntry(handle, [&]() { return driver->startSpectrumStreaming(
            [handle, cb, user_data, weakDevice, processingSnapshot](const std::vector<double> &data)
            {
                if (cb)
                {
                    const auto device = weakDevice.lock();
                    if (device)
                    {
                        std::vector<double> scratch;
                        const auto &corrected = device->correctedSpectrum(data, scratch);
                        std::vector<double> output = corrected;
                        terra_spectrum_processing_info_t info = {};
                        auto currentSnapshot = device->processing.snapshot();
                        currentSnapshot.nonlinear = processingSnapshot.nonlinear;
                        currentSnapshot.strayPoints = processingSnapshot.strayPoints;
                        currentSnapshot.serial = processingSnapshot.serial;
                        currentSnapshot.inverted = processingSnapshot.inverted;
                        device->processSpectrum(currentSnapshot, output, info);
                        SpectrumCallbackScope scope;
                        cb(handle, output.data(), static_cast<int32_t>(output.size()), &info, user_data);
                    }
                }
            }); });

    }

    TERRA_API terra_status_t terra_stop_spectrum_streaming(terra_handle_t handle)
    {
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        return executeDeviceEntry(handle, [&]() { return driver->stopSpectrumStreaming(); });
    }

    TERRA_API terra_status_t terra_get_spectrum_stream_status(terra_handle_t handle, terra_spectrum_stream_status_t *status)
    {
        if (!status)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const auto device = getSpectrometer(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return executeDeviceEntry(handle, [&]() { return device->getSpectrumStreamStatus(*status); });
    }

    // ============================================================
    //  激光器操作
    // ============================================================

    TERRA_API terra_status_t terra_laser_set_all_on(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserAllOn(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserAllEnabled(true); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_all_off(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserAllOff(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserAllEnabled(false); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_drive_power_on(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserDrivePowerOn(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserPowerEnabled(true); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_drive_power_off(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserDrivePowerOff(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserPowerEnabled(false); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_emission_on(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserEmissionOn(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->startLaserEmission(); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_emission_off(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserEmissionOff(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->stopLaserEmission(); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_shutter_on(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserShutterOn(); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_shutter_off(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserShutterOff(); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_power_mw(terra_handle_t handle, int mw)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserPower(mw); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserPower(mw); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_drive_current(terra_handle_t handle, int current)
    {
        auto driver = getLaser(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLaserDriveCurrent(current); }) : TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_pwm_power(terra_handle_t handle, int power)
    {
        auto driver = getLaser(handle);
        if (driver)
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserPwmPower(power); });
        }

        auto raman = getRaman(handle);
        return raman ? executeDeviceOperation(handle, [&]() { return raman->setLaserPwmPower(power); }) : TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_pwm_frequency(terra_handle_t handle, int frequency)
    {
        auto driver = getLaser(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLaserPwmFrequency(frequency); }) : TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_pwm_current(terra_handle_t handle, int current)
    {
        auto driver = getLaser(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setLaserPwmCurrent(current); }) : TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_tec_on(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserTecOn(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserTecEnabled(true); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_tec_off(terra_handle_t handle)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserTecOff(); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserTecEnabled(false); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_set_tec_temperature(terra_handle_t handle, int celsius)
    {
        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->setLaserTecTemperature(celsius); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->setLaserTecTemperature(celsius); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_get_tec_temperature(terra_handle_t handle, float *celsius)
    {
        if (!celsius)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        if (auto driver = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return driver->getLaserTecTemperature(*celsius); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->getLaserTecTemperature(*celsius); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_get_status(
        terra_handle_t handle,
        terra_laser_status_t *status,
        uint8_t rawStatus[16])
    {
        if (!status || !rawStatus)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        if (auto driver = getLaser(handle))
        {
            std::vector<uint8_t> rawResponse;
            const terra_status_t result = executeDeviceOperation(handle, [&]() { return driver->getLaserStatus(*status, rawResponse); });
            if (result != TERRA_OK)
            {
                return result;
            }
            if (rawResponse.size() != 16)
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }

            std::memcpy(rawStatus, rawResponse.data(), rawResponse.size());
            return TERRA_OK;
        }

        std::vector<uint8_t> rawResponse;
        auto raman = getRaman(handle);
        if (!raman)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        const terra_status_t result = executeDeviceOperation(handle, [&]() { return raman->getLaserStatus(rawResponse); });
        if (result != TERRA_OK)
        {
            return result;
        }
        if (rawResponse.size() != 16)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        std::memset(status, 0, sizeof(*status));
        status->tec_temperature_sign = rawResponse[0];
        status->tec_temperature_integer = rawResponse[1];
        status->tec_temperature_decimal = rawResponse[2];
        status->tec_pid_p = static_cast<uint16_t>((static_cast<uint16_t>(rawResponse[3]) << 8) | rawResponse[4]);
        status->tec_pid_i = rawResponse[5];
        status->tec_pid_d = rawResponse[6];
        status->tec_current_direction = rawResponse[7];
        status->tec_current_ma = static_cast<uint16_t>((static_cast<uint16_t>(rawResponse[8]) << 8) | rawResponse[9]);
        status->tec_ready_state = rawResponse[10];
        status->tec_target_temperature_sign = rawResponse[11];
        status->tec_target_temperature_integer = rawResponse[12];
        status->pd_amplified_voltage_raw = static_cast<uint16_t>((static_cast<uint16_t>(rawResponse[13]) << 8) | rawResponse[14]);
        status->drive_power_on = rawResponse[15];
        std::memcpy(rawStatus, rawResponse.data(), rawResponse.size());
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_laser_get_max_laser_power_mw(terra_handle_t handle, int *outMaxLaserPowerMw)
    {
        if (!outMaxLaserPowerMw)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        const auto device = terra::facade::HandleRegistry::instance().get(handle);
        if (!device)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        if (auto *laser = dynamic_cast<terra::driver::ILaser *>(device->driver()))
        {
            return executeDeviceOperation(handle, [&]() { return laser->getMaxLaserPower(*outMaxLaserPowerMw); });
        }

        if (auto *raman = dynamic_cast<terra::driver::IRaman *>(device->driver()))
        {
            return executeDeviceOperation(handle, [&]() { return raman->getMaxLaserPower(*outMaxLaserPowerMw); });
        }

        return TERRA_ERR_NOT_SUPPORTED;
    }


    TERRA_API terra_status_t terra_laser_get_power_mw(terra_handle_t handle, int *outPowerMw)
    {
        if (!outPowerMw)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        if (auto laser = getLaser(handle))
        {
            return executeDeviceOperation(handle, [&]() { return laser->getLaserPower(*outPowerMw); });
        }

        if (auto raman = getRaman(handle))
        {
            return executeDeviceOperation(handle, [&]() { return raman->getLaserPower(*outPowerMw); });
        }

        return TERRA_ERR_INVALID_HANDLE;
    }


    TERRA_API terra_status_t terra_laser_is_tec_ready(terra_handle_t handle, int *ready)
    {
        if (!ready)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        *ready = 0;
        bool value = false;
        terra_status_t result = TERRA_ERR_NOT_SUPPORTED;
        if (auto laser = getLaser(handle))
        {
            result = executeDeviceOperation(handle, [&]() { return laser->isLaserTecReady(value); });
        }
        else if (auto raman = getRaman(handle))
        {
            result = executeDeviceOperation(handle, [&]() { return raman->isLaserTecReady(value); });
        }
        if (result == TERRA_OK)
        {
            *ready = value ? 1 : 0;
        }
        return result;
    }

    TERRA_API terra_status_t terra_raman_set_scan_enabled(terra_handle_t handle, int enabled)
    {
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setRamanScanEnabled(enabled != 0); });
    }

    TERRA_API terra_status_t terra_raman_get_battery_temperature(terra_handle_t handle, double *temperature)
    {
        if (!temperature)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return executeDeviceOperation(handle, [&]() { return driver->getBatteryTemperature(*temperature); });
    }

    TERRA_API terra_status_t terra_raman_get_battery_voltage(terra_handle_t handle, uint8_t voltage[2])
    {
        if (!voltage)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::array<uint8_t, 2> value{};
        const terra_status_t result = executeDeviceOperation(handle, [&]() { return driver->getBatteryVoltage(value); });
        if (result == TERRA_OK)
        {
            std::copy(value.begin(), value.end(), voltage);
        }
        return result;
    }

    TERRA_API terra_status_t terra_raman_get_battery_info(terra_handle_t handle, uint8_t info[3])
    {
        if (!info)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::array<uint8_t, 3> value{};
        const terra_status_t result = executeDeviceOperation(handle, [&]() { return driver->getBatteryInfo(value); });
        if (result == TERRA_OK)
        {
            std::copy(value.begin(), value.end(), info);
        }
        return result;
    }

    TERRA_API terra_status_t terra_raman_get_pmic_register_status(terra_handle_t handle, uint8_t status[2])
    {
        if (!status)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::array<uint8_t, 2> value{};
        const terra_status_t result = executeDeviceOperation(handle, [&]() { return driver->getPmicRegisterStatus(value); });
        if (result == TERRA_OK)
        {
            std::copy(value.begin(), value.end(), status);
        }
        return result;
    }

    TERRA_API terra_status_t terra_raman_is_pmic_communication_normal(terra_handle_t handle, int *normal)
    {
        if (!normal)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        bool value = false;
        const terra_status_t result = executeDeviceOperation(handle, [&]() { return driver->isPmicCommunicationNormal(value); });
        if (result == TERRA_OK)
        {
            *normal = value ? 1 : 0;
        }
        return result;
    }

    TERRA_API terra_status_t terra_raman_is_ccd_tec_ready(terra_handle_t handle, int *ready)
    {
        if (!ready)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        bool value = false;
        const terra_status_t result = executeDeviceOperation(handle, [&]() { return driver->isCcdTecReady(value); });
        if (result == TERRA_OK)
        {
            *ready = value ? 1 : 0;
        }
        return result;
    }

    TERRA_API terra_status_t terra_raman_get_shift_gap(terra_handle_t handle, double *gap)
    {
        if (!gap)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return executeDeviceOperation(handle, [&]() { return driver->getRamanShiftGap(*gap); });
    }

    TERRA_API terra_status_t terra_raman_set_shift_gap(terra_handle_t handle, double gap)
    {
        auto driver = getRaman(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        return executeDeviceOperation(handle, [&]() { return driver->setRamanShiftGap(gap); });
    }

    // ============================================================
    //  拉曼系统（虚拟组合）
    // ============================================================

    // 获取组合拉曼绑定的光谱仪句柄；复制结果后释放锁，避免在锁内执行设备 I/O。
    static bool getRamanSpectrometerHandle(terra_handle_t ramanHandle, terra_handle_t &spectrometerHandle)
    {
        std::lock_guard<std::mutex> lock(g_ramanSystemsMutex);
        const auto it = g_ramanSystems.find(ramanHandle);
        if (it == g_ramanSystems.end())
        {
            return false;
        }
        spectrometerHandle = it->second.first;
        return true;
    }

    TERRA_API terra_status_t terra_raman_create_system(terra_handle_t spec_handle, terra_handle_t laser_handle, terra_handle_t *raman_handle)
    {
        if (!raman_handle)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        auto spec_dev = terra::facade::HandleRegistry::instance().get(spec_handle);
        auto laser_dev = terra::facade::HandleRegistry::instance().get(laser_handle);
        if (!spec_dev || !laser_dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        std::lock_guard<std::mutex> lock(g_ramanSystemsMutex);
        terra_handle_t h = g_ramanNextHandle++;
        g_ramanSystems[h] = {spec_handle, laser_handle};
        *raman_handle = h;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_raman_destroy_system(terra_handle_t raman_handle)
    {
        std::lock_guard<std::mutex> lock(g_ramanSystemsMutex);
        g_ramanSystems.erase(raman_handle);
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_raman_acquire(terra_handle_t raman_handle, const terra_acq_param_t *param, double *buf, int *length)
    {
        if (!param || !buf || !length)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        terra_handle_t spectrometerHandle = TERRA_INVALID_HANDLE;
        if (!getRamanSpectrometerHandle(raman_handle, spectrometerHandle))
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto spec_dev = terra::facade::HandleRegistry::instance().get(spectrometerHandle);
        if (!spec_dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        // 简单实现：直接采谱（实际应同时控制激光器）
        return terra_get_spectrum(spectrometerHandle, buf, length, nullptr);
    }

    TERRA_API terra_status_t terra_raman_start_spectrum_streaming(terra_handle_t raman_handle, terra_spectrum_cb_t cb,
                                                                    void *user_data)
    {
        terra_handle_t spectrometerHandle = TERRA_INVALID_HANDLE;
        if (!getRamanSpectrometerHandle(raman_handle, spectrometerHandle))
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return terra_start_spectrum_streaming(spectrometerHandle, cb, user_data);
    }

    TERRA_API terra_status_t terra_raman_stop_spectrum_streaming(terra_handle_t raman_handle)
    {
        terra_handle_t spectrometerHandle = TERRA_INVALID_HANDLE;
        if (!getRamanSpectrometerHandle(raman_handle, spectrometerHandle))
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        return terra_stop_spectrum_streaming(spectrometerHandle);
    }

    // ============================================================
    //  校准与高级操作
    // ============================================================

    TERRA_API terra_status_t terra_calib_set_wavelength(terra_handle_t handle, const double *coeffs, int n)
    {
        if (!coeffs || n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> vec(coeffs, coeffs + n);
        return executeDeviceOperation(handle, [&]() { return driver->setWavelengthCalibrationCoefficient(vec); });
    }

    TERRA_API terra_status_t terra_calib_get_wavelength(terra_handle_t handle, double *coeffs, int *n)
    {
        if (!coeffs || !n || *n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> vec;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getWavelengthCalibrationCoefficient(vec); });
        if (st != TERRA_OK)
        {
            return st;
        }

        int copyLen = std::min(static_cast<int>(vec.size()), *n);
        std::memcpy(coeffs, vec.data(), copyLen * sizeof(double));
        *n = copyLen;
        return TERRA_OK;
    }

    /** @brief 读取指定组，缓冲区必须可容纳四个系数。 */
    TERRA_API terra_status_t terra_calib_get_wavelength_by_group(terra_handle_t handle, int groupId, double *coeffs, int *n)
    {
        if (!coeffs || !n || *n < 4 || groupId < 0 || groupId > 2)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        std::vector<double> values;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getWavelengthCalicoeffByGroup(groupId, values); });
        if (status != TERRA_OK)
        {
            return status;
        }
        if (!terra::driver::WavelengthGroups::validValues(values))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        std::memcpy(coeffs, values.data(), 4 * sizeof(double));
        *n = 4;
        return TERRA_OK;
    }

    /** @brief 写入指定组，激光器不支持此接口。 */
    TERRA_API terra_status_t terra_calib_set_wavelength_by_group(terra_handle_t handle, int groupId, const double *coeffs, int n)
    {
        if (!coeffs || n != 4 || groupId < 0 || groupId > 2)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const std::vector<double> values(coeffs, coeffs + n);
        if (!terra::driver::WavelengthGroups::validValues(values))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setWavelengthCalicoeffByGroup(groupId, values); }) : TERRA_ERR_NOT_SUPPORTED;
    }

    /** @brief 切换当前连接的波长计算系数组，不写入设备。 */
    TERRA_API terra_status_t terra_calib_set_active_wavelength_group(terra_handle_t handle, int groupId)
    {
        if (groupId < 0 || groupId > 2)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setActiveWavelengthCalicoeff(groupId); }) : TERRA_ERR_NOT_SUPPORTED;
    }

    TERRA_API terra_status_t terra_calib_set_nonlinear(terra_handle_t handle, const double *coeffs, int n)
    {
        if (!coeffs || n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> vec(coeffs, coeffs + n);
        return executeDeviceOperation(handle, [&]() { return driver->setNonlinearCalibrationCoefficient(vec); });
    }

    TERRA_API terra_status_t terra_calib_get_nonlinear(terra_handle_t handle, double *coeffs, int *n)
    {
        if (!coeffs || !n || *n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> vec;
        auto st = executeDeviceOperation(handle, [&]() { return driver->getNonlinearCalibrationCoefficient(vec); });
        if (st != TERRA_OK)
        {
            return st;
        }

        int copyLen = std::min(static_cast<int>(vec.size()), *n);
        std::memcpy(coeffs, vec.data(), copyLen * sizeof(double));
        *n = copyLen;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_calib_set_raman_shift(terra_handle_t handle, const double *coeffs, int n)
    {
        if (!coeffs || n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<double> vec(coeffs, coeffs + n);
        return executeDeviceOperation(handle, [&]() { return driver->setRamanShiftCalibrationCoefficient(vec); });
    }

    TERRA_API terra_status_t terra_calib_get_raman_shift(terra_handle_t handle, double *coeffs, int *n)
    {
        if (!coeffs || !n || *n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::vector<double> values;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getRamanShiftCalibrationCoefficient(values); });
        if (status != TERRA_OK)
        {
            return status;
        }
        const int count = std::min(*n, static_cast<int>(values.size()));
        std::memcpy(coeffs, values.data(), static_cast<size_t>(count) * sizeof(double));
        *n = count;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_calib_set_y_axis(terra_handle_t handle, const double *coeffs, int n)
    {
        if (!coeffs || n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setYAxisCalibrationCoefficient(std::vector<double>(coeffs, coeffs + n)); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_calib_get_y_axis(terra_handle_t handle, double *coeffs, int *n)
    {
        if (!coeffs || !n || *n <= 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        if (!driver)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }
        std::vector<double> values;
        const auto status = executeDeviceOperation(handle, [&]() { return driver->getYAxisCalibrationCoefficient(values); });
        if (status != TERRA_OK)
        {
            return status;
        }
        const int count = std::min(*n, static_cast<int>(values.size()));
        std::memcpy(coeffs, values.data(), static_cast<size_t>(count) * sizeof(double));
        *n = count;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_calib_set_nonlinear_order(terra_handle_t handle, int order)
    {
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->setNonlinearCalibrationOrder(order); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_calib_get_nonlinear_order(terra_handle_t handle, int *order)
    {
        if (!order)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto driver = getSpectrometer(handle);
        return driver ? executeDeviceOperation(handle, [&]() { return driver->getNonlinearCalibrationOrder(*order); }) : TERRA_ERR_INVALID_HANDLE;
    }

    TERRA_API terra_status_t terra_calib_set_bad_pixels(terra_handle_t handle, const int32_t *pts, int n)
    {
        if (!pts || n < 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<int> vec(pts, pts + n);
        dev->prepareBadPixelCorrection();
        return dev->executeOperation([&](terra::driver::IDevice &)
        {
            const terra_status_t status = driver->setBadPixels(vec);
            if (status == TERRA_OK)
            {
                dev->updateBadPixels(vec);
            }
            return status;
        });
    }

    TERRA_API terra_status_t terra_calib_get_bad_pixels(terra_handle_t handle, int32_t *pts, int *n)
    {
        if (!pts || !n || *n < 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        auto dev = terra::facade::HandleRegistry::instance().get(handle);
        if (!dev)
        {
            return TERRA_ERR_INVALID_HANDLE;
        }

        auto driver = dynamic_cast<terra::driver::ISpectrometer *>(dev->driver());
        if (!driver)
        {
            return TERRA_ERR_INVALID_PARAM;
        }

        std::vector<int> vec;
        dev->prepareBadPixelCorrection();
        const terra_status_t st = dev->executeOperation([&](terra::driver::IDevice &)
        {
            const terra_status_t status = driver->getBadPixels(vec);
            if (status == TERRA_OK)
            {
                dev->updateBadPixels(vec);
            }
            return status;
        });
        if (st != TERRA_OK)
        {
            return st;
        }

        int copyLen = std::min(static_cast<int>(vec.size()), *n);
        std::memcpy(pts, vec.data(), copyLen * sizeof(int));
        *n = copyLen;
        return TERRA_OK;
    }

    TERRA_API terra_status_t terra_calib_set_acn_correction(terra_handle_t handle, const double coeffs[4])
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

} // extern "C"
