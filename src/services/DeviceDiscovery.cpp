#include <terra/terra.h>
#include "DiscoveryService.h"
#include "../core/DeviceModelConfigData.h"
#include "../utils/Logger.h"
#if defined(_WIN32)
#include "../transports/serial/SerialTransportWin32.h"
#include <windows.h>
#else
#include "../transports/serial/SerialTransportPosix.h"
#include <glob.h>
#endif
#include <algorithm>
#include <cstring>
#include <string>
#include <thread>
#include <chrono>
#include <vector>

namespace
{
/** 将字符串复制到以零结尾的固定长度字段。 */
template <size_t N>
void copyText(char (&target)[N], const std::string &source)
{
    const size_t length = (std::min)(N - 1, source.size());
    std::memcpy(target, source.data(), length);
    target[length] = 0;
}

/** 枚举系统当前存在的串口，不尝试打开设备。 */
std::vector<std::string> serialPorts()
{
    std::vector<std::string> ports;
#if defined(_WIN32)
    std::vector<char> names(65536);
    if (QueryDosDeviceA(nullptr, names.data(), static_cast<DWORD>(names.size())) != 0)
    {
        for (const char *name = names.data(); *name; name += std::strlen(name) + 1)
        {
            if (std::strncmp(name, "COM", 3) == 0 && name[3] >= '0' && name[3] <= '9')
            {
                ports.push_back(name);
            }
        }
    }
#else
    const char *patterns[] = {"/dev/ttyUSB*", "/dev/ttyACM*", "/dev/ttyS*"};
    for (const char *pattern : patterns)
    {
        glob_t matches = {};
        if (glob(pattern, 0, nullptr, &matches) == 0)
        {
            for (size_t index = 0; index < matches.gl_pathc; ++index)
            {
                ports.push_back(matches.gl_pathv[index]);
            }
        }
        globfree(&matches);
    }
#endif
    std::sort(ports.begin(), ports.end());
    return ports;
}
}

extern "C" TERRA_API terra_status_t terra_discover_devices(const terra_discovery_options_t *options,
    terra_discovery_device_info_t *devices, int capacity, int *count)
{
    if (!count)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *count = 0;
    if (capacity < 0 || (capacity > 0 && !devices))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    terra_discovery_options_t settings = {};
    if (options)
    {
        if (options->struct_size < sizeof(settings) || !std::memchr(options->local_ip, 0, sizeof(options->local_ip)))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        settings = *options;
    }
    if (settings.transports & ~static_cast<uint32_t>(TERRA_DISCOVERY_ALL)
        || settings.timeout_ms < 0 || settings.serial_timeout_ms < 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t selected = settings.transports ? settings.transports : static_cast<uint32_t>(TERRA_DISCOVERY_ALL);
    std::vector<terra_discovery_device_info_t> results;
    bool completed = false;
    terra_status_t error = TERRA_ERR_DEVICE_IO;
    try
    {
        if (selected & TERRA_DISCOVERY_USB)
        {
            // 独立平衡默认libusb上下文引用，不改变SDK已有连接的生命周期。
            const int status = libusb_init(nullptr);
            if (status == 0)
            {
                auto scanned = terra::services::DiscoveryService::instance().scanUsbDevices();
                for (auto &device : scanned)
                {
                    terra_discovery_device_info_t info = {};
                    info.transport = TERRA_DISCOVERY_USB;
                    info.type = device.profile.deviceType == terra::core::TerraDeviceType::LASER ? TERRA_DEV_LASER_USB
                        : device.profile.deviceType == terra::core::TerraDeviceType::RAMAN ? TERRA_DEV_RAMAN_USB
                        : TERRA_DEV_SPECTROMETER_USB;
                    copyText(info.serial_number, device.profile.serialNumber);
                    copyText(info.model, device.profile.modelName);
                    libusb_device *usb = libusb_get_device(device.handle);
                    info.usb_bus = libusb_get_bus_number(usb);
                    info.usb_address = libusb_get_device_address(usb);
                    libusb_release_interface(device.handle, 0);
                    libusb_close(device.handle);
                    results.push_back(info);
                }
                libusb_exit(nullptr);
                completed = true;
            }
        }
        if (selected & TERRA_DISCOVERY_SERIAL)
        {
            for (const auto &port : serialPorts())
            {
                terra_serial_laser_param_t parameters = {};
                copyText(parameters.port_name, port);
                parameters.baud_rate = 115200;
                parameters.read_timeout_ms = settings.serial_timeout_ms ? settings.serial_timeout_ms : 300;
                parameters.write_timeout_ms = parameters.read_timeout_ms;
#if defined(_WIN32)
                terra::transport::SerialTransportWin32 serial(parameters);
#else
                terra::transport::SerialTransportPosix serial(parameters);
#endif
                if (serial.open() != TERRA_OK)
                {
                    continue;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
                std::vector<uint8_t> request(18, 0);
                request[0] = 0x05;
                std::vector<uint8_t> response;
                const terra_status_t status = serial.transfer(request, response, 16, parameters.read_timeout_ms);
                serial.close();
                if (status != TERRA_OK || response.size() != 16)
                {
                    continue;
                }
                std::string sn(response.begin(), std::find(response.begin(), response.end(), 0));
                while (!sn.empty() && sn.back() == ' ')
                {
                    sn.pop_back();
                }
                for (const auto &config : terra::core::LASER_MODEL_CONFIGS)
                {
                    if (sn.size() >= 4 && sn.substr(0, 4) == config.modelName)
                    {
                        terra_discovery_device_info_t info = {};
                        info.transport = TERRA_DISCOVERY_SERIAL;
                        info.type = TERRA_DEV_LASER_SERIAL;
                        info.baud_rate = parameters.baud_rate;
                        copyText(info.address, port);
                        copyText(info.serial_number, sn);
                        copyText(info.model, config.modelName);
                        results.push_back(info);
                        break;
                    }
                }
            }
            completed = true;
        }
        if (selected & TERRA_DISCOVERY_NET)
        {
            std::vector<terra_net_discovery_info_t> network(256);
            int found = 0;
            const terra_status_t status = terra_discover_net_devices(settings.local_ip,
                settings.timeout_ms ? settings.timeout_ms : 1000, network.data(), static_cast<int>(network.size()), &found);
            if (status == TERRA_OK)
            {
                completed = true;
                for (int index = 0; index < found; ++index)
                {
                    terra_discovery_device_info_t info = {};
                    info.transport = TERRA_DISCOVERY_NET;
                    info.type = TERRA_DEV_SPECTROMETER_NET;
                    info.port = 5001;
                    copyText(info.serial_number, network[index].serial_number);
                    copyText(info.address, network[index].remote_ip);
                    copyText(info.local_ip, network[index].local_ip);
                    copyText(info.model, network[index].device_family == TERRA_NET_DEVICE_FAMILY_QCAT ? "QCAT" : "QCAM");
                    results.push_back(info);
                }
            }
            else
            {
                error = status;
                terra::logging::warn("Discovery", "Network discovery failed, status=" + std::to_string(status));
            }
        }
        *count = static_cast<int>(results.size());
        const int written = (std::min)(capacity, *count);
        for (int index = 0; index < written; ++index)
        {
            devices[index] = results[index];
        }
        return completed ? TERRA_OK : error;
    }
    catch (...)
    {
        return TERRA_ERR_INTERNAL;
    }
}
