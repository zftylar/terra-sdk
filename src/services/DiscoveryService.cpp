#include "DiscoveryService.h"
#include "../utils/Logger.h"

#include <cstring>
#include <sstream>
#include <iomanip>

namespace terra::services
{
namespace
{
// 将物理端口路径格式化为可与调用方枚举结果逐项比较的列表。
std::string formatPorts(const uint8_t *ports, int count)
{
    std::ostringstream text;
    text << "[";
    for (int index = 0; ports && index < count; ++index)
    {
        if (index != 0)
        {
            text << ",";
        }
        text << static_cast<int>(ports[index]);
    }
    text << "]";
    return text.str();
}
}

DiscoveryService &DiscoveryService::instance()
{
    static DiscoveryService svc;
    return svc;
}

std::vector<ScannedUsbDevice> DiscoveryService::scanUsbDevices(int bus, int address, const char *serial, const uint8_t *ports, int portCount, bool factoryMode)
{
    std::vector<ScannedUsbDevice> result;

    logging::info("USB", "scan started: bus=" + std::to_string(bus) + " address=" + std::to_string(address)
                              + " portNumbers=" + (ports ? formatPorts(ports, portCount) : "any")
                              + " serial=" + (serial ? std::string(serial) : "any") + " factoryMode=" + std::to_string(factoryMode));
    int matchedCount = 0;
    int positionCount = 0;
    libusb_device **devs = nullptr;
    ssize_t cnt = libusb_get_device_list(nullptr, &devs);
    if (cnt < 0)
    {
        logging::error("USB", "enumeration failed: " + std::string(libusb_error_name(static_cast<int>(cnt))));
        return result;
    }

    struct KnownDevice
    {
        uint16_t vid, pid;
    };
    static const KnownDevice kKnownDevices[] = {
        {0x4658, 0x0010},
        {0x4658, 0x0030},
        {0x04B4, 0x1004},
        {0x04B4, 0x8613},
    };

    libusb_device *dev = nullptr;
    int i = 0;
    while ((dev = devs[i++]) != nullptr)
    {
        const int actualBus = libusb_get_bus_number(dev);
        const int actualAddress = libusb_get_device_address(dev);
        uint8_t actualPorts[7] = {};
        const int actualCount = libusb_get_port_numbers(dev, actualPorts, sizeof(actualPorts));
        libusb_device_descriptor desc{};
        const int descriptorStatus = libusb_get_device_descriptor(dev, &desc);
        std::ostringstream details;
        details << "enumerated device: bus=" << actualBus << " address=" << actualAddress
                << " portNumbers=" << formatPorts(actualPorts, actualCount);
        if (actualCount < 0)
        {
            details << " portError=" << libusb_error_name(actualCount);
        }
        if (descriptorStatus == LIBUSB_SUCCESS)
        {
            details << " vid=0x" << std::hex << std::uppercase << std::setfill('0') << std::setw(4) << desc.idVendor
                    << " pid=0x" << std::setw(4) << desc.idProduct;
        }
        else
        {
            details << " descriptorError=" << libusb_error_name(descriptorStatus);
        }
        std::string skipReason;
        if (bus >= 0 && actualBus != bus)
        {
            skipReason = "bus mismatch";
        }
        else if (ports && (actualCount != portCount || std::memcmp(ports, actualPorts, portCount) != 0))
        {
            skipReason = "port path mismatch";
        }
        else if (!ports && address >= 0 && actualAddress != address)
        {
            skipReason = "address mismatch";
        }
        if (!skipReason.empty())
        {
            logging::info("USB", details.str() + " skipped: " + skipReason);
            continue;
        }
        logging::info("USB", details.str() + " position matched");
        ++positionCount;
        if (descriptorStatus < 0)
        {
            logging::warn("USB", "read descriptor failed: " + std::string(libusb_error_name(descriptorStatus)));
            continue;
        }

        const uint16_t vid = desc.idVendor;
        const uint16_t pid = desc.idProduct;

        bool matched = false;
        for (const auto &kd : kKnownDevices)
        {
            if (kd.vid == vid && kd.pid == pid)
            {
                matched = true;
                break;
            }
        }
        if (!matched)
        {
            logging::info("USB", "skipped unsupported VID/PID: vid=" + std::to_string(vid) + " pid=" + std::to_string(pid));
            continue;
        }

        ++matchedCount;
        logging::info("USB", "matched vid=" + std::to_string(vid) + " pid=" + std::to_string(pid));

        // ── 2. open + 配置 + claim ─────────────────────────────────
        libusb_device_handle *handle = nullptr;
        const int openResult = libusb_open(dev, &handle);
        if (openResult != LIBUSB_SUCCESS)
        {
            logging::warn("USB", "libusb_open failed: " + std::string(libusb_error_name(openResult)));
            continue;
        }
        // Linux/USB-IP 下设备通常已处于配置 1；再次设置会返回 LIBUSB_ERROR_BUSY，
        // 此时不能把一个可用设备误判为打开失败。
        int activeConfiguration = 0;
        const int getConfigurationResult = libusb_get_configuration(handle, &activeConfiguration);
        if (getConfigurationResult != LIBUSB_SUCCESS)
        {
            logging::warn("USB", "get_configuration failed: " + std::string(libusb_error_name(getConfigurationResult)));
            libusb_close(handle);
            continue;
        }
        const int setConfigurationResult = activeConfiguration == 1 ? LIBUSB_SUCCESS : libusb_set_configuration(handle, 1);
        if (setConfigurationResult != LIBUSB_SUCCESS)
        {
            logging::warn("USB", "set_configuration failed: " + std::string(libusb_error_name(setConfigurationResult)));
            libusb_close(handle);
            continue;
        }
        const int claimResult = libusb_claim_interface(handle, 0);
        if (claimResult != LIBUSB_SUCCESS)
        {
            logging::warn("USB", "claim_interface failed: " + std::string(libusb_error_name(claimResult)));
            libusb_close(handle);
            continue;
        }

        // ── 3. 读 USB 字符串描述符 ────────────────────────────────
        char data[256] = {0};
        libusb_get_string_descriptor_ascii(handle, desc.iManufacturer, (unsigned char *)data, sizeof(data));
        std::string manufacturer = data;
        memset(data, 0, sizeof(data));
        libusb_get_string_descriptor_ascii(handle, desc.iProduct, (unsigned char *)data, sizeof(data));
        std::string product = data;
        memset(data, 0, sizeof(data));
        libusb_get_string_descriptor_ascii(handle, desc.iSerialNumber, (unsigned char *)data, sizeof(data));
        std::string version = data;

        // ── 4. 创建临时 Transport 获取业务序列号 ──────────────────
        //    临时对象，只用于查序列号，不拥有 handle 所有权
        std::string serialNumber;
        {
            transport::UsbTransport tmpTransport(handle);
            tmpTransport.getSerialNumber(serialNumber);
            // tmpTransport 析构，但 handle 仍有效（需确认析构不 close handle）
        }

        if (serialNumber.empty() && !factoryMode)
        {
            logging::warn("USB", "getSerialNumber failed");
            libusb_release_interface(handle, 0);
            libusb_close(handle);
            continue;
        }
        if (serial && serialNumber != serial)
        {
            logging::warn("USB", "serial mismatch: expected=" + std::string(serial) + " actual=" + serialNumber);
            libusb_release_interface(handle, 0);
            libusb_close(handle);
            continue;
        }
        logging::info("USB", "serialNumber: " + serialNumber);

        // ── 5. 查询 ModelProfile ──────────────────────────────────
        auto profileOpt = core::getModelProfileBySerialNumber(serialNumber);
        if (!profileOpt && !factoryMode)
        {
            logging::warn("USB", "unknown serial: " + serialNumber);
            libusb_release_interface(handle, 0);
            libusb_close(handle);
            continue;
        }

        // ── 6. 补充 Profile 字段并打包返回 ───────────────────────
        ScannedUsbDevice scanned;
        scanned.configurationOnly = !profileOpt;
        scanned.profile = profileOpt ? *profileOpt : core::ModelProfile{};
        scanned.profile.serialNumber = serialNumber;
        scanned.profile.vendorId = vid;
        scanned.profile.productId = pid;
        scanned.profile.manufacturer = manufacturer;
        scanned.profile.product = product;
        scanned.profile.version = version;
        scanned.handle = handle; // ✅ handle 传出，由 SdkContext 管理

        result.push_back(std::move(scanned));
    }

    logging::info("USB", "scan finished: enumerated=" + std::to_string(cnt) + " positionMatched=" + std::to_string(positionCount)
                              + " vidPidMatched=" + std::to_string(matchedCount) + " candidates=" + std::to_string(result.size()));
    if (result.empty())
    {
        logging::warn("USB", "No usable USB device: check position/VID/PID matches and preceding open, claim or serial errors");
    }
    libusb_free_device_list(devs, 1);
    // libusb默认上下文由SdkContext统一管理，所有设备关闭后在SDK关闭阶段释放。
    return result;
}

bool DiscoveryService::isSpectrometerUsb(uint16_t vid, uint16_t pid)
{
    return vid == SPEC_VID && pid == SPEC_PID_USB;
}

bool DiscoveryService::isLaserUsb(uint16_t vid, uint16_t pid)
{
    return vid == LASER_VID && pid == LASER_PID_USB;
}

} // namespace terra::services
