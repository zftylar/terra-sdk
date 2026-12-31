#include "SdkContext.h"
#include "../../include/terra/terra_status.h"
#include "../../include/terra/terra_types.h"
#include "../core/ModelProfile.h"
#include "../drivers/factory/NetSpectrometerFactory.h"
#include "../drivers/factory/LaserFactory.h"
#include "../drivers/factory/SpectrometerFactory.h"
#include "../services/DiscoveryService.h"
#include "../transports/usb/UsbTransport.h"
#include "../utils/Logger.h"
#include "HandleRegistry.h"
#include <map>
#include "../../libs/include/libusb.h"

namespace terra::facade
{
std::atomic<bool> SdkContext::initialized_{false};
bool SdkContext::usbInitialized_ = false;
std::mutex SdkContext::initializationMutex_;
std::mutex SdkContext::usbConnectionMutex_;
std::mutex SdkContext::lifecycleMutex_;
std::condition_variable SdkContext::lifecycleCondition_;
bool SdkContext::shuttingDown_ = false;
bool SdkContext::factoryMode_ = false;
terra_status_t SdkContext::lastShutdownStatus_ = TERRA_OK;
int SdkContext::activeConnections_ = 0;

// 连接与退出之间建立生命周期屏障，不在全局锁内执行设备 I/O。
SdkContext::ConnectionGuard::ConnectionGuard() : acquired_(false)
{
    std::lock_guard<std::mutex> lock(lifecycleMutex_);
    if (!shuttingDown_)
    {
        ++activeConnections_;
        acquired_ = true;
    }
}

SdkContext::ConnectionGuard::~ConnectionGuard()
{
    if (acquired_)
    {
        std::lock_guard<std::mutex> lock(lifecycleMutex_);
        --activeConnections_;
        lifecycleCondition_.notify_all();
    }
}

bool SdkContext::ConnectionGuard::acquired() const
{
    return acquired_;
}

terra_status_t SdkContext::ensureInitialized()
{
    std::lock_guard<std::mutex> lock(initializationMutex_);
    if (initialized_)
    {
        return TERRA_OK;
    }

    logging::init();
    const int usbStatus = libusb_init(nullptr);
    if (usbStatus != LIBUSB_SUCCESS)
    {
        logging::error("SDK", "libusb_init failed: " + std::string(libusb_error_name(usbStatus)));
        logging::shutdown();
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    usbInitialized_ = true;
    core::ModelProfileRegistry::instance();
    initialized_ = true;
    return TERRA_OK;
}

terra_status_t SdkContext::setFactoryMode(bool enabled)
{
    std::lock_guard<std::mutex> lock(lifecycleMutex_);
    if (shuttingDown_ || activeConnections_ != 0 || !HandleRegistry::instance().getAllHandles().empty())
    {
        return TERRA_ERR_BUSY;
    }
    factoryMode_ = enabled;
    return TERRA_OK;
}

terra_status_t SdkContext::shutdown()
{
    {
        std::unique_lock<std::mutex> lock(lifecycleMutex_);
        if (shuttingDown_)
        {
            lifecycleCondition_.wait(lock, []() { return !shuttingDown_; });
            return lastShutdownStatus_;
        }
        shuttingDown_ = true;
        lifecycleCondition_.wait(lock, []() { return activeConnections_ == 0; });
    }
    const terra_status_t closeStatus = closeAllDevices();
    if (closeStatus != TERRA_OK)
    {
        std::lock_guard<std::mutex> lock(lifecycleMutex_);
        lastShutdownStatus_ = closeStatus;
        shuttingDown_ = false;
        lifecycleCondition_.notify_all();
        return closeStatus;
    }
    logging::shutdown();
    if (usbInitialized_)
    {
        libusb_exit(nullptr);
        usbInitialized_ = false;
    }
    initialized_ = false;
    {
        std::lock_guard<std::mutex> lock(lifecycleMutex_);
        factoryMode_ = false;
        lastShutdownStatus_ = TERRA_OK;
        shuttingDown_ = false;
        lifecycleCondition_.notify_all();
    }
    return TERRA_OK;
}

bool SdkContext::isInitialized()
{
    return initialized_;
}

terra_status_t SdkContext::connectUsbDevices(terra_handle_t *handles, int *count, int maxCount)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!handles || !count || maxCount <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *count = 0;

    std::lock_guard<std::mutex> lock(usbConnectionMutex_);

    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }

    return scanAndOpenUsbDevices(handles, count, maxCount);
}

terra_status_t SdkContext::connectUsbDeviceAt(int bus, int address, const char *serial, terra_handle_t *handle)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!handle || ((!serial || !*serial) && !factoryMode_) || bus < 0 || bus > 255 || address < 0 || address > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *handle = TERRA_INVALID_HANDLE;
    std::lock_guard<std::mutex> lock(usbConnectionMutex_);
    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }
    if (serial && *serial && findBySerial(serial, handle) == TERRA_OK)
    {
        return TERRA_OK;
    }
    int count = 0;
    const terra_status_t status = scanAndOpenUsbDevices(handle, &count, 1, bus, address, serial && *serial ? serial : nullptr);
    return status == TERRA_OK && count == 0 ? TERRA_ERR_DEVICE_NOT_FOUND : status;
}

terra_status_t SdkContext::connectUsbDeviceByPort(int bus, const uint8_t *ports, int portCount,
                                                const char *serial, terra_handle_t *handle)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!handle || ((!serial || !*serial) && !factoryMode_) || !ports || portCount < 1 || portCount > 7 || bus < 0 || bus > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *handle = TERRA_INVALID_HANDLE;
    for (int index = 0; index < portCount; ++index)
    {
        if (ports[index] == 0)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
    }
    std::lock_guard<std::mutex> lock(usbConnectionMutex_);
    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }
    if (serial && *serial && findBySerial(serial, handle) == TERRA_OK)
    {
        return TERRA_OK;
    }
    int count = 0;
    const terra_status_t status = scanAndOpenUsbDevices(handle, &count, 1, bus, -1, serial && *serial ? serial : nullptr, ports, portCount);
    return status == TERRA_OK && count == 0 ? TERRA_ERR_DEVICE_NOT_FOUND : status;
}

terra_status_t SdkContext::connectUsbDeviceBySerial(const char *serial, terra_handle_t *handle)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!handle || !serial || !*serial)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *handle = TERRA_INVALID_HANDLE;
    std::lock_guard<std::mutex> lock(usbConnectionMutex_);
    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }
    if (findBySerial(serial, handle) == TERRA_OK)
    {
        return TERRA_OK;
    }
    int count = 0;
    const terra_status_t status = scanAndOpenUsbDevices(handle, &count, 1, -1, -1, serial);
    return status == TERRA_OK && count == 0 ? TERRA_ERR_DEVICE_NOT_FOUND : status;
}

terra_status_t SdkContext::scanAndOpenUsbDevices(terra_handle_t *handles, int *count, int maxCount,
                                               int bus, int address, const char *serial, const uint8_t *ports, int portCount)
{
    auto scanned = services::DiscoveryService::instance().scanUsbDevices(bus, address, serial, ports, portCount, factoryMode_);

    // USB 连接锁保护物理位置映射；旧句柄在查询时验证，避免空序列号设备互相复用。
    static std::map<std::string, terra_handle_t> physicalHandles;
    int cnt = 0;
    for (auto &item : scanned)
    {
        if (cnt >= maxCount)
        {
            libusb_release_interface(item.handle, 0);
            libusb_close(item.handle);
            continue;
        }

        terra_handle_t existingHandle = TERRA_INVALID_HANDLE;
        libusb_device *usbDevice = libusb_get_device(item.handle);
        uint8_t physicalPorts[7] = {};
        const int physicalPortCount = libusb_get_port_numbers(usbDevice, physicalPorts, sizeof(physicalPorts));
        std::string physicalKey = std::to_string(libusb_get_bus_number(usbDevice));
        for (int index = 0; index < physicalPortCount; ++index)
        {
            physicalKey += ":" + std::to_string(physicalPorts[index]);
        }
        if (physicalPortCount <= 0)
        {
            physicalKey += ":address:" + std::to_string(libusb_get_device_address(usbDevice));
        }
        const auto previous = physicalHandles.find(physicalKey);
        if (previous != physicalHandles.end() && HandleRegistry::instance().get(previous->second))
        {
            existingHandle = previous->second;
        }
        const terra_status_t findStatus = existingHandle != TERRA_INVALID_HANDLE ? TERRA_OK :
            (item.configurationOnly || item.profile.serialNumber.empty() ? TERRA_ERR_DEVICE_NOT_FOUND :
             findBySerial(item.profile.serialNumber.c_str(), &existingHandle));
        if (findStatus == TERRA_OK)
        {
            libusb_release_interface(item.handle, 0);
            libusb_close(item.handle);
            handles[cnt++] = existingHandle;
            logging::info("SDK", "reused: " + item.profile.modelName + " / " + item.profile.serialNumber);
            continue;
        }

        /****换成设备工厂，工厂根据sn创建对应型号的类对象 start*****/
        auto driver = driver::SpectrometerFactory::create(item);
        if (!driver)
        {
            libusb_release_interface(item.handle, 0);
            libusb_close(item.handle);
            logging::error("SDK", "SpectrometerFactory::create failed for SN: " + item.profile.serialNumber);
            continue;
        }

        auto logDevice = std::make_shared<core::LogicalDevice>(
            driver, item.profile.vendorId, item.profile.productId, true);
        const terra_status_t openStatus = logDevice->open();
        if (openStatus != TERRA_OK)
        {
            logging::warn("SDK", "LogicalDevice open failed: " + item.profile.serialNumber + " status=" + std::to_string(openStatus));
            continue;
        }
        /****换成设备工厂，工厂根据sn创建对应型号的类对象 end*****/

        terra_handle_t h = HandleRegistry::instance().allocate(logDevice);
        physicalHandles[physicalKey] = h;
        handles[cnt++] = h;
        logging::info("SDK", "registered: " + item.profile.modelName + " / " + item.profile.serialNumber);
    }

    *count = cnt;
    logging::info("SDK", "USB connection finished: connected=" + std::to_string(cnt));
    return TERRA_OK;
}

terra_status_t SdkContext::connectNetDevice(const terra_net_param_t *param, terra_handle_t *h)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!param || !h)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *h = TERRA_INVALID_HANDLE;

    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }
    std::shared_ptr<driver::IDevice> netDriver;
    terra_status_t status = driver::NetSpectrometerFactory::create(*param, netDriver, factoryMode_);
    if (status != TERRA_OK)
    {
        return status;
    }
    std::shared_ptr<core::LogicalDevice> device(new core::LogicalDevice(netDriver));
    status = device->open();
    if (status != TERRA_OK)
    {
        device->close();
        return status;
    }
    *h = HandleRegistry::instance().allocate(device);
    return TERRA_OK;
}

terra_status_t SdkContext::connectTcpDevice(const terra_net_param_t *param, terra_handle_t *h)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!param || !h)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *h = TERRA_INVALID_HANDLE;

    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }
    std::shared_ptr<driver::IDevice> netDriver;
    terra_status_t status = driver::NetSpectrometerFactory::createTcp(*param, netDriver, factoryMode_);
    if (status != TERRA_OK)
    {
        return status;
    }
    std::shared_ptr<core::LogicalDevice> device(new core::LogicalDevice(netDriver));
    status = device->open();
    if (status != TERRA_OK)
    {
        device->close();
        return status;
    }
    *h = HandleRegistry::instance().allocate(device);
    return TERRA_OK;
}

terra_status_t SdkContext::connectSerialLaser(const terra_serial_laser_param_t *param, terra_handle_t *h)
{
    ConnectionGuard connection;
    if (!connection.acquired())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!param || !h)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *h = TERRA_INVALID_HANDLE;

    const terra_status_t initStatus = ensureInitialized();
    if (initStatus != TERRA_OK)
    {
        return initStatus;
    }
    std::shared_ptr<driver::IDevice> laserDriver;
    const terra_status_t createStatus = driver::LaserFactory::createSerialLaser(*param, laserDriver);
    if (createStatus != TERRA_OK)
    {
        return createStatus;
    }

    std::shared_ptr<core::LogicalDevice> device(new core::LogicalDevice(laserDriver));
    const terra_status_t openStatus = device->open();
    if (openStatus != TERRA_OK)
    {
        device->close();
        return openStatus;
    }

    *h = HandleRegistry::instance().allocate(device);
    return TERRA_OK;
}

terra_status_t SdkContext::findBySerial(const char *sn, terra_handle_t *h)
{
    if (!initialized_)
    {
        return TERRA_ERR_NOT_INITIALIZED;
    }
    if (!sn || !h)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    auto &reg = HandleRegistry::instance();
    auto handles = reg.getAllHandles();
    for (auto hnd : handles)
    {
        auto dev = reg.get(hnd);
        if (dev && dev->getSerialNumber() == sn)
        {
            *h = hnd;
            return TERRA_OK;
        }
    }
    return TERRA_ERR_DEVICE_NOT_FOUND;
}

terra_status_t SdkContext::closeDevice(terra_handle_t h)
{
    if (!initialized_)
    {
        return TERRA_ERR_NOT_INITIALIZED;
    }
    auto dev = HandleRegistry::instance().get(h);
    if (!dev)
    {
        return TERRA_ERR_INVALID_HANDLE;
    }
    const terra_status_t status = dev->close();
    if (status == TERRA_OK)
    {
        HandleRegistry::instance().release(h);
    }
    return status;
}

terra_status_t SdkContext::closeAllDevices()
{
    if (!initialized_)
    {
        return TERRA_OK;
    }
    auto &reg = HandleRegistry::instance();
    auto handles = reg.getAllHandles();

    terra_status_t firstError = TERRA_OK;
    for (auto h : handles)
    {
        auto dev = reg.get(h);
        if (dev)
        {
            logging::info("SDK", "Closing device " + std::to_string(h));
            const terra_status_t status = dev->close();
            if (status == TERRA_OK)
            {
                reg.release(h);
            }
            else if (firstError == TERRA_OK)
            {
                firstError = status;
            }
        }
    }

    return firstError;
}

terra_status_t SdkContext::getDeviceInfo(terra_handle_t h, terra_device_info_t *info)
{
    if (!initialized_)
    {
        return TERRA_ERR_NOT_INITIALIZED;
    }
    if (!info)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    auto dev = HandleRegistry::instance().get(h);
    if (!dev)
    {
        return TERRA_ERR_INVALID_HANDLE;
    }
    std::memset(info, 0, sizeof(*info));
    info->type = dev->deviceType();
    info->pixel_count = dev->pixelCount();
    // info->adc_bits = dev->getccd();

    auto sn = dev->getSerialNumber();
    std::strncpy(info->serial_number, sn.c_str(), sizeof(info->serial_number) - 1);
    // USB光谱仪型号由序列号前4位确定，与SpectrometerFactory的型号选择规则一致。
    // Keep the public model field consistent with driver selection.
    const std::string model = sn.size() >= 4 ? sn.substr(0, 4) : std::string();
    std::strncpy(info->model, model.c_str(), sizeof(info->model) - 1);

    // 查询固件版本等
    // Read the firmware version exposed by the device driver.
    std::string fwver;
    auto drvr = dev->driver();
    if (drvr)
    {
        drvr->getFirmwareVersion(fwver);
        std::strncpy(info->firmware_version, fwver.c_str(), sizeof(info->firmware_version) - 1);
    }

    return TERRA_OK;
}

terra_status_t SdkContext::getCapabilities(terra_handle_t h, terra_capability_t *caps)
{
    if (!initialized_)
    {
        return TERRA_ERR_NOT_INITIALIZED;
    }
    if (!caps)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto dev = HandleRegistry::instance().get(h);
    if (!dev)
    {
        return TERRA_ERR_INVALID_HANDLE;
    }
    *caps = dev->capabilities();
    return TERRA_OK;
}

} // namespace terra::facade
