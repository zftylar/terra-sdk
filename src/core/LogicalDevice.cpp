#include "LogicalDevice.h"
#include "../drivers/interfaces/ISpectrometer.hpp"

namespace terra::core
{
LogicalDevice::LogicalDevice(const std::shared_ptr<driver::IDevice> &driver, uint16_t vendorId,
                             uint16_t productId, bool hasUsbIdentifiers)
    : driver_(driver), vendorId_(vendorId), productId_(productId), hasUsbIdentifiers_(hasUsbIdentifiers)
{
    auto *scheduled = dynamic_cast<driver::IDeviceOperationExecutor *>(driver_.get());
    if (scheduled)
    {
        operationProxy_.reset(new driver::DeviceOperationProxy(driver_, scheduled->deviceOperationExecutor()));
    }
}

terra_status_t LogicalDevice::executeOperation(const std::function<terra_status_t(driver::IDevice &)> &operation) const
{
    if (!driver_ || !operation)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    return operationProxy_ ? operationProxy_->execute(operation) : operation(*driver_);
}

terra_status_t LogicalDevice::executeEntry(const std::function<terra_status_t(driver::IDevice &)> &operation) const
{
    if (!driver_ || !operation)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    return operationProxy_ ? operationProxy_->executeEntry(operation) : operation(*driver_);
}

terra_status_t LogicalDevice::open()
{
    return driver_ ? driver_->open() : TERRA_ERR_INVALID_PARAM;
}

terra_status_t LogicalDevice::close()
{
    std::lock_guard<std::mutex> lock(closeMutex_);
    if (closed_)
    {
        return TERRA_OK;
    }
    const terra_status_t status = driver_ ? driver_->close() : TERRA_OK;
    if (status == TERRA_OK)
    {
        closed_ = true;
    }
    return status;
}

bool LogicalDevice::isOpen() const
{
    return driver_ && driver_->isOpen();
}

terra_device_type_t LogicalDevice::deviceType() const
{
    return driver_ ? driver_->deviceType() : TERRA_DEV_UNKNOWN;
}

terra_capability_t LogicalDevice::capabilities() const
{
    return driver_ ? driver_->capabilities() : TERRA_CAP_NONE;
}

int LogicalDevice::pixelCount() const
{
    const auto *spectrometer = dynamic_cast<driver::ISpectrometer *>(driver_.get());
    if (!spectrometer)
    {
        return 0;
    }

    int pixelCount = 0;
    const terra_status_t status = executeOperation([&](driver::IDevice &device)
    {
        const driver::ISpectrometer *target = dynamic_cast<const driver::ISpectrometer *>(&device);
        return target ? target->getPixelCount(pixelCount) : TERRA_ERR_INVALID_PARAM;
    });
    return status == TERRA_OK ? pixelCount : 0;
}

terra_status_t LogicalDevice::getVendorId(uint16_t &vendorId) const
{
    if (!hasUsbIdentifiers_)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    vendorId = vendorId_;
    return TERRA_OK;
}

terra_status_t LogicalDevice::getProductId(uint16_t &productId) const
{
    if (!hasUsbIdentifiers_)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    productId = productId_;
    return TERRA_OK;
}

std::string LogicalDevice::getSerialNumber() const
{
    std::lock_guard<std::mutex> lock(serialMutex_);
    if (!cachedSn_.empty())
    {
        return cachedSn_;
    }
    if (driver_)
    {
        std::string sn;
        if (executeOperation([&sn](driver::IDevice &device) { return device.getSerialNumber(sn); }) == TERRA_OK)
        {
            cachedSn_ = sn;
        }
    }
    return cachedSn_;
}

} // namespace terra::core
