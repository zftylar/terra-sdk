#include "LogicalDevice.h"
#include "../utils/Logger.h"
#include "../drivers/interfaces/ISpectrometer.hpp"
#include "../utils/BadPixelCorrection.hpp"

namespace terra::core
{
terra_status_t LogicalDevice::prepareProcessing(SpectrumProcessor::Snapshot &snapshot, terra_spectrum_processing_info_t &info)
{
    snapshot = processing.snapshot();
    info = {};
    info.requested_flags = snapshot.flags;
    if (!snapshot.flags)
    {
        return TERRA_OK;
    }
    const terra_status_t status = executeOperation([&](driver::IDevice &device)
    {
        auto *spectrometer = dynamic_cast<driver::ISpectrometer *>(&device);
        if (!spectrometer)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        int pixels = 0;
        terra_status_t result = spectrometer->getPixelCount(pixels);
        if (result != TERRA_OK)
        {
            return result;
        }
        if (snapshot.flags & TERRA_PROCESS_BACKGROUND)
        {
            result = spectrometer->getSpectrumInversion(snapshot.inverted);
            if (result != TERRA_OK)
            {
                return result;
            }
        }
        const terra_status_t dependency = SpectrumProcessor::validate(snapshot, pixels, info);
        if (dependency == TERRA_ERR_BACKGROUND_REQUIRED || dependency == TERRA_ERR_BACKGROUND_MISMATCH
            || dependency == TERRA_ERR_PROCESSING_DEPENDENCY)
        {
            return dependency;
        }
        if (snapshot.flags & TERRA_PROCESS_NONLINEAR)
        {
            result = spectrometer->getNonlinearCalibrationCoefficient(snapshot.nonlinear);
            if (result != TERRA_OK)
            {
                info.failed_stage = TERRA_PROCESS_NONLINEAR;
                return result;
            }
        }
        if (snapshot.flags & TERRA_PROCESS_STRAY_LIGHT)
        {
            result = spectrometer->getStrayLightPoints(snapshot.strayPoints);
            if (result != TERRA_OK)
            {
                info.failed_stage = TERRA_PROCESS_STRAY_LIGHT;
                return result;
            }
        }
        if (snapshot.flags & TERRA_PROCESS_DARK_CURRENT)
        {
            result = device.getSerialNumber(snapshot.serial);
            if (result != TERRA_OK)
            {
                info.failed_stage = TERRA_PROCESS_DARK_CURRENT;
                return result;
            }
        }
        return SpectrumProcessor::validate(snapshot, pixels, info);
    });
    if (status != TERRA_OK)
    {
        info.processing_status = status;
        logging::warn("SpectrumProcessor", "Configuration invalid: stage=" + std::to_string(info.failed_stage)
                      + ", status=" + std::to_string(status));
    }
    return status;
}

void LogicalDevice::processSpectrum(const SpectrumProcessor::Snapshot &snapshot, std::vector<double> &spectrum,
                                    terra_spectrum_processing_info_t &info) const
{
    // 回调帧也检查实际长度，防止设备响应长度与配置不一致造成越界。
    if (SpectrumProcessor::validate(snapshot, static_cast<int>(spectrum.size()), info) == TERRA_OK)
    {
        SpectrumProcessor::process(snapshot, spectrum, info);
    }
    if (info.processing_status != TERRA_OK)
    {
        logging::warn("SpectrumProcessor", "Processing failed: stage=" + std::to_string(info.failed_stage)
                      + ", status=" + std::to_string(info.processing_status)
                      + ", applied=" + std::to_string(info.applied_flags));
    }
}

void LogicalDevice::prepareBadPixelCorrection()
{
    {
        std::lock_guard<std::mutex> lock(badPixelMutex_);
        if (badPixelsLoaded_)
        {
            return;
        }
    }
    executeOperation([this](driver::IDevice &device)
    {
        auto *spectrometer = dynamic_cast<driver::ISpectrometer *>(&device);
        if (!spectrometer || spectrometer->correctsBadPixelsInternally())
        {
            updateBadPixels({});
            return TERRA_OK;
        }
        bool loadPixels = false;
        {
            std::lock_guard<std::mutex> lock(badPixelMutex_);
            loadPixels = !badPixelsLoaded_;
        }
        if (loadPixels)
        {
            std::vector<int> pixels;
            const terra_status_t status = spectrometer->getBadPixels(pixels);
            if (status != TERRA_OK && status != TERRA_ERR_NOT_SUPPORTED && status != TERRA_ERR_INVALID_RESPONSE)
            {
                return status;
            }
            if (status != TERRA_OK)
            {
                pixels.clear();
            }
            bool inverted = false;
            if (spectrometer->getSpectrumInversion(inverted) == TERRA_OK)
            {
                updateBadPixelInversion(inverted);
            }
            updateBadPixels(pixels);
        }
        return TERRA_OK;
    });
}

void LogicalDevice::updateBadPixels(const std::vector<int> &pixels)
{
    auto *spectrometer = dynamic_cast<driver::ISpectrometer *>(driver_.get());
    std::lock_guard<std::mutex> lock(badPixelMutex_);
    if (spectrometer && !spectrometer->correctsBadPixelsInternally())
    {
        badPixels_ = pixels;
        utils::normalizeBadPixels(badPixels_);
    }
    badPixelsLoaded_ = true;
}

void LogicalDevice::updateBadPixelInversion(bool inverted)
{
    std::lock_guard<std::mutex> lock(badPixelMutex_);
    badPixelInverted_ = inverted;
}

void LogicalDevice::correctBadPixels(std::vector<double> &spectrum) const
{
    std::lock_guard<std::mutex> lock(badPixelMutex_);
    utils::correctBadPixels(spectrum, badPixels_, badPixelInverted_);
}

const std::vector<double> &LogicalDevice::correctedSpectrum(const std::vector<double> &spectrum, std::vector<double> &scratch) const
{
    std::lock_guard<std::mutex> lock(badPixelMutex_);
    if (badPixels_.empty())
    {
        return spectrum;
    }
    scratch = spectrum;
    utils::correctBadPixels(scratch, badPixels_, badPixelInverted_);
    return scratch;
}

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
