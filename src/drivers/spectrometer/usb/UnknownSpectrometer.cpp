#include "UnknownSpectrometer.h"
#include "UsbMotherboardPowerInitializer.h"
#include "../../../utils/AlgorithmHelper.h"
#include "../../../utils/Logger.h"
#include "../../../utils/utils.h"
#include "../../cmd/cmd_spectrometer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <thread>

namespace terra::driver
{
namespace
{
thread_local const UnknownSpectrometer *callbackDevice = nullptr; // 当前线程正在执行的设备回调。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待分发回调的最大帧数。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志最短间隔。
}

namespace
{
const int RESPONSE_DATA_LENGTH = 16;

// 将固定长度设备响应转换为以第一个 '\0' 截断的字符串。
std::string responseToString(const std::vector<uint8_t> &response)
{
    const std::vector<uint8_t>::const_iterator end = std::find(response.begin(), response.end(), 0);
    return std::string(response.begin(), end);
}
} // namespace

#define USB_DISPATCH_TO_DEVICE(...)                                                                                       \
    if (closing_)                                                                                                         \
    {                                                                                                                     \
        return TERRA_ERR_DEVICE_CLOSED;                                                                                   \
    }                                                                                                                     \
    if (!commandExecutor_.isWorkerThread())                                                                               \
    {                                                                                                                     \
        return commandExecutor_.execute(__VA_ARGS__);                                                                     \
    }

UnknownSpectrometer::UnknownSpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile,
                                         const std::shared_ptr<transport::ITransport> &transport, bool configurationOnly)
    : configurationOnly_(configurationOnly), profile_(modelProfile), transport_(transport)
{
}

UnknownSpectrometer::~UnknownSpectrometer()
{
    UnknownSpectrometer::close();
}

terra_status_t UnknownSpectrometer::open()
{
    if (!commandExecutor_.isWorkerThread())
    {
        closing_ = false;
        stopRequested_ = false;
        const terra_status_t startStatus = commandExecutor_.start();
        if (startStatus != TERRA_OK)
        {
            return startStatus;
        }
        return commandExecutor_.execute([this]() { return open(); });
    }

    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (opened_)
    {
        return TERRA_OK;
    }
    auto st = transport_->open();
    if (st != TERRA_OK)
    {
        return st;
    }
    opened_ = true;
    st = configurationOnly_ ? TERRA_OK : initializeDevice();
    if (st != TERRA_OK)
    {
        transport_->close();
        opened_ = false;
        return st;
    }
    startCallbackDispatcher();
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::initMotherboardPower()
{
    const std::shared_ptr<transport::IUsbTransport> usbTransport = std::dynamic_pointer_cast<transport::IUsbTransport>(transport_);
    if (!usbTransport)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    return UsbMotherboardPowerInitializer::initialize(usbTransport);
}

terra_status_t UnknownSpectrometer::initializeDevice()
{
    std::string serialNumber;
    terra_status_t status = getSerialNumber(serialNumber);
    if (status != TERRA_OK)
    {
        return status;
    }
    applyModelProfileForSerialNumber(serialNumber);

    bool motherboardControlSupported = false;
    status = isSupportMotherboardControl(motherboardControlSupported);
    if (status == TERRA_OK && motherboardControlSupported)
    {
        status = initMotherboardPower();
        if (status != TERRA_OK)
        {
            logging::warn("UnknownSpectrometer", "initMotherboardPower failed during initialization, status=" + std::to_string(status));
        }
    }
    else if (status != TERRA_OK && status != TERRA_ERR_NOT_SUPPORTED)
    {
        logging::warn("UnknownSpectrometer", "isSupportMotherboardControl failed during initialization, status=" + std::to_string(status));
    }

    std::string firmwareVersion;
    status = getFirmwareVersion(firmwareVersion);
    if (status != TERRA_OK)
    {
        logging::warn("UnknownSpectrometer", "getFirmwareVersion failed during initialization, status=" + std::to_string(status));
    }

    return TERRA_OK;
}

void UnknownSpectrometer::applyModelProfileForSerialNumber(const std::string &serialNumber)
{
    usesModelConfig_ = false;
    if (configurationOnly_)
    {
        return;
    }
    if (serialNumber.empty())
    {
        return;
    }

    const std::optional<core::ModelProfile> matchedProfile = core::getModelProfileBySerialNumber(serialNumber);
    if (!matchedProfile || matchedProfile->deviceType != core::TerraDeviceType::SPECTROMETER ||
        matchedProfile->pixelCount <= 0 || matchedProfile->integrationRatio <= 0.0)
    {
        logging::warn("UnknownSpectrometer", "serial number does not match a usable spectrometer profile: " + serialNumber);
        return;
    }

    const uint16_t vendorId = profile_ ? profile_->vendorId : 0;
    const uint16_t productId = profile_ ? profile_->productId : 0;
    profile_.reset(new core::ModelProfile(*matchedProfile));
    profile_->vendorId = vendorId;
    profile_->productId = productId;
    usesModelConfig_ = true;
    wavelengths_.clear();
    wavenumbers_.clear();
    wavelengthCoefficients_.clear();
    ramanShiftCoefficients_.clear();
    logging::info("UnknownSpectrometer", "matched model profile: " + profile_->modelName);
}

bool UnknownSpectrometer::hasRecognizedSpectrometerProfile() const
{
    return usesModelConfig_ && profile_ && profile_->deviceType == core::TerraDeviceType::SPECTROMETER &&
           profile_->pixelCount > 0 && profile_->integrationRatio > 0.0;
}

terra_status_t UnknownSpectrometer::close()
{
    if (callbackDevice == this)
    {
        return TERRA_ERR_BUSY;
    }
    if (!commandExecutor_.isWorkerThread())
    {
        std::lock_guard<std::mutex> closeLock(closeMutex_);
        closing_ = true;
        const terra_status_t status = commandExecutor_.shutdownWithFinalizer([this]() { return close(); });
        stopCallbackDispatcher();
        return status == TERRA_ERR_DEVICE_CLOSED ? TERRA_OK : status;
    }

    if (!opened_)
    {
        return TERRA_OK;
    }
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        streamRunning_ = false;
    }
    transport_->close();
    opened_ = false;
    return TERRA_OK;
}

bool UnknownSpectrometer::isOpen() const
{
    return opened_;
}

terra_status_t UnknownSpectrometer::getSerialNumber(std::string &sn)
{
    USB_DISPATCH_TO_DEVICE([this, &sn]() { return getSerialNumber(sn); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status =
        transport_->transfer(SpectrometerCmd::cmd_get_serial_number, response, RESPONSE_DATA_LENGTH);
    if (status == TERRA_OK)
    {
        sn = responseToString(response);
    }
    return status;
}

terra_status_t UnknownSpectrometer::setSerialNumber(const std::string &sn)
{
    USB_DISPATCH_TO_DEVICE([this, &sn]() { return setSerialNumber(sn); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (sn.empty() || sn.size() > RESPONSE_DATA_LENGTH)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_serial_number;
    command.insert(command.end(), sn.begin(), sn.end());
    const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(command, 18));
    if (status == TERRA_OK)
    {
        applyModelProfileForSerialNumber(sn);
    }
    return status;
}

terra_status_t UnknownSpectrometer::getFirmwareVersion(std::string &ver)
{
    USB_DISPATCH_TO_DEVICE([this, &ver]() { return getFirmwareVersion(ver); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status =
        transport_->transfer(SpectrometerCmd::cmd_get_firmware_version, response, RESPONSE_DATA_LENGTH);
    if (status == TERRA_OK)
    {
        ver = responseToString(response);
    }
    return status;
}

terra_status_t UnknownSpectrometer::getFpgaVersion(std::string &ver)
{
    USB_DISPATCH_TO_DEVICE([this, &ver]() { return getFpgaVersion(ver); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const std::shared_ptr<transport::IUsbTransport> usbTransport =
        std::dynamic_pointer_cast<transport::IUsbTransport>(transport_);
    if (!usbTransport)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    std::vector<uint8_t> response(RESPONSE_DATA_LENGTH, 0);
    const terra_status_t status = usbTransport->controlTransfer(SpectrometerCmd::cmd_get_fpga_version[0], response);
    if (status == TERRA_OK)
    {
        ver = responseToString(response);
    }
    return status;
}

terra_status_t UnknownSpectrometer::setIntegrationTime(double ms)
{
    USB_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    if (ms <= 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    const double integrationTime = std::max(ms, profile_->minIntegrationTimeMs);
    const int rawIntegrationTime = Terra::doubleToInt(integrationTime * profile_->integrationRatio);
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_integration_time;
    const std::vector<uint8_t> payload = Terra::intToByteVector(Terra::intToUint32Safe(rawIntegrationTime));
    command.insert(command.end(), payload.begin(), payload.end());

    const terra_status_t status = transport_->write(command);
    if (status == TERRA_OK)
    {
        integrationTimeMs_ = integrationTime;
        hasIntegrationTimeMs_ = true;
    }
    return status;
}

terra_status_t UnknownSpectrometer::setFirmwareVersion(const std::string &version)
{
    USB_DISPATCH_TO_DEVICE([this, &version]() { return setFirmwareVersion(version); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (version.empty() || version.size() > RESPONSE_DATA_LENGTH)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_firmware_version;
    command.insert(command.end(), version.begin(), version.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(command, 18));
}

terra_status_t UnknownSpectrometer::getIntegrationTime(double &ms)
{
    USB_DISPATCH_TO_DEVICE([this, &ms]() { return getIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    const std::shared_ptr<transport::IUsbTransport> usbTransport =
        std::dynamic_pointer_cast<transport::IUsbTransport>(transport_);
    if (!usbTransport)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    std::vector<uint8_t> response(10, 0);
    const terra_status_t status = usbTransport->controlTransfer(SpectrometerCmd::cmd_get_integration_time[0], response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 4)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    const std::vector<uint8_t> payload(response.end() - 4, response.end());
    ms = static_cast<double>(Terra::vectorToInt(payload)) / profile_->integrationRatio;
    integrationTimeMs_ = ms;
    hasIntegrationTimeMs_ = true;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getMinMaxIntegrationTime(double &min, double &max) const
{
    if (!hasRecognizedSpectrometerProfile())
    {
        min = 0.0;
        max = 0.0;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    min = profile_->minIntegrationTimeMs;
    max = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setAverageTimes(int times)
{
    USB_DISPATCH_TO_DEVICE([this, times]() { return setAverageTimes(times); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (times <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    averageTimes_ = times;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setTriggerMode(int mode)
{
    USB_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!(capabilities() & TERRA_CAP_TRIGGER))
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    if (mode < 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_trigger_mode;
    command.push_back(static_cast<uint8_t>(mode));
    const auto status = transport_->write(command);
    if (status == TERRA_OK)
    {
        triggerMode_ = mode;
    }
    return status;
}

terra_status_t UnknownSpectrometer::getWavelengths(std::vector<double> &wavelengths)
{
    USB_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    if (wavelengths_.empty())
    {
        if (wavelengthCoefficients_.empty())
        {
            std::vector<double> coefficients;
            const terra_status_t status = getWavelengthCalicoeffByGroup(activeWavelengthGroup_, coefficients);
            if (status != TERRA_OK)
            {
                return status;
            }
            if (coefficients.empty())
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
            wavelengthCoefficients_ = coefficients;
        }

        wavelengths_.resize(static_cast<size_t>(profile_->pixelCount));
        for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
        {
            const double wavelength = Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), wavelengthCoefficients_);
            wavelengths_[static_cast<size_t>(pixel)] = std::round(wavelength * 10000.0) / 10000.0;
        }
    }

    wavelengths = wavelengths_;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getWavenumbers(std::vector<double> &wavenumbers)
{
    USB_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    if (wavenumbers_.empty())
    {
        if (wavelengths_.empty())
        {
            const terra_status_t status = getWavelengths(wavelengths_);
            if (status != TERRA_OK)
            {
                return status;
            }
        }

        const size_t zeroCount = static_cast<size_t>(std::count(ramanShiftCoefficients_.begin(),
                                                                  ramanShiftCoefficients_.end(), 0.0));
        const bool hasRamanShiftCoefficients = !ramanShiftCoefficients_.empty() && zeroCount <= 1;
        int excitedWaveLength = 0;
        if (!hasRamanShiftCoefficients)
        {
            const terra_status_t status = IDevice::getExcitedWaveLength(excitedWaveLength);
            if (status != TERRA_OK)
            {
                return status;
            }
            if (excitedWaveLength <= 0)
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
        }

        wavenumbers_.resize(wavelengths_.size());
        for (size_t pixel = 0; pixel < wavelengths_.size(); ++pixel)
        {
            if (hasRamanShiftCoefficients)
            {
                const double wavenumber =
                    Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), ramanShiftCoefficients_);
                wavenumbers_[pixel] = std::floor(wavenumber * 10000.0) / 10000.0;
                continue;
            }

            if (wavelengths_[pixel] <= 0.0)
            {
                wavenumbers_.clear();
                return TERRA_ERR_INVALID_RESPONSE;
            }

            const double wavenumber = 1.0e7 / static_cast<double>(excitedWaveLength) - 1.0e7 / wavelengths_[pixel];
            wavenumbers_[pixel] = std::floor(wavenumber * 100.0) / 100.0;
        }
    }

    wavenumbers = wavenumbers_;
    return TERRA_OK;
}

// 通用光谱协议通过 0xDD 查询就绪，外触发等待可由停止或关闭打断。
terra_status_t UnknownSpectrometer::waitForSpectrumReady()
{
    const auto usbTransport = std::dynamic_pointer_cast<transport::IUsbTransport>(transport_);
    if (!usbTransport)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    const double timeoutMs = (std::max)(1000.0, integrationTimeMs_ * 5.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int>(timeoutMs));
    for (;;)
    {
        if (closing_ || stopRequested_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        std::vector<uint8_t> response(RESPONSE_DATA_LENGTH, 0);
        const auto status = usbTransport->controlTransfer(SpectrometerCmd::cmd_check_spectrum_status[0], response);
        if (status != TERRA_OK && status != TERRA_ERR_INVALID_RESPONSE)
        {
            return status;
        }
        if (status == TERRA_OK && !response.empty() && response[0] == 0x11)
        {
            return TERRA_OK;
        }
        if (triggerMode_ == 0 && std::chrono::steady_clock::now() >= deadline)
        {
            return TERRA_ERR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

terra_status_t UnknownSpectrometer::getSpectrum(std::vector<double> &spectrum)
{
    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (streamRunning_)
        {
            return TERRA_ERR_STREAM_ACTIVE;
        }
        return commandExecutor_.execute([this, &spectrum]()
        {
            return getSpectrum(spectrum);
        });
    }

    // 单次采集即使由 C API 事务在设备线程内调用，也必须复位已完成停止的标记。
    if (!streamRunning_)
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        if (closing_ || streamStopWaiters_ != 0)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        stopRequested_ = false;
    }

    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    spectrum.clear();
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!hasRecognizedSpectrometerProfile())
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    const int sampleCount = (std::max)(1, averageTimes_);
    std::vector<double> sum(static_cast<size_t>(profile_->pixelCount), 0.0);
    const int frameBytes = profile_->pixelCount * 2;
    for (int sample = 0; sample < sampleCount; ++sample)
    {
        if (triggerMode_ != 0)
        {
            const auto readyStatus = waitForSpectrumReady();
            if (readyStatus != TERRA_OK)
            {
                return readyStatus;
            }
        }
        logging::spectrumReadDebug("UnknownSpectrometer", profile_->serialNumber, 0, 1);
        const terra_status_t writeStatus = transport_->write(SpectrometerCmd::cmd_read_spectrum, 0);
        if (writeStatus != TERRA_OK)
        {
            return writeStatus;
        }
        std::vector<uint8_t> raw;
        int actual = 0;
        const int timeoutMs = hasIntegrationTimeMs_
                                  ? static_cast<int>((std::max)(1000.0, integrationTimeMs_ * 5.0))
                                  : 1000;
        const terra_status_t readStatus = transport_->read(raw, frameBytes, actual, timeoutMs);
        if (readStatus != TERRA_OK)
        {
            return readStatus;
        }
        if (actual != frameBytes || raw.size() != static_cast<size_t>(frameBytes))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
        {
            const size_t offset = static_cast<size_t>(pixel) * 2;
            sum[static_cast<size_t>(pixel)] += static_cast<double>(
                static_cast<uint16_t>(raw[offset]) | (static_cast<uint16_t>(raw[offset + 1]) << 8));
        }
        const terra_status_t clearStatus = clearFrameBuffer();
        if (clearStatus != TERRA_OK)
        {
            return clearStatus;
        }
    }
    spectrum.resize(sum.size());
    for (size_t pixel = 0; pixel < sum.size(); ++pixel)
    {
        spectrum[pixel] = sampleCount > 1 ? std::trunc(sum[pixel] / sampleCount) : sum[pixel];
    }
    if (spectrumInverted_)
    {
        std::reverse(spectrum.begin(), spectrum.end());
    }
    return TERRA_OK;
}

// 清理单帧设备缓存时，用当前积分时间重新配置设备。
terra_status_t UnknownSpectrometer::clearFrameBuffer()
{
    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (streamRunning_)
        {
            return TERRA_ERR_STREAM_ACTIVE;
        }
        return commandExecutor_.execute([this]() { return clearFrameBuffer(); });
    }
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    if (!hasIntegrationTimeMs_)
    {
        double integrationTimeMs = 0.0;
        const terra_status_t status = getIntegrationTime(integrationTimeMs);
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    return setIntegrationTime(integrationTimeMs_);
}

// 读取单帧光谱，并封装为只含一帧的二维结果。
terra_status_t UnknownSpectrometer::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
{
    (void)autoCheck;
    spectra.clear();
    std::vector<double> spectrum;
    const terra_status_t status = getSpectrum(spectrum);
    if (status == TERRA_OK)
    {
        spectra.push_back(spectrum);
    }
    return status;
}

terra_status_t UnknownSpectrometer::startSpectrumStreaming(const SpectrumCallback &cb)
{
    USB_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (streamRunning_ || !cb)
    {
        return TERRA_ERR_STREAM_ACTIVE;
    }
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (streamStopping_ || streamStopWaiters_ != 0)
    {
        return TERRA_ERR_BUSY;
    }
    const terra_status_t status = commandExecutor_.postAcquisition([this]() { return acquireStreamingSpectrum(); });
    if (status != TERRA_OK)
    {
        return status;
    }
    streamCallback_ = cb;
    droppedCallbackFrames_ = 0;
    stopRequested_ = false;
    streamLastError_ = TERRA_OK;
    lastDropWarning_ = std::chrono::steady_clock::time_point();
    streamRunning_ = true;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::stopSpectrumStreaming()
{
    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        const bool fromCallback = callbackDevice == this;
        {
            std::lock_guard<std::mutex> lock(cbMutex_);
            stopRequested_ = true;
            if (!fromCallback)
            {
                ++streamStopWaiters_;
            }
        }
        const terra_status_t status = commandExecutor_.executeStop([this]() { return stopSpectrumStreaming(); });
        if (!fromCallback)
        {
            std::unique_lock<std::mutex> lock(cbMutex_);
            if (status == TERRA_OK)
            {
                callbackCondition_.wait(lock, [this]() { return !callbackActive_; });
            }
            --streamStopWaiters_;
            if (!callbackActive_ && streamStopWaiters_ == 0)
            {
                streamStopping_ = false;
            }
        }
        return status;
    }

    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        stopRequested_ = true;
        streamRunning_ = false;
        streamStopping_ = callbackActive_ || streamStopWaiters_ != 0;
        streamCallback_ = SpectrumCallback();
        callbackEvents_.clear();
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
{
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (closing_ || !opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    status.running = streamRunning_ ? 1 : 0;
    status.last_error = streamLastError_;
    status.dropped_frames = static_cast<uint64_t>(droppedCallbackFrames_);
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::acquireStreamingSpectrum()
{
    if (!streamRunning_ || !opened_)
    {
        return TERRA_OK;
    }
    std::vector<double> spectrum;
    const terra_status_t status = getSpectrum(spectrum);
    if (closing_ || stopRequested_)
    {
        return TERRA_OK;
    }
    if (status != TERRA_OK)
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        streamRunning_ = false;
        streamLastError_ = status;
        streamStopping_ = callbackActive_;
        streamCallback_ = SpectrumCallback();
        callbackEvents_.clear();
        return status;
    }
    if (status == TERRA_OK)
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        if (streamCallback_)
        {
            if (callbackEvents_.size() == CALLBACK_QUEUE_LIMIT)
            {
                callbackEvents_.pop_front();
                ++droppedCallbackFrames_;
                const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
                if (lastDropWarning_ == std::chrono::steady_clock::time_point()
                    || now - lastDropWarning_ >= std::chrono::seconds(DROP_WARNING_INTERVAL_SECONDS))
                {
                    lastDropWarning_ = now;
                    logging::warn("UnknownSpectrometer", "Streaming queue full; dropped=" + std::to_string(droppedCallbackFrames_));
                }
            }
            callbackEvents_.push_back(std::move(spectrum));
            callbackCondition_.notify_one();
        }
    }
    if (streamRunning_ && opened_)
    {
        const terra_status_t next = commandExecutor_.postAcquisition([this]() { return acquireStreamingSpectrum(); });
        if (next != TERRA_OK)
        {
            std::lock_guard<std::mutex> lock(cbMutex_);
            streamRunning_ = false;
            streamLastError_ = next;
            streamStopping_ = callbackActive_;
            streamCallback_ = SpectrumCallback();
            callbackEvents_.clear();
            return next;
        }
    }
    return status;
}

void UnknownSpectrometer::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&UnknownSpectrometer::callbackLoop, this);
}

void UnknownSpectrometer::stopCallbackDispatcher()
{
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        callbackStopping_ = true;
        callbackEvents_.clear();
        streamCallback_ = SpectrumCallback();
    }
    callbackCondition_.notify_all();
    if (callbackThread_.joinable())
    {
        callbackThread_.join();
    }
}

void UnknownSpectrometer::callbackLoop()
{
    for (;;)
    {
        SpectrumCallback callback;
        std::vector<double> spectrum;
        {
            std::unique_lock<std::mutex> lock(cbMutex_);
            callbackCondition_.wait(lock, [this]() { return callbackStopping_ || !callbackEvents_.empty(); });
            if (callbackStopping_)
            {
                return;
            }
            spectrum = std::move(callbackEvents_.front());
            callbackEvents_.pop_front();
            callback = streamCallback_;
            callbackActive_ = static_cast<bool>(callback);
        }
        if (callback)
        {
            const UnknownSpectrometer *previousCallbackDevice = callbackDevice;
            callbackDevice = this;
            try
            {
                callback(spectrum);
            }
            catch (...)
            {
            }
            callbackDevice = previousCallbackDevice;
            {
                std::lock_guard<std::mutex> lock(cbMutex_);
                callbackActive_ = false;
                if (streamStopWaiters_ == 0)
                {
                    streamStopping_ = false;
                }
            }
            callbackCondition_.notify_all();
        }
    }
}

// 切组只更新运行期状态，不覆盖任何一组设备系数。
terra_status_t UnknownSpectrometer::setActiveWavelengthCalicoeff(int groupId)
{
    USB_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<double> coefficients;
    const terra_status_t status = getWavelengthCalicoeffByGroup(groupId, coefficients);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (!WavelengthGroups::validValues(coefficients))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    activeWavelengthGroup_ = groupId;
    wavelengthCoefficients_ = coefficients;
    wavelengths_.clear();
    wavenumbers_.clear();
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t UnknownSpectrometer::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 参数存储地址由协议确定，读写系数不依赖序列号或型号配置。

    std::vector<double> valuesRead;
    const std::vector<std::vector<uint8_t>> requests = WavelengthGroups::commands(groupId, false);
    for (const std::vector<uint8_t> &request : requests)
    {
        std::vector<uint8_t> response;
        const terra_status_t status = transport_->transfer(request, response, RESPONSE_DATA_LENGTH);
        if (status != TERRA_OK)
        {
            return status;
        }
        double coefficient = 0.0;
        if (!WavelengthGroups::parse(response, coefficient))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        valuesRead.push_back(coefficient);
    }
    if (groupId == activeWavelengthGroup_)
    {
        wavelengthCoefficients_ = valuesRead;
    }
    coeffs = valuesRead;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t UnknownSpectrometer::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId) || !WavelengthGroups::validValues(coeffs))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 参数存储地址由协议确定，读写系数不依赖序列号或型号配置。

    std::vector<std::vector<uint8_t>> requests = WavelengthGroups::commands(groupId, true);
    if (requests.size() != coeffs.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    // 写入可能部分成功，先使当前组缓存失效。
    if (groupId == activeWavelengthGroup_)
    {
        wavelengthCoefficients_.clear();
        wavelengths_.clear();
        wavenumbers_.clear();
    }
    for (size_t index = 0; index < coeffs.size(); ++index)
    {
        std::string payload;
        const terra_status_t formatStatus =
            utils::AlgorithmHelper::formatCoefficientPayload(coeffs[index], 18 - requests[index].size(), payload);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        requests[index].insert(requests[index].end(), payload.begin(), payload.end());
        const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(requests[index], 18));
        if (status != TERRA_OK)
        {
            return status;
        }
    }

    if (groupId == activeWavelengthGroup_)
    {
        wavelengthCoefficients_ = coeffs;
    }
    wavelengths_.clear();
    wavenumbers_.clear();
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return getNonlinearCalibrationCoefficient(coeffs); });
    std::vector<double> values;
    terra_status_t status = opened_ ? TERRA_OK : TERRA_ERR_DEVICE_CLOSED;
    if (status == TERRA_OK)
    {
        for (const std::vector<uint8_t> &request : SpectrometerCmd::cmd_get_nonlinear_calibration_coefficient)
        {
            std::vector<uint8_t> response;
            status = transport_->transfer(request, response, RESPONSE_DATA_LENGTH);
            if (status != TERRA_OK)
            {
                values.clear();
                break;
            }
            const std::vector<uint8_t>::const_iterator end = std::find(response.cbegin(), response.cend(), 0);
            try
            {
                values.push_back(std::stod(std::string(response.cbegin(), end)));
            }
            catch (...)
            {
                values.clear();
                status = TERRA_ERR_INVALID_RESPONSE;
                break;
            }
        }
    }
    applyNonlinearCoefficients("UnknownSpectrometer", status, values, coeffs);
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return setNonlinearCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const std::vector<std::vector<uint8_t>> &commands = SpectrometerCmd::cmd_set_nonlinear_calibration_coefficient;
    if (coeffs.size() != commands.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    for (size_t index = 0; index < coeffs.size(); ++index)
    {
        std::vector<uint8_t> request = commands[index];
        std::string payload;
        const terra_status_t formatStatus =
            utils::AlgorithmHelper::formatCoefficientPayload(coeffs[index], 18 - request.size(), payload);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        request.insert(request.end(), payload.begin(), payload.end());
        const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(request, 18));
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return getRamanShiftCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 参数存储地址由协议确定，读写系数不依赖序列号或型号配置。

    coeffs.clear();
    const std::vector<std::vector<uint8_t>> requests = SpectrometerCmd::cmd_get_raman_shift_calibration_coefficient;
    for (const std::vector<uint8_t> &request : requests)
    {
        std::vector<uint8_t> response;
        const terra_status_t status = transport_->transfer(request, response, RESPONSE_DATA_LENGTH);
        if (status != TERRA_OK)
        {
            return status;
        }
        coeffs.push_back(Terra::stringToDouble(std::string(response.begin(), response.end())));
    }
    ramanShiftCoefficients_ = coeffs;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return setRamanShiftCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 参数存储地址由协议确定，读写系数不依赖序列号或型号配置。

    std::vector<std::vector<uint8_t>> requests = SpectrometerCmd::cmd_set_raman_shift_calibration_coefficient;
    if (requests.size() != coeffs.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    for (size_t index = 0; index < coeffs.size(); ++index)
    {
        std::string payload;
        const terra_status_t formatStatus =
            utils::AlgorithmHelper::formatCoefficientPayload(coeffs[index], 18 - requests[index].size(), payload);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        requests[index].insert(requests[index].end(), payload.begin(), payload.end());
        const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(requests[index], 18));
        if (status != TERRA_OK)
        {
            return status;
        }
    }

    ramanShiftCoefficients_ = coeffs;
    wavenumbers_.clear();
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getBadPixels(std::vector<int> &pixels)
{
    USB_DISPATCH_TO_DEVICE([this, &pixels]() { return getBadPixels(pixels); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_bad_pixel, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    std::string badRaw = std::string(resp.begin(), resp.end());

    const size_t count = badRaw.length() / 4;
    for (size_t i = 0; i < count; i++)
    {
        const std::string item = badRaw.substr(i * 4, 4);
        if ("0000" != item && !item.empty())
        {
            try
            {
                pixels.push_back(std::stoi(item));
            }
            catch (...)
            {
            }
        }
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setBadPixels(const std::vector<int> &pixels)
{
    USB_DISPATCH_TO_DEVICE([this, &pixels]() { return setBadPixels(pixels); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (pixels.size() > 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    // 固定发送四个四位ASCII槽位，0000表示未设置的坏像素槽位。
    std::string result;
    for (int pixel : pixels)
    {
        if (pixel < 0 || pixel > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        // 转换为4位数字字符串
        std::string str = std::to_string(pixel);
        result += std::string(4 - str.length(), '0') + str;
    }
    while (result.size() < 16)
    {
        result += "0000";
    }
    auto req = SpectrometerCmd::cmd_set_bad_pixel;
    req.insert(req.end(), result.begin(), result.end());
    return transport_->write(req);
}

terra_status_t UnknownSpectrometer::setMotherboardPower(bool enabled)
{
    USB_DISPATCH_TO_DEVICE([this, enabled]() { return setMotherboardPower(enabled); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(enabled ? SpectrometerCmd::cmd_set_motherboard_power_on
                                    : SpectrometerCmd::cmd_set_motherboard_power_off);
}

terra_status_t UnknownSpectrometer::getMotherboardPowerState(bool &enabled)
{
    USB_DISPATCH_TO_DEVICE([this, &enabled]() { return getMotherboardPowerState(enabled); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const std::shared_ptr<transport::IUsbTransport> usbTransport =
        std::dynamic_pointer_cast<transport::IUsbTransport>(transport_);
    if (!usbTransport)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    std::vector<uint8_t> response(10, 0);
    const terra_status_t status = usbTransport->controlTransfer(SpectrometerCmd::cmd_check_motherboard_status[0], response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    enabled = response[4] == 0xAA;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getNonlinearCalibrationOrder(int &order)
{
    USB_DISPATCH_TO_DEVICE([this, &order]() { return getNonlinearCalibrationOrder(order); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_nonlinear_calibration_order, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    const std::vector<uint8_t>::const_iterator end = std::find(response.cbegin(), response.cend(), 0);
    try
    {
        order = std::stoi(std::string(response.cbegin(), end));
    }
    catch (...)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setNonlinearCalibrationOrder(int order)
{
    USB_DISPATCH_TO_DEVICE([this, order]() { return setNonlinearCalibrationOrder(order); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const std::string value = std::to_string(order);
    if (order < 0 || value.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_nonlinear_calibration_order;
    request.insert(request.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(request, 18));
}

terra_status_t UnknownSpectrometer::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return getLaserPowerCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_laser_power_calibration_coefficient, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    const std::string raw(response.begin(), std::find(response.begin(), response.end(), 0));
    if (raw.size() < 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    coeffs.clear();
    try
    {
        for (size_t index = 0; index < 4; ++index)
        {
            coeffs.push_back(std::stoi(raw.substr(index * 4, 4)));
        }
    }
    catch (...)
    {
        coeffs.clear();
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return setLaserPowerCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (coeffs.size() != 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::ostringstream payload;
    payload << std::setfill('0');
    for (int coefficient : coeffs)
    {
        if (coefficient < 0 || coefficient > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        payload << std::setw(4) << coefficient;
    }
    const std::string value = payload.str();
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_laser_power_calibration_coefficient;
    request.insert(request.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(request, 18));
}

terra_status_t UnknownSpectrometer::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return getYAxisCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    coeffs.clear();
    for (const std::vector<uint8_t> &request : SpectrometerCmd::cmd_get_y_axis_calibration_coefficient)
    {
        std::vector<uint8_t> response;
        const terra_status_t status = transport_->transfer(request, response, RESPONSE_DATA_LENGTH);
        if (status != TERRA_OK)
        {
            coeffs.clear();
            return status;
        }
        const std::vector<uint8_t>::const_iterator end = std::find(response.cbegin(), response.cend(), 0);
        try
        {
            coeffs.push_back(std::stod(std::string(response.cbegin(), end)));
        }
        catch (...)
        {
            coeffs.clear();
            return TERRA_ERR_INVALID_RESPONSE;
        }
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
{
    USB_DISPATCH_TO_DEVICE([this, &coeffs]() { return setYAxisCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (coeffs.size() != SpectrometerCmd::cmd_set_y_axis_calibration_coefficient.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    for (size_t index = 0; index < coeffs.size(); ++index)
    {
        std::vector<uint8_t> request = SpectrometerCmd::cmd_set_y_axis_calibration_coefficient[index];
        std::string payload;
        const terra_status_t formatStatus =
            utils::AlgorithmHelper::formatCoefficientPayload(coeffs[index], 18 - request.size(), payload);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        request.insert(request.end(), payload.begin(), payload.end());
        const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(request, 18));
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getSpectrumInversion(bool &inverted)
{
    USB_DISPATCH_TO_DEVICE([this, &inverted]() { return getSpectrumInversion(inverted); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_spectrum_inversion_status, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 2)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    inverted = response[1] == 0x11;
    spectrumInverted_ = inverted;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setSpectrumInversion(bool inverted)
{
    USB_DISPATCH_TO_DEVICE([this, inverted]() { return setSpectrumInversion(inverted); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_spectrum_inversion_status;
    request.push_back(0xA0);
    request.push_back(inverted ? 0x11 : 0x00);
    const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(request, 18));
    if (status == TERRA_OK)
    {
        spectrumInverted_ = inverted;
    }
    return status;
}

terra_status_t UnknownSpectrometer::getExcitedWaveLength(std::string &excitedWaveLength)
{
    USB_DISPATCH_TO_DEVICE([this, &excitedWaveLength]() { return getExcitedWaveLength(excitedWaveLength); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status =
        transport_->transfer(SpectrometerCmd::cmd_get_excitation_wavelength, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    const std::vector<uint8_t>::const_iterator end = std::find(response.cbegin(), response.cend(), 0);
    excitedWaveLength.assign(reinterpret_cast<const char *>(response.data()),
                             static_cast<size_t>(std::distance(response.cbegin(), end)));
    if (excitedWaveLength.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getRamanShiftGap(int &gap)
{
    USB_DISPATCH_TO_DEVICE([this, &gap]() { return getRamanShiftGap(gap); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_raman_shift_gap, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    gap = Terra::stringToInt(std::string(response.begin(), response.end()));
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setRamanShiftGap(int gap)
{
    USB_DISPATCH_TO_DEVICE([this, gap]() { return setRamanShiftGap(gap); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_raman_shift_gap;
    const std::string value = std::to_string(gap);
    command.insert(command.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(command, 18));
}

terra_status_t UnknownSpectrometer::setExcitedWaveLength(const std::string &excitedWaveLength)
{
    USB_DISPATCH_TO_DEVICE([this, &excitedWaveLength]() { return setExcitedWaveLength(excitedWaveLength); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (excitedWaveLength.empty() || excitedWaveLength.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_excitation_wavelength;
    request.insert(request.end(), excitedWaveLength.begin(), excitedWaveLength.end());
    const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(request, 18));
    if (status == TERRA_OK)
    {
        wavenumbers_.clear();
    }
    return status;
}

terra_status_t UnknownSpectrometer::getIntegrationRatio(double &ratio) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        ratio = 0.0;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    ratio = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getMinReadDataTime(double &ms) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        ms = 0.0;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    ms = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getMaxIntensity(double &intensity) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!hasRecognizedSpectrometerProfile())
    {
        intensity = 0.0;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    intensity = profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getPixelCount(int &pixelCountOut) const
{
    if (!hasRecognizedSpectrometerProfile())
    {
        pixelCountOut = 0;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    pixelCountOut = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getSlit(std::string &slit)
{
    USB_DISPATCH_TO_DEVICE([this, &slit]() { return getSlit(slit); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(SpectrometerCmd::cmd_get_slit, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    slit.assign(response.begin(), std::find(response.begin(), response.end(), 0));
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setSlit(const std::string &slit)
{
    USB_DISPATCH_TO_DEVICE([this, &slit]() { return setSlit(slit); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (slit.empty() || slit.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_slit;
    request.insert(request.end(), slit.begin(), slit.end());
    request.resize(18, 0);
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::isSupportMotherboardControl(bool &isSupport)
{
    USB_DISPATCH_TO_DEVICE([this, &isSupport]() { return isSupportMotherboardControl(isSupport); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_motherboard_control_support, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        isSupport = true;
        return status;
    }
    if (response.size() >= 2 && response[0] == 0xA0)
    {
        isSupport = response[1] == 0x11;
        return TERRA_OK;
    }
    isSupport = true;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setSupportMotherboardControl(bool isSupport)
{
    USB_DISPATCH_TO_DEVICE([this, isSupport]() { return setSupportMotherboardControl(isSupport); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_supports_motherboard_control;
    request.push_back(0xA0);
    request.push_back(isSupport ? 0x11 : 0x00);
    return transport_->write(request);
}

// ---- trigger delay ----
terra_status_t UnknownSpectrometer::setTriggerDelayEnable(bool enable)
{
    USB_DISPATCH_TO_DEVICE([this, enable]() { return setTriggerDelayEnable(enable); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(enable ? SpectrometerCmd::cmd_set_trigger_delay_on
                                    : SpectrometerCmd::cmd_set_trigger_delay_off);
}

terra_status_t UnknownSpectrometer::setTriggerDelayTime(double delayTime)
{
    USB_DISPATCH_TO_DEVICE([this, delayTime]() { return setTriggerDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (delayTime < 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(delayTime * 48.0);
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_trigger_delay_time;
    request.push_back(static_cast<uint8_t>((ticks >> 24) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 16) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 8) & 0xFF));
    request.push_back(static_cast<uint8_t>(ticks & 0xFF));
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getTriggerDelayTime(double &delayTime)
{
    USB_DISPATCH_TO_DEVICE([this, &delayTime]() { return getTriggerDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_trigger_delay_time, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) |
                           (static_cast<uint32_t>(response[3]) << 16) |
                           (static_cast<uint32_t>(response[4]) << 8) | response[5];
    delayTime = static_cast<double>(ticks) / 48.0;
    return TERRA_OK;
}

// ---- lamp control ----
terra_status_t UnknownSpectrometer::setLampEnable(bool enable)
{
    USB_DISPATCH_TO_DEVICE([this, enable]() { return setLampEnable(enable); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off);
}

terra_status_t UnknownSpectrometer::setLampDelayTime(double delayTime)
{
    USB_DISPATCH_TO_DEVICE([this, delayTime]() { return setLampDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (delayTime < 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(delayTime * 48.0);
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_lamp_delay_time;
    request.push_back(static_cast<uint8_t>((ticks >> 24) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 16) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 8) & 0xFF));
    request.push_back(static_cast<uint8_t>(ticks & 0xFF));
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getLampDelayTime(double &delayTime)
{
    USB_DISPATCH_TO_DEVICE([this, &delayTime]() { return getLampDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_lamp_delay_time, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    delayTime = static_cast<double>((static_cast<uint32_t>(response[2]) << 24) |
                                    (static_cast<uint32_t>(response[3]) << 16) |
                                    (static_cast<uint32_t>(response[4]) << 8) | response[5]) / 48.0;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setLampInterval(double interval)
{
    USB_DISPATCH_TO_DEVICE([this, interval]() { return setLampInterval(interval); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (interval < 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(interval * 48.0);
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_lamp_delay_interval;
    request.push_back(static_cast<uint8_t>((ticks >> 24) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 16) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 8) & 0xFF));
    request.push_back(static_cast<uint8_t>(ticks & 0xFF));
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getLampInterval(double &interval)
{
    USB_DISPATCH_TO_DEVICE([this, &interval]() { return getLampInterval(interval); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_lamp_delay_interval, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    interval = static_cast<double>((static_cast<uint32_t>(response[2]) << 24) |
                                   (static_cast<uint32_t>(response[3]) << 16) |
                                   (static_cast<uint32_t>(response[4]) << 8) | response[5]) / 48.0;
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setLampWidth(double width)
{
    USB_DISPATCH_TO_DEVICE([this, width]() { return setLampWidth(width); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (width < 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(width * 48.0);
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_lamp_delay_width;
    request.push_back(static_cast<uint8_t>((ticks >> 24) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 16) & 0xFF));
    request.push_back(static_cast<uint8_t>((ticks >> 8) & 0xFF));
    request.push_back(static_cast<uint8_t>(ticks & 0xFF));
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getLampWidth(double &width)
{
    USB_DISPATCH_TO_DEVICE([this, &width]() { return getLampWidth(width); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_lamp_delay_width, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    width = static_cast<double>((static_cast<uint32_t>(response[2]) << 24) |
                                (static_cast<uint32_t>(response[3]) << 16) |
                                (static_cast<uint32_t>(response[4]) << 8) | response[5]) / 48.0;
    return TERRA_OK;
}

// ---- CCD/TEC ----
terra_status_t UnknownSpectrometer::setCcdTecEnable(const bool &isOn)
{
    USB_DISPATCH_TO_DEVICE([this, isOn]() { return setCcdTecEnable(isOn); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(isOn ? SpectrometerCmd::cmd_set_spectrometer_ccd_tec_on
                                  : SpectrometerCmd::cmd_set_spectrometer_ccd_tec_off);
}

terra_status_t UnknownSpectrometer::setCcdTecTemperature(const int &temperature)
{
    USB_DISPATCH_TO_DEVICE([this, temperature]() { return setCcdTecTemperature(temperature); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const int clampedTemperature = (std::max)(-30, (std::min)(60, temperature));
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_spectrometer_ccd_tec_temperature;
    request.push_back(clampedTemperature < 0 ? 0x01 : 0x00);
    request.push_back(static_cast<uint8_t>(std::abs(clampedTemperature)));
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getCcdTecState(std::vector<uint8_t> &state)
{
    USB_DISPATCH_TO_DEVICE([this, &state]() { return getCcdTecState(state); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(
        SpectrometerCmd::cmd_get_ccd_tec_status, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    state.swap(response);
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getCcdTecTemperature(float &temperature)
{
    USB_DISPATCH_TO_DEVICE([this, &temperature]() { return getCcdTecTemperature(temperature); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> state;
    const terra_status_t status = getCcdTecState(state);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (state.size() < 3)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const float sign = state[0] == 0 ? 1.0f : -1.0f;
    temperature = sign * (static_cast<float>(state[1]) + static_cast<float>(state[2]) / 100.0f);
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::getCCDModel(std::string &model) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(SpectrometerCmd::cmd_get_ccd_model, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    model.assign(response.begin(), std::find(response.begin(), response.end(), 0));
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setCCDModel(const std::string &model) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (model.empty() || model.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_ccd_model;
    request.insert(request.end(), model.begin(), model.end());
    request.resize(18, 0);
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::setCCDFrequency(const std::string &frequency) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (frequency.empty() || frequency.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_ccd_frequency;
    request.insert(request.end(), frequency.begin(), frequency.end());
    request.resize(18, 0);
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getCCDFrequency(std::string &frequency) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(SpectrometerCmd::cmd_get_ccd_frequency, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    frequency.assign(response.begin(), std::find(response.begin(), response.end(), 0));
    double integrationRatio = 0.0;
    if (utils::AlgorithmHelper::parseCcdFrequency(frequency, integrationRatio) && profile_)
    {
        profile_->integrationRatio = integrationRatio;
    }
    return TERRA_OK;
}

terra_status_t UnknownSpectrometer::setCCDAdcBits(const int &adcBits) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (adcBits != 16 && adcBits != 18)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_ccd_adc_bits;
    request.push_back(static_cast<uint8_t>(adcBits));
    return transport_->write(request);
}

terra_status_t UnknownSpectrometer::getCCDAdcBits(int &adcBits) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(SpectrometerCmd::cmd_get_ccd_adc_bits, response, RESPONSE_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    adcBits = response[0];
    return TERRA_OK;
}

// ---- raw IO ----
terra_status_t UnknownSpectrometer::universalWrite(const std::vector<uint8_t> &data)
{
    USB_DISPATCH_TO_DEVICE([this, &data]() { return universalWrite(data); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (data.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> command = SpectrometerCmd::cmd_universal_write;
    command.insert(command.end(), data.begin(), data.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(command, 18));
}

terra_status_t UnknownSpectrometer::universalRead(std::vector<uint8_t> &buf)
{
    USB_DISPATCH_TO_DEVICE([this, &buf]() { return universalRead(buf); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    std::vector<uint8_t> response;
    const terra_status_t status =
        transport_->transfer(SpectrometerCmd::cmd_universal_read, response, RESPONSE_DATA_LENGTH);
    if (status == TERRA_OK)
    {
        buf = response;
    }
    return status;
}

} // namespace terra::driver
