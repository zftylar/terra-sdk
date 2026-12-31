#include "../../../utils/StrayLightPoints.h"
//
// Created by DELL on 2026/6/1.
//

#include "RAPISpectrometer.h"
#include "UsbMotherboardPowerInitializer.h"
#include "../../../utils/AlgorithmHelper.h"
#include "../../../utils/Logger.h"
#include "../../../utils/utils.h"
#include "../../cmd/cmd_spectrometer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <thread>

namespace terra::driver
{
namespace
{
thread_local const RAPISpectrometer *callbackDevice = nullptr; // 当前线程正在执行的设备回调。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待分发回调的最大帧数。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志最短间隔。
}

#define RAPI_DISPATCH_TO_DEVICE(...)                                                                                      \
    if (closing_)                                                                                                          \
    {                                                                                                                      \
        return TERRA_ERR_DEVICE_CLOSED;                                                                                    \
    }                                                                                                                      \
    if (!commandExecutor_.isWorkerThread())                                                                                \
    {                                                                                                                      \
        return commandExecutor_.execute(__VA_ARGS__);                                                                      \
    }

RAPISpectrometer::RAPISpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile,
                                   const std::shared_ptr<transport::IUsbTransport> &transport)
    : profile_(modelProfile), transport_(transport)
{
}

RAPISpectrometer::~RAPISpectrometer()
{
    RAPISpectrometer::close();
}

terra_status_t RAPISpectrometer::executeDeviceCommand(const std::function<terra_status_t()> &command) const
{
    if (closing_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (commandExecutor_.isWorkerThread())
    {
        return command();
    }
    return commandExecutor_.execute(command);
}

terra_status_t RAPISpectrometer::writeUsbCommand(const std::vector<uint8_t> &command) const
{
    return executeDeviceCommand([this, command]() {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        return transport_->write(command);
    });
}

terra_status_t RAPISpectrometer::transferUsbCommand(const std::vector<uint8_t> &command, std::vector<uint8_t> &response,
                                                     int expectedResponseLength) const
{
    return executeDeviceCommand([this, command, &response, expectedResponseLength]() {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        return transport_->transfer(command, response, expectedResponseLength);
    });
}

terra_status_t RAPISpectrometer::readUsbControl(uint8_t request, std::vector<uint8_t> &response) const
{
    return executeDeviceCommand([this, request, &response]() {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        return transport_->controlTransfer(request, response);
    });
}

bool RAPISpectrometer::isUsbDeviceOpen() const
{
    return opened_;
}

const std::shared_ptr<core::ModelProfile> &RAPISpectrometer::modelProfile() const
{
    return profile_;
}

terra_status_t RAPISpectrometer::open()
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
    st = initializeDevice();
    if (st != TERRA_OK)
    {
        transport_->close();
        opened_ = false;
        return st;
    }
    startCallbackDispatcher();
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::initMotherboardPower()
{
    return UsbMotherboardPowerInitializer::initialize(transport_);
}

terra_status_t RAPISpectrometer::initializeDevice()
{
    std::string serialNumber;
    terra_status_t status = getSerialNumber(serialNumber);
    if (status != TERRA_OK)
    {
        return status;
    }

    needsCcdReset_ = false;
    std::string fpgaVersion;
    status = getFpgaVersion(fpgaVersion);
    unsigned int major = 0;
    unsigned int minor = 0;
    unsigned int patch = 0;
    char firstDot = 0;
    char secondDot = 0;
    // 固件版本可能带 BLADV 等前缀，从首个数字开始解析三段版本号。
    const size_t versionStart = fpgaVersion.find_first_of("0123456789");
    std::istringstream version(versionStart == std::string::npos ? std::string() : fpgaVersion.substr(versionStart));
    if (status == TERRA_OK && (version >> major >> firstDot >> minor >> secondDot >> patch)
        && firstDot == '.' && secondDot == '.')
    {
        needsCcdReset_ = major < 2 || (major == 2 && (minor < 1 || (minor == 1 && patch == 0)));
        logging::info("RAPISpectrometer", "FPGA=" + fpgaVersion + ", needsCcdReset_=" +  (needsCcdReset_ ? "true" : "false"));
    }
    else
    {
        logging::warn("RAPISpectrometer", "Cannot determine CCD reset requirement: FPGA=" + fpgaVersion
                      + ", status=" + std::to_string(status));
    }

    std::string firmwareVersion;
    status = getFirmwareVersion(firmwareVersion);
    if (status != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "getFirmwareVersion failed during initialization, status=" + std::to_string(status));
    }

    bool motherboardControlSupported = false;
    status = isSupportMotherboardControl(motherboardControlSupported);
    if (status == TERRA_OK && motherboardControlSupported)
    {
        status = initMotherboardPower();
        if (status != TERRA_OK)
        {
            logging::warn("RAPISpectrometer", "initMotherboardPower failed during initialization, status=" + std::to_string(status));
        }
    }
    else if (status != TERRA_OK && status != TERRA_ERR_NOT_SUPPORTED)
    {
        logging::warn("RAPISpectrometer", "isSupportMotherboardControl failed during initialization, status=" + std::to_string(status));
    }

    status = getSpectrumInversion(spectrumInverted_);
    if (status != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "getSpectrumInversion failed during initialization, status=" + std::to_string(status));
    }

    std::vector<double> coefficients;
    status = getWavelengthCalibrationCoefficient(coefficients);
    if (status != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "getWavelengthCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    status = getNonlinearCalibrationCoefficient(coefficients);
    if (status != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "getNonlinearCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    std::vector<int> badPixels;
    status = getBadPixels(badPixels);
    if (status != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "getBadPixels failed during initialization, status=" + std::to_string(status));
    }

    /*std::string frequency;
    status = getCCDFrequency(frequency);
    if (status != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "getCCDFrequency failed during initialization, status=" + std::to_string(status));
    }*/

    return TERRA_OK;
}

terra_status_t RAPISpectrometer::close()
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

bool RAPISpectrometer::isOpen() const
{
    return opened_;
}

terra_status_t RAPISpectrometer::getSerialNumber(std::string &sn)
{
    RAPI_DISPATCH_TO_DEVICE([this, &sn]() { return getSerialNumber(sn); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_serial_number, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }

    auto pos = std::find(resp.begin(), resp.end(), '\0');
    if (pos != resp.end())
    {
        sn = std::string(resp.begin(), pos);
    }
    else
    {
        sn = std::string(resp.begin(), resp.end());
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setSerialNumber(const std::string &sn)
{
    RAPI_DISPATCH_TO_DEVICE([this, &sn]() { return setSerialNumber(sn); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (sn.empty() || sn.length() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_serial_number;
    req.insert(req.end(), sn.begin(), sn.end());
    req = SpectrometerCmd::cmd_wrapper(req, 18);
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::setFirmwareVersion(const std::string &ver)
{
    RAPI_DISPATCH_TO_DEVICE([this, &ver]() { return setFirmwareVersion(ver); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (ver.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_firmware_version;
    req.insert(req.end(), ver.begin(), ver.end());
    req = SpectrometerCmd::cmd_wrapper(req, 18);
    firmwareVersion = ver;
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::getFirmwareVersion(std::string &ver)
{
    RAPI_DISPATCH_TO_DEVICE([this, &ver]() { return getFirmwareVersion(ver); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_firmware_version, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }

    // 检查响应长度
    if (!resp.empty())
    {
        // 找到第一个 null 字符
        auto pos = std::find(resp.begin(), resp.end(), '\0');
        if (pos != resp.end())
        {
            firmwareVersion = std::string(resp.begin(), pos);
        }
        else
        {
            firmwareVersion = std::string(resp.begin(), resp.end());
        }
    }

    ver = firmwareVersion;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getFpgaVersion(std::string &ver)
{
    RAPI_DISPATCH_TO_DEVICE([this, &ver]() { return getFpgaVersion(ver); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp(10);
    auto st = transport_->controlTransfer(SpectrometerCmd::cmd_get_fpga_version[0], resp);
    if (st != TERRA_OK)
    {
        return st;
    }

    // 检查响应长度
    if (resp.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    ver = std::string(resp.begin(), resp.end());
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::resetCcdState()
{
    if (!needsCcdReset_ || triggerMode_ != 0)
    {
        return TERRA_OK;
    }
    if (!opened_ || closing_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const uint32_t ticks = static_cast<uint32_t>(std::max(1.0, std::ceil(profile_->minIntegrationTimeMs * profile_->integrationRatio)));
    std::vector<uint8_t> request = SpectrometerCmd::cmd_set_integration_time;
    request.push_back(static_cast<uint8_t>(ticks >> 24));
    request.push_back(static_cast<uint8_t>(ticks >> 16));
    request.push_back(static_cast<uint8_t>(ticks >> 8));
    request.push_back(static_cast<uint8_t>(ticks));
    // 与旧 C# SDK 一致，仅发送 5 字节积分命令，仍由 USB 传输层执行 E0 校验。
    terra_status_t status = transport_->write(request);
    if (status != TERRA_OK)
    {
        return status;
    }
    const auto start = std::chrono::steady_clock::now();
    const double timeoutMs = std::max(10.0, profile_->minIntegrationTimeMs * 3.0);
    // 与旧 SDK 一样，在发起下一次就绪查询前检查复位等待期限。
    while (opened_ && !closing_
           && std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() < timeoutMs)
    {
        bool ready = false;
        status = isSpectrumReady(ready);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() > timeoutMs)
        {
            return TERRA_ERR_TIMEOUT;
        }
        if (ready)
        {
            return TERRA_OK;
        }
        if (stopRequested_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        std::this_thread::yield();
    }
    return !opened_ || closing_ ? TERRA_ERR_DEVICE_CLOSED : TERRA_ERR_TIMEOUT;
}

terra_status_t RAPISpectrometer::setIntegrationTime(double ms)
{
    RAPI_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const terra_status_t resetStatus = resetCcdState();
    if (resetStatus != TERRA_OK)
    {
        logging::warn("RAPISpectrometer", "CCD reset failed, status=" + std::to_string(resetStatus));
        //return resetStatus;
    }
    double integrationTime = ms;
    if (ms < profile_->minIntegrationTimeMs)
    {
        integrationTime = profile_->minIntegrationTimeMs;
    }
    auto req = SpectrometerCmd::cmd_set_integration_time;
    int iTime = Terra::doubleToInt(integrationTime * profile_->integrationRatio);
    auto t = Terra::intToByteVector(Terra::intToUint32Safe(iTime));
    req.insert(req.end(), t.begin(), t.end());
    const terra_status_t status = transport_->write(req);
    if (status == TERRA_OK)
    {
        std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
        integrationTimeMs_ = integrationTime;
        hasIntegrationTimeMs_ = true;
    }
    return status;
}

terra_status_t RAPISpectrometer::getIntegrationTime(double &outIntegrationTime)
{
    RAPI_DISPATCH_TO_DEVICE([this, &outIntegrationTime]() { return getIntegrationTime(outIntegrationTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    // 检查 profile
    if (!profile_ || profile_->integrationRatio <= 0)
    {
        logging::error("RAPISpectrometer", "Invalid profile or integrationRatio");
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> resp(10);
    auto st = transport_->controlTransfer(SpectrometerCmd::cmd_get_integration_time[0], resp);
    if (st != TERRA_OK)
    {
        logging::error("RAPISpectrometer", "controlTransfer failed");
        return st;
    }

    // 提取最后 4 个字节
    if (resp.size() < 10)
    {
        logging::error("RAPISpectrometer", "Response too short");
        return TERRA_ERR_INVALID_RESPONSE;
    }
    std::vector<uint8_t> targetIntegrationTime(resp.end() - 4, resp.end());
    uint32_t it = Terra::vectorToInt(targetIntegrationTime);
    outIntegrationTime = (static_cast<double>(it)) / profile_->integrationRatio;
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    integrationTimeMs_ = outIntegrationTime;
    hasIntegrationTimeMs_ = true;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getMinMaxIntegrationTime(double &min, double &max) const
{
    min = profile_->minIntegrationTimeMs;
    max = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setAverageTimes(int times)
{
    RAPI_DISPATCH_TO_DEVICE([this, times]() { return setAverageTimes(times); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    averageTimes = times;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setTriggerMode(int mode)
{
    if (mode < 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    RAPI_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (mode < 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_trigger_mode;
    req.push_back(static_cast<uint8_t>(mode));
    const auto status = transport_->write(req);
    if (status == TERRA_OK)
    {
        triggerMode_ = mode;
    }
    return status;
}

terra_status_t RAPISpectrometer::getWavelengths(std::vector<double> &wavelengths)
{
    RAPI_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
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

        if (!profile_ || profile_->pixelCount <= 0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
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

terra_status_t RAPISpectrometer::getWavenumbers(std::vector<double> &wavenumbers)
{
    RAPI_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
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
                const double wavenumber = Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), ramanShiftCoefficients_);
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

terra_status_t RAPISpectrometer::getSpectrum(std::vector<double> &spectrum)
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

    const int sampleCount = std::max(1, averageTimes);
    std::vector<double> sum;
    for (int i = 0; i < sampleCount; ++i)
    {
        std::vector<std::vector<double>> frames;
        const auto st = readSpectrumFrames(1, frames);
        if (st != TERRA_OK)
        {
            return st;
        }
        if (frames.empty())
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        if (sum.empty())
        {
            sum.assign(frames.front().size(), 0.0);
        }
        for (size_t pixel = 0; pixel < sum.size(); ++pixel)
        {
            sum[pixel] += frames.front()[pixel];
        }
    }

    spectrum.resize(sum.size());
    for (size_t pixel = 0; pixel < sum.size(); ++pixel)
    {
        // 多帧平均后的强度只保留整数部分。
        spectrum[pixel] = sampleCount > 1 ? std::trunc(sum[pixel] / sampleCount) : sum[pixel] / sampleCount;
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setMotherboardPower(bool enabled)
{
    RAPI_DISPATCH_TO_DEVICE([this, enabled]() { return setMotherboardPower(enabled); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(enabled ? SpectrometerCmd::cmd_set_motherboard_power_on : SpectrometerCmd::cmd_set_motherboard_power_off);
}

terra_status_t RAPISpectrometer::getMotherboardPowerState(bool &enabled)
{
    RAPI_DISPATCH_TO_DEVICE([this, &enabled]() { return getMotherboardPowerState(enabled); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response(10);
    const auto st = transport_->controlTransfer(SpectrometerCmd::cmd_check_motherboard_status[0], response);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (response.size() < 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    enabled = response[4] == 0xAA;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getNonlinearCalibrationOrder(int &order)
{
    RAPI_DISPATCH_TO_DEVICE([this, &order]() { return getNonlinearCalibrationOrder(order); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto st = transport_->transfer(SpectrometerCmd::cmd_get_nonlinear_calibration_order, response, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    const auto end = std::find(response.begin(), response.end(), 0);
    try
    {
        order = std::stoi(std::string(response.begin(), end));
    }
    catch (...)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setNonlinearCalibrationOrder(int order)
{
    RAPI_DISPATCH_TO_DEVICE([this, order]() { return setNonlinearCalibrationOrder(order); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (order < 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_nonlinear_calibration_order;
    const auto value = std::to_string(order);
    if (value.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    req.insert(req.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
}

terra_status_t RAPISpectrometer::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return getLaserPowerCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto st = transport_->transfer(SpectrometerCmd::cmd_get_laser_power_calibration_coefficient, response, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    const auto end = std::find(response.begin(), response.end(), 0);
    const std::string raw(response.begin(), end);
    if (raw.size() < 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    coeffs.clear();
    try
    {
        for (size_t i = 0; i < 4; ++i)
        {
            coeffs.push_back(std::stoi(raw.substr(i * 4, 4)));
        }
    }
    catch (...)
    {
        coeffs.clear();
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return setLaserPowerCalibrationCoefficient(coeffs); });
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
    for (const int coeff : coeffs)
    {
        if (coeff < 0 || coeff > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        payload << std::setw(4) << coeff;
    }
    const auto value = payload.str();
    auto req = SpectrometerCmd::cmd_set_laser_power_calibration_coefficient;
    req.insert(req.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
}

terra_status_t RAPISpectrometer::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return getYAxisCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    coeffs.clear();
    for (const auto &command : SpectrometerCmd::cmd_get_y_axis_calibration_coefficient)
    {
        std::vector<uint8_t> response;
        const auto st = transport_->transfer(command, response, RESP_DATA_LENGTH);
        if (st != TERRA_OK)
        {
            coeffs.clear();
            return st;
        }
        const auto end = std::find(response.begin(), response.end(), 0);
        try
        {
            coeffs.push_back(std::stod(std::string(response.begin(), end)));
        }
        catch (...)
        {
            coeffs.clear();
            return TERRA_ERR_INVALID_RESPONSE;
        }
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return setYAxisCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (coeffs.size() != SpectrometerCmd::cmd_set_y_axis_calibration_coefficient.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    for (size_t i = 0; i < coeffs.size(); ++i)
    {
        auto req = SpectrometerCmd::cmd_set_y_axis_calibration_coefficient[i];
        std::string payload;
        const terra_status_t formatStatus = utils::AlgorithmHelper::formatCoefficientPayload(coeffs[i], 18 - req.size(), payload);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        req.insert(req.end(), payload.begin(), payload.end());
        const auto st = transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
        if (st != TERRA_OK)
        {
            return st;
        }
    }
    return TERRA_OK;
}

// 清理单帧设备缓存时，用当前积分时间重新配置设备。
terra_status_t RAPISpectrometer::clearFrameBuffer()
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
terra_status_t RAPISpectrometer::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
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

terra_status_t RAPISpectrometer::getSpectrumInversion(bool &inverted)
{
    RAPI_DISPATCH_TO_DEVICE([this, &inverted]() { return getSpectrumInversion(inverted); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto st = transport_->transfer(SpectrometerCmd::cmd_get_spectrum_inversion_status, response, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (response.size() < 2)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    inverted = response[1] == 0x11;
    spectrumInverted_ = inverted;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setSpectrumInversion(bool inverted)
{
    RAPI_DISPATCH_TO_DEVICE([this, inverted]() { return setSpectrumInversion(inverted); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_spectrum_inversion_status;
    req.push_back(0xA0);
    req.push_back(inverted ? 0x11 : 0x00);
    const auto st = transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
    if (st == TERRA_OK)
    {
        spectrumInverted_ = inverted;
    }
    return st;
}

terra_status_t RAPISpectrometer::isSpectrumReady(bool &ready)
{
    RAPI_DISPATCH_TO_DEVICE([this, &ready]() { return isSpectrumReady(ready); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    std::vector<uint8_t> response(RESP_DATA_LENGTH, 0);
    const terra_status_t status =
        transport_->controlTransfer(SpectrometerCmd::cmd_check_spectrum_status[0], response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    ready = response[0] == 0x11;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::waitForSpectrumReady()
{
    double integrationTimeMs = 10.0;
    {
        std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
        integrationTimeMs = integrationTimeMs_;
    }
    //如果没有初始化积分时间，则读取
    if (!hasIntegrationTimeMs_)
    {
        integrationTimeMs = 0.0;
        const terra_status_t integrationStatus = getIntegrationTime(integrationTimeMs);
        //读取失败默认10ms
        if (integrationStatus != TERRA_OK)
        {
            std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
            integrationTimeMs_ = 10;
            hasIntegrationTimeMs_ = true;
            integrationTimeMs = integrationTimeMs_;
        }
    }

    size_t checkCount = 0; // 统计本次获取光谱前实际执行的就绪查询次数。
    const auto checkStart = std::chrono::steady_clock::now();
    const double slowCheckThresholdMs = 100.0; // 短积分就绪查询的耗时日志阈值。
    // 获取光谱前的就绪检查结束后，仅记录短积分且总耗时超过阈值的情况。
    const auto finishCheck = [&](terra_status_t status)
    {
        const double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - checkStart).count();
        if (integrationTimeMs <= 10.0 && elapsedMs > slowCheckThresholdMs)
        {
            logging::warn("RAPISpectrometer", "Short integration spectrum check finished: integration_ms="
                          + std::to_string(integrationTimeMs) + ", total_check_ms=" + std::to_string(elapsedMs)
                          + ", check_count=" + std::to_string(checkCount) + ", status=" + std::to_string(status));
        }
        return status;
    };
    const double timeoutMs = std::max(100.0, integrationTimeMs * 5.0);
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                               std::chrono::duration<double, std::milli>(timeoutMs));
    for (;;)
    {
        if (closing_ || stopRequested_)
        {
            return finishCheck(TERRA_ERR_DEVICE_CLOSED);
        }
        bool ready = false;
        ++checkCount;
        const terra_status_t readyStatus = isSpectrumReady(ready);
        if (readyStatus != TERRA_OK && readyStatus != TERRA_ERR_INVALID_RESPONSE)
        {
            return finishCheck(readyStatus);
        }
        if (readyStatus == TERRA_OK && ready)
        {
            return finishCheck(TERRA_OK);
        }
        // 与旧 C# SDK 一致，短积分时不限制正式采谱的就绪轮询时长。
        if (integrationTimeMs > 10.0 && triggerMode_ == 0 && std::chrono::steady_clock::now() >= deadline)
        {
            return finishCheck(TERRA_ERR_TIMEOUT);
        }
        if (integrationTimeMs > 10.0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

terra_status_t RAPISpectrometer::readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (frameCount <= 0 || !profile_ || profile_->pixelCount <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const terra_status_t readyStatus = waitForSpectrumReady();
    if (readyStatus != TERRA_OK)
    {
        return readyStatus;
    }

    const int frameBytes = profile_->pixelCount * 2;
    const int expectedBytes = frameBytes * frameCount;
    logging::spectrumReadDebug("RAPISpectrometer", profile_->serialNumber, 0, frameCount);
    const auto writeStatus = transport_->write(SpectrometerCmd::cmd_read_spectrum, 0);
    if (writeStatus != TERRA_OK)
    {
        return writeStatus;
    }

    std::vector<uint8_t> raw;
    int actual = 0;
    const auto readStatus = transport_->read(raw, expectedBytes, actual);
    if (readStatus != TERRA_OK)
    {
        return readStatus;
    }
    if (actual < expectedBytes || raw.size() < static_cast<size_t>(expectedBytes))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    spectra.assign(frameCount, std::vector<double>(profile_->pixelCount));
    for (int frame = 0; frame < frameCount; ++frame)
    {
        for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
        {
            const int offset = frame * frameBytes + pixel * 2;
            spectra[frame][pixel] = static_cast<double>(static_cast<uint16_t>(raw[offset]) | (static_cast<uint16_t>(raw[offset + 1]) << 8));
        }
        if (spectrumInverted_)
        {
            std::reverse(spectra[frame].begin(), spectra[frame].end());
        }
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::startSpectrumStreaming(const SpectrumCallback &cb)
{
    RAPI_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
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

terra_status_t RAPISpectrometer::stopSpectrumStreaming()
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

terra_status_t RAPISpectrometer::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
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

terra_status_t RAPISpectrometer::acquireStreamingSpectrum()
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
                    logging::warn("RAPISpectrometer", "Streaming queue full; dropped=" + std::to_string(droppedCallbackFrames_));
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

void RAPISpectrometer::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&RAPISpectrometer::callbackLoop, this);
}

void RAPISpectrometer::stopCallbackDispatcher()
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

void RAPISpectrometer::callbackLoop()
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
            const RAPISpectrometer *previousCallbackDevice = callbackDevice;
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
terra_status_t RAPISpectrometer::setActiveWavelengthCalicoeff(int groupId)
{
    RAPI_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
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

terra_status_t RAPISpectrometer::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t RAPISpectrometer::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<double> valuesRead;
    auto reqs = WavelengthGroups::commands(groupId, false);
    for (const auto &req : reqs)
    {
        std::vector<uint8_t> resp;
        auto st = transport_->transfer(req, resp, RESP_DATA_LENGTH);
        if (st != TERRA_OK)
        {
            return st;
        }
        double coefficient = 0.0;
        if (!WavelengthGroups::parse(resp, coefficient))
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

terra_status_t RAPISpectrometer::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t RAPISpectrometer::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId) || !WavelengthGroups::validValues(coeffs))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto reqs = WavelengthGroups::commands(groupId, true);
    // 检查响应长度
    if (reqs.size() != coeffs.size())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    // 写入可能部分成功，先使当前组缓存失效。
    if (groupId == activeWavelengthGroup_)
    {
        wavelengthCoefficients_.clear();
        wavelengths_.clear();
        wavenumbers_.clear();
    }
    for (int i = 0; i < coeffs.size(); i++)
    {
        std::string coeff;
        const terra_status_t formatStatus = utils::AlgorithmHelper::formatCoefficientPayload(coeffs[i], 18 - reqs[i].size(), coeff);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        reqs[i].insert(reqs[i].end(), coeff.begin(), coeff.end());
        terra_status_t st = transport_->write(SpectrometerCmd::cmd_wrapper(reqs[i], 18));
        if (st != TERRA_OK)
        {
            return st;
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

terra_status_t RAPISpectrometer::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return getNonlinearCalibrationCoefficient(coeffs); });
    std::vector<double> values;
    terra_status_t status = opened_ ? TERRA_OK : TERRA_ERR_DEVICE_CLOSED;
    if (status == TERRA_OK)
    {
        const std::vector<std::vector<uint8_t>> &reqs = SpectrometerCmd::cmd_get_nonlinear_calibration_coefficient;
        for (const auto &req : reqs)
        {
            std::vector<uint8_t> resp;
            status = transport_->transfer(req, resp, RESP_DATA_LENGTH);
            if (status != TERRA_OK)
            {
                break;
            }
            const std::string text(resp.begin(), resp.end());
            values.push_back(Terra::stringToDouble(text));
        }
    }
    applyNonlinearCoefficients("RAPISpectrometer", status, values, coeffs);
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return setNonlinearCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto reqs = SpectrometerCmd::cmd_set_nonlinear_calibration_coefficient;
    // 检查响应长度
    if (reqs.size() != coeffs.size())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    for (int i = 0; i < coeffs.size(); i++)
    {
        std::string coeff;
        const terra_status_t formatStatus = utils::AlgorithmHelper::formatCoefficientPayload(coeffs[i], 18 - reqs[i].size(), coeff);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        reqs[i].insert(reqs[i].end(), coeff.begin(), coeff.end());
        terra_status_t st = transport_->write(SpectrometerCmd::cmd_wrapper(reqs[i], 18));
        if (st != TERRA_OK)
        {
            return st;
        }
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return getRamanShiftCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    coeffs.clear();
    auto reqs = SpectrometerCmd::cmd_get_raman_shift_calibration_coefficient;
    for (const auto &req : reqs)
    {
        std::vector<uint8_t> resp;
        auto st = transport_->transfer(req, resp, RESP_DATA_LENGTH);
        if (st != TERRA_OK)
        {
            return st;
        }
        std::string coeff = std::string(resp.begin(), resp.end());
        coeffs.push_back(Terra::stringToDouble(coeff));
    }
    ramanShiftCoefficients_ = coeffs;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
{
    RAPI_DISPATCH_TO_DEVICE([this, &coeffs]() { return setRamanShiftCalibrationCoefficient(coeffs); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto reqs = SpectrometerCmd::cmd_set_raman_shift_calibration_coefficient;
    // 检查响应长度
    if (reqs.size() != coeffs.size())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    for (int i = 0; i < coeffs.size(); i++)
    {
        std::string coeff;
        const terra_status_t formatStatus = utils::AlgorithmHelper::formatCoefficientPayload(coeffs[i], 18 - reqs[i].size(), coeff);
        if (formatStatus != TERRA_OK)
        {
            return formatStatus;
        }
        reqs[i].insert(reqs[i].end(), coeff.begin(), coeff.end());
        terra_status_t st = transport_->write(SpectrometerCmd::cmd_wrapper(reqs[i], 18));
        if (st != TERRA_OK)
        {
            return st;
        }
    }
    ramanShiftCoefficients_ = coeffs;
    wavenumbers_.clear();
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getRamanShiftGap(int &gap)
{
    RAPI_DISPATCH_TO_DEVICE([this, &gap]() { return getRamanShiftGap(gap); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(SpectrometerCmd::cmd_get_raman_shift_gap, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    gap = Terra::stringToInt(std::string(response.begin(), response.end()));
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setRamanShiftGap(int gap)
{
    RAPI_DISPATCH_TO_DEVICE([this, gap]() { return setRamanShiftGap(gap); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_raman_shift_gap;
    const std::string value = std::to_string(gap);
    command.insert(command.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(command, 18));
}


terra_status_t RAPISpectrometer::getStrayLightPoints(std::vector<int> &points)
{
    RAPI_DISPATCH_TO_DEVICE([this, &points]() { return getStrayLightPoints(points); });

    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> request(18, 0);
    request[0] = 0x05;
    request[1] = 0x31;
    std::vector<uint8_t> raw;
    const terra_status_t status = transport_->transfer(request, raw, 16);
    const std::string response(raw.begin(), raw.end());
    return status == TERRA_OK ? utils::decodeStrayLightPoints(response, points) : status;
}

terra_status_t RAPISpectrometer::setStrayLightPoints(const std::vector<int> &points)
{
    RAPI_DISPATCH_TO_DEVICE([this, &points]() { return setStrayLightPoints(points); });

    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::string text;
    const terra_status_t status = utils::encodeStrayLightPoints(points, text);
    if (status != TERRA_OK)
    {
        return status;
    }
    std::vector<uint8_t> request{0x06, 0x31};
    request.insert(request.end(), text.begin(), text.end());
    return transport_->write(request);
}

terra_status_t RAPISpectrometer::getBadPixels(std::vector<int> &pixels)
{
    RAPI_DISPATCH_TO_DEVICE([this, &pixels]() { return getBadPixels(pixels); });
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

terra_status_t RAPISpectrometer::setBadPixels(const std::vector<int> &pixels)
{
    RAPI_DISPATCH_TO_DEVICE([this, &pixels]() { return setBadPixels(pixels); });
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

terra_status_t RAPISpectrometer::getExcitedWaveLength(std::string &excitedWaveLength)
{
    RAPI_DISPATCH_TO_DEVICE([this, &excitedWaveLength]() { return getExcitedWaveLength(excitedWaveLength); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_excitation_wavelength, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    const std::vector<uint8_t>::const_iterator end = std::find(resp.begin(), resp.end(), 0);
    excitedWaveLength.assign(reinterpret_cast<const char *>(resp.data()),
                             static_cast<size_t>(std::distance(resp.cbegin(), end)));
    if (excitedWaveLength.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setExcitedWaveLength(const std::string &excitedWaveLength)
{
    RAPI_DISPATCH_TO_DEVICE([this, &excitedWaveLength]() { return setExcitedWaveLength(excitedWaveLength); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (excitedWaveLength.empty() || excitedWaveLength.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_excitation_wavelength;
    req.insert(req.end(), excitedWaveLength.begin(), excitedWaveLength.end());
    const terra_status_t status = transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
    if (status == TERRA_OK)
    {
        wavenumbers_.clear();
    }
    return status;
}

terra_status_t RAPISpectrometer::getIntegrationRatio(double &ratio) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ratio = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getMinReadDataTime(double &ms) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ms = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getMaxIntensity(double &intensity) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    intensity = profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getPixelCount(int &pixelCountOut) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    pixelCountOut = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::getSlit(std::string &slit)
{
    RAPI_DISPATCH_TO_DEVICE([this, &slit]() { return getSlit(slit); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_slit, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    slit.assign(resp.begin(), std::find(resp.begin(), resp.end(), 0));
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setSlit(const std::string &slit)
{
    RAPI_DISPATCH_TO_DEVICE([this, &slit]() { return setSlit(slit); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (slit.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_slit;
    req.insert(req.end(), slit.begin(), slit.end());
    req.resize(18, 0);
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::isSupportMotherboardControl(bool &isSupport)
{
    RAPI_DISPATCH_TO_DEVICE([this, &isSupport]() { return isSupportMotherboardControl(isSupport); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_motherboard_control_support, resp, RESP_DATA_LENGTH);

    if (st != TERRA_OK)
    {
        isSupport = false;
        return st;
    }

    // 检查响应长度
    if (resp.size() < 2)
    {
        isSupport = false;
        return TERRA_OK;
    }

    // 处理明确的响应
    if (resp[0] == 0xA0)
    {
        isSupport = (resp[1] == 0x11);
        return TERRA_OK;
    }

    // 根据固件版本判断
    isSupport = isFirmwareSupportsControl();
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setSupportMotherboardControl(bool isSupport)
{
    RAPI_DISPATCH_TO_DEVICE([this, isSupport]() { return setSupportMotherboardControl(isSupport); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_supports_motherboard_control;
    req.push_back(0xA0);
    req.push_back(isSupport ? 0x11 : 0x00);
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::setTriggerDelayEnable(bool enable)
{
    RAPI_DISPATCH_TO_DEVICE([this, enable]() { return setTriggerDelayEnable(enable); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = enable ? SpectrometerCmd::cmd_set_trigger_delay_on : SpectrometerCmd::cmd_set_trigger_delay_off;
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::setTriggerDelayTime(double delayTime)
{
    RAPI_DISPATCH_TO_DEVICE([this, delayTime]() { return setTriggerDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 触发延迟按每单位 48 tick 编码，拒绝非有限值、负值及超出 32 位的参数。
    const double ticksPerUnit = 48.0;
    if (!std::isfinite(delayTime) || delayTime < 0.0 || delayTime * ticksPerUnit > UINT32_MAX)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(delayTime * ticksPerUnit);
    auto request = SpectrometerCmd::cmd_set_trigger_delay_time;
    request.push_back(static_cast<uint8_t>(ticks >> 24));
    request.push_back(static_cast<uint8_t>(ticks >> 16));
    request.push_back(static_cast<uint8_t>(ticks >> 8));
    request.push_back(static_cast<uint8_t>(ticks));
    return transport_->write(request);
}

terra_status_t RAPISpectrometer::getTriggerDelayTime(double &delayTime)
{
    RAPI_DISPATCH_TO_DEVICE([this, &delayTime]() { return getTriggerDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto status = transport_->transfer(SpectrometerCmd::cmd_get_trigger_delay_time, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    // 参数位于响应第 2 至 5 字节，按大端无符号整数解码。
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
                           | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    delayTime = ticks / 48.0;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setLampEnable(bool enable)
{
    RAPI_DISPATCH_TO_DEVICE([this, enable]() { return setLampEnable(enable); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 按通用光谱协议控制灯开关，传输错误直接返回调用方。
    return transport_->write(enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off);
}

terra_status_t RAPISpectrometer::setLampDelayTime(double delayTime)
{
    RAPI_DISPATCH_TO_DEVICE([this, delayTime]() { return setLampDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 灯时序按每单位 48 tick 编码，拒绝非有限值、负值及超出 32 位的参数。
    const double ticksPerUnit = 48.0;
    if (!std::isfinite(delayTime) || delayTime < 0.0 || delayTime * ticksPerUnit > UINT32_MAX)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(delayTime * ticksPerUnit);
    auto request = SpectrometerCmd::cmd_set_lamp_delay_time;
    request.push_back(static_cast<uint8_t>(ticks >> 24));
    request.push_back(static_cast<uint8_t>(ticks >> 16));
    request.push_back(static_cast<uint8_t>(ticks >> 8));
    request.push_back(static_cast<uint8_t>(ticks));
    return transport_->write(request);
}

terra_status_t RAPISpectrometer::getLampDelayTime(double &delayTime)
{
    RAPI_DISPATCH_TO_DEVICE([this, &delayTime]() { return getLampDelayTime(delayTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto status = transport_->transfer(SpectrometerCmd::cmd_get_lamp_delay_time, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    // 参数位于响应第 2 至 5 字节，按大端无符号整数解码。
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
                           | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    delayTime = ticks / 48.0;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setLampInterval(double interval)
{
    RAPI_DISPATCH_TO_DEVICE([this, interval]() { return setLampInterval(interval); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 灯时序按每单位 48 tick 编码，拒绝非有限值、负值及超出 32 位的参数。
    const double ticksPerUnit = 48.0;
    if (!std::isfinite(interval) || interval < 0.0 || interval * ticksPerUnit > UINT32_MAX)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(interval * ticksPerUnit);
    auto request = SpectrometerCmd::cmd_set_lamp_delay_interval;
    request.push_back(static_cast<uint8_t>(ticks >> 24));
    request.push_back(static_cast<uint8_t>(ticks >> 16));
    request.push_back(static_cast<uint8_t>(ticks >> 8));
    request.push_back(static_cast<uint8_t>(ticks));
    return transport_->write(request);
}

terra_status_t RAPISpectrometer::getLampInterval(double &interval)
{
    RAPI_DISPATCH_TO_DEVICE([this, &interval]() { return getLampInterval(interval); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto status = transport_->transfer(SpectrometerCmd::cmd_get_lamp_delay_interval, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    // 参数位于响应第 2 至 5 字节，按大端无符号整数解码。
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
                           | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    interval = ticks / 48.0;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setLampWidth(double width)
{
    RAPI_DISPATCH_TO_DEVICE([this, width]() { return setLampWidth(width); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // 灯时序按每单位 48 tick 编码，拒绝非有限值、负值及超出 32 位的参数。
    const double ticksPerUnit = 48.0;
    if (!std::isfinite(width) || width < 0.0 || width * ticksPerUnit > UINT32_MAX)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(width * ticksPerUnit);
    auto request = SpectrometerCmd::cmd_set_lamp_delay_width;
    request.push_back(static_cast<uint8_t>(ticks >> 24));
    request.push_back(static_cast<uint8_t>(ticks >> 16));
    request.push_back(static_cast<uint8_t>(ticks >> 8));
    request.push_back(static_cast<uint8_t>(ticks));
    return transport_->write(request);
}

terra_status_t RAPISpectrometer::getLampWidth(double &width)
{
    RAPI_DISPATCH_TO_DEVICE([this, &width]() { return getLampWidth(width); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto status = transport_->transfer(SpectrometerCmd::cmd_get_lamp_delay_width, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    // 参数位于响应第 2 至 5 字节，按大端无符号整数解码。
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
                           | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    width = ticks / 48.0;
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setCcdTecEnable(const bool &isOn)
{
    (void)isOn;
    return TERRA_ERR_NOT_SUPPORTED;
}

terra_status_t RAPISpectrometer::setCcdTecTemperature(const int &temperature)
{
    (void)temperature;
    return TERRA_ERR_NOT_SUPPORTED;
}

terra_status_t RAPISpectrometer::getCcdTecState(std::vector<uint8_t> &state)
{
    (void)state;
    return TERRA_ERR_NOT_SUPPORTED;
}

terra_status_t RAPISpectrometer::getCcdTecTemperature(float &temperature)
{
    (void)temperature;
    return TERRA_ERR_NOT_SUPPORTED;
}

terra_status_t RAPISpectrometer::getCCDModel(std::string &model) const
{
    RAPI_DISPATCH_TO_DEVICE([this, &model]() { return getCCDModel(model); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_ccd_model, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    model.assign(resp.begin(), std::find(resp.begin(), resp.end(), 0));
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setCCDModel(const std::string &model) const
{
    RAPI_DISPATCH_TO_DEVICE([this, &model]() { return setCCDModel(model); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (model.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_ccd_model;
    req.insert(req.end(), model.begin(), model.end());
    req.resize(18, 0);
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::setCCDFrequency(const std::string &frequency) const
{
    RAPI_DISPATCH_TO_DEVICE([this, &frequency]() { return setCCDFrequency(frequency); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (frequency.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    auto req = SpectrometerCmd::cmd_set_ccd_frequency;
    req.insert(req.end(), frequency.begin(), frequency.end());
    req.resize(18, 0);
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::getCCDFrequency(std::string &frequency) const
{
    RAPI_DISPATCH_TO_DEVICE([this, &frequency]() { return getCCDFrequency(frequency); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_ccd_frequency, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    frequency.assign(resp.begin(), std::find(resp.begin(), resp.end(), 0));
    double integrationRatio = 0.0;
    if (utils::AlgorithmHelper::parseCcdFrequency(frequency, integrationRatio))
    {
        profile_->integrationRatio = integrationRatio;
    }
    else
    {
        logging::warn("RAPISpectrometer", "Invalid CCD frequency response: " + frequency);
    }
    return TERRA_OK;
}

terra_status_t RAPISpectrometer::setCCDAdcBits(const int &adcBits) const
{
    RAPI_DISPATCH_TO_DEVICE([this, &adcBits]() { return setCCDAdcBits(adcBits); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_ccd_adc_bits;
    req.push_back(static_cast<uint8_t>(adcBits));
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::getCCDAdcBits(int &adcBits) const
{
    RAPI_DISPATCH_TO_DEVICE([this, &adcBits]() { return getCCDAdcBits(adcBits); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_ccd_adc_bits, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    // 检查响应是否为空
    if (resp.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    adcBits = resp[0];
    return TERRA_OK;
}

// ---- raw IO ----
terra_status_t RAPISpectrometer::universalWrite(const std::vector<uint8_t> &data)
{
    RAPI_DISPATCH_TO_DEVICE([this, &data]() { return universalWrite(data); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_universal_write;
    for (uint8_t d : data)
    {
        req.push_back(d);
    }
    return transport_->write(req);
}

terra_status_t RAPISpectrometer::universalRead(std::vector<uint8_t> &buf)
{
    RAPI_DISPATCH_TO_DEVICE([this, &buf]() { return universalRead(buf); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_universal_read, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    // 检查响应是否为空
    if (resp.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    buf = std::move(resp);
    return TERRA_OK;
}

bool RAPISpectrometer::isFirmwareSupportsControl()
{
    if (firmwareVersion.size() < 11)
    {
        return false;
    }

    if (!Terra::mContains(firmwareVersion, "-"))
    {
        return false;
    }

    // 移除小数点
    std::string buf = Terra::mReplace(firmwareVersion, ".", "", -1);
    std::vector<std::string> parts = Terra::mSplit(buf, "-");

    if (parts.size() != 2)
    {
        return false;
    }

    int mainBoardVersion = Terra::stringToInt(parts[0]);
    return mainBoardVersion >= 240;
}

} // namespace terra::driver
