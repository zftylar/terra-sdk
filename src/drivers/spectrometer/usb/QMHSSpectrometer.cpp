#include "../../../utils/StrayLightPoints.h"
//
// Created by DELL on 2026/6/1.
//

#include "QMHSSpectrometer.h"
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

namespace terra
{
namespace driver
{
namespace
{
thread_local const QMHSSpectrometer *callbackDevice = nullptr; // 当前线程正在执行的设备回调。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待分发回调的最大帧数。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志最短间隔。
}

#define QMHS_DISPATCH_TO_DEVICE(...)                                                                                      \
    if (closing_)                                                                                                         \
    {                                                                                                                     \
        return TERRA_ERR_DEVICE_CLOSED;                                                                                   \
    }                                                                                                                     \
    if (!commandExecutor_.isWorkerThread())                                                                               \
    {                                                                                                                     \
        return commandExecutor_.execute(__VA_ARGS__);                                                                     \
    }

QMHSSpectrometer::QMHSSpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile,
                                   const std::shared_ptr<transport::IUsbTransport> &transport)
    : profile_(modelProfile), transport_(transport), integrationTimeMs_(modelProfile ? modelProfile->minIntegrationTimeMs : 0.0)
{
}

QMHSSpectrometer::~QMHSSpectrometer()
{
    QMHSSpectrometer::close();
}

terra_status_t QMHSSpectrometer::open()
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

terra_status_t QMHSSpectrometer::initMotherboardPower()
{
    return UsbMotherboardPowerInitializer::initialize(transport_);
}

terra_status_t QMHSSpectrometer::initializeDevice()
{
    std::string serialNumber;
    terra_status_t status = getSerialNumber(serialNumber);
    if (status != TERRA_OK)
    {
        return status;
    }

    std::string ccdModel;
    status = getCCDModel(ccdModel);
    if (status == TERRA_OK && ccdModel.find("G11477-256WB") != std::string::npos)
    {
        // G11477-256WB 与 512WB 的采集参数相同，仅有效像素数为 256。
        profile_->pixelCount = 256;
        logging::info("QMHSSpectrometer", "Detected CCD " + ccdModel + ", pixelCount=256");
    }
    else if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getCCDModel failed during initialization, status=" + std::to_string(status));
    }

    std::string firmwareVersion;
    status = getFirmwareVersion(firmwareVersion);
    if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getFirmwareVersion failed during initialization, status=" + std::to_string(status));
    }

    bool motherboardControlSupported = false;
    status = isSupportMotherboardControl(motherboardControlSupported);
    if (status == TERRA_OK && motherboardControlSupported)
    {
        status = initMotherboardPower();
        if (status != TERRA_OK)
        {
            logging::warn("QMHSSpectrometer", "initMotherboardPower failed during initialization, status=" + std::to_string(status));
        }
    }
    else if (status != TERRA_OK && status != TERRA_ERR_NOT_SUPPORTED)
    {
        logging::warn("QMHSSpectrometer", "isSupportMotherboardControl failed during initialization, status=" + std::to_string(status));
    }

    status = getSpectrumInversion(spectrumInverted_);
    if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getSpectrumInversion failed during initialization, status=" + std::to_string(status));
    }

    std::vector<double> coefficients;
    status = getWavelengthCalibrationCoefficient(coefficients);
    if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getWavelengthCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    status = getNonlinearCalibrationCoefficient(coefficients);
    if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getNonlinearCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    std::vector<int> badPixels;
    status = getBadPixels(badPixels);
    if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getBadPixels failed during initialization, status=" + std::to_string(status));
    }

    std::string frequency;
    status = getCCDFrequency(frequency);
    if (status != TERRA_OK)
    {
        logging::warn("QMHSSpectrometer", "getCCDFrequency failed during initialization, status=" + std::to_string(status));
    }

    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::close()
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
    stopSpectrumStreaming();
    const terra_status_t closeStatus = transport_->close();
    opened_ = false;
    return closeStatus;
}

bool QMHSSpectrometer::isOpen() const
{
    return opened_;
}

terra_status_t QMHSSpectrometer::getSerialNumber(std::string &sn)
{
    QMHS_DISPATCH_TO_DEVICE([this, &sn]() { return getSerialNumber(sn); });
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

terra_status_t QMHSSpectrometer::setSerialNumber(const std::string &sn)
{
    QMHS_DISPATCH_TO_DEVICE([this, &sn]() { return setSerialNumber(sn); });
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

terra_status_t QMHSSpectrometer::setFirmwareVersion(const std::string &ver)
{
    QMHS_DISPATCH_TO_DEVICE([this, &ver]() { return setFirmwareVersion(ver); });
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

terra_status_t QMHSSpectrometer::getFirmwareVersion(std::string &ver)
{
    QMHS_DISPATCH_TO_DEVICE([this, &ver]() { return getFirmwareVersion(ver); });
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

terra_status_t QMHSSpectrometer::getFpgaVersion(std::string &ver)
{
    QMHS_DISPATCH_TO_DEVICE([this, &ver]() { return getFpgaVersion(ver); });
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

terra_status_t QMHSSpectrometer::getZynqFirmwareVersion(std::string &version)
{
    QMHS_DISPATCH_TO_DEVICE([this, &version]() { return getZynqFirmwareVersion(version); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const terra_status_t status = transport_->transfer(SpectrometerCmd::cmd_get_firmware_version_zynq, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    const auto end = std::find(response.begin(), response.end(), 0);
    if (end == response.begin())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    version.assign(response.begin(), end);
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setIntegrationTime(double ms)
{
    if (streamRunning_)
    {
        return TERRA_ERR_STREAM_ACTIVE;
    }
    QMHS_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!profile_ || profile_->integrationRatio <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    double integrationTime = ms;
    if (ms < profile_->minIntegrationTimeMs)
    {
        integrationTime = profile_->minIntegrationTimeMs;
    }
    if (integrationTime > profile_->maxIntegrationTimeMs)
    {
        integrationTime = profile_->maxIntegrationTimeMs;
    }
    auto req = SpectrometerCmd::cmd_set_integration_time;
    const int iTime = static_cast<int>(std::ceil(integrationTime * profile_->integrationRatio));
    auto t = Terra::intToByteVector(Terra::intToUint32Safe(iTime));
    req.insert(req.end(), t.begin(), t.end());
    const auto status = transport_->write(req);
    if (status == TERRA_OK)
    {
        integrationTimeMs_ = integrationTime;
        return clearFrameBuffer();
    }
    return status;
}

terra_status_t QMHSSpectrometer::getIntegrationTime(double &outIntegrationTime)
{
    QMHS_DISPATCH_TO_DEVICE([this, &outIntegrationTime]() { return getIntegrationTime(outIntegrationTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    // 检查 profile
    if (!profile_ || profile_->integrationRatio <= 0)
    {
        logging::error("QMHSSpectrometer", "Invalid profile or integrationRatio");
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> resp(10);
    auto st = transport_->controlTransfer(SpectrometerCmd::cmd_get_integration_time[0], resp);
    if (st != TERRA_OK)
    {
        logging::error("QMHSSpectrometer", "controlTransfer failed");
        return st;
    }

    // QMHS的D3响应将积分时间放在前4个字节，与C#实现保持一致。
    // Decode the first four bytes returned by the D3 request.
    if (resp.size() < 4)
    {
        logging::error("QMHSSpectrometer", "Response too short");
        return TERRA_ERR_INVALID_RESPONSE;
    }
    std::vector<uint8_t> targetIntegrationTime(resp.begin(), resp.begin() + 4);
    uint32_t it = Terra::vectorToInt(targetIntegrationTime);
    outIntegrationTime = (static_cast<double>(it)) / profile_->integrationRatio;
    integrationTimeMs_ = outIntegrationTime;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getMinMaxIntegrationTime(double &min, double &max) const
{
    min = profile_->minIntegrationTimeMs;
    max = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setAverageTimes(int times)
{
    QMHS_DISPATCH_TO_DEVICE([this, times]() { return setAverageTimes(times); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    averageTimes = times;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setTriggerMode(int mode)
{
    QMHS_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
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

terra_status_t QMHSSpectrometer::setFrameBufferNumber(int n)
{
    QMHS_DISPATCH_TO_DEVICE([this, n]() { return setFrameBufferNumber(n); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const int requestedFrameCount = n;
    if (n <= 0)
    {
        n = 1;
    }
    if (n > 4000)
    {
        n = 4000;
    }
    auto req = SpectrometerCmd::cmd_set_frame_buffer;
    req.push_back(static_cast<uint8_t>((n >> 8) & 0xFF));
    req.push_back(static_cast<uint8_t>(n & 0xFF));
    logging::info("QMHSSpectrometer", "setFrameBufferNumber send: requested=" + std::to_string(requestedFrameCount) +
                                          ", applied=" + std::to_string(n) + ", command=[0B 02 " + std::to_string(static_cast<int>(req[2])) + " " +
                                          std::to_string(static_cast<int>(req[3])) + "]");
    const auto st = transport_->write(req, 0);
    if (st == TERRA_OK)
    {
        frameBufferNumber_ = n;
        std::vector<uint8_t> response;
        int actual = 0;
        const terra_status_t readStatus = transport_->read(response, 16, actual, 10);
        std::ostringstream responseText;
        responseText << std::hex << std::uppercase << std::setfill('0');
        for (int i = 0; i < actual && i < static_cast<int>(response.size()); ++i)
        {
            if (i > 0)
            {
                responseText << ' ';
            }
            responseText << std::setw(2) << static_cast<int>(response[i]);
        }
        logging::info("QMHSSpectrometer", "setFrameBufferNumber EP1 response: status=" + std::to_string(readStatus) +
                                              ", actual=" + std::to_string(actual) + ", data=[" + responseText.str() + "]");
        // 等待设备应用新的帧缓存数量，避免下一条配置命令覆盖尚未完成的设置。
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    logging::info("QMHSSpectrometer", "setFrameBufferNumber result: status=" + std::to_string(st) + ", cached=" + std::to_string(frameBufferNumber_));
    return st;
}

terra_status_t QMHSSpectrometer::getWavelengths(std::vector<double> &wavelengths)
{
    QMHS_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    if (wavelengths_.empty())
    {
        std::vector<double> coefficients;
        const terra_status_t status = getWavelengthCalicoeffByGroup(activeWavelengthGroup_, coefficients);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (coefficients.empty() || profile_->pixelCount <= 0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        wavelengths_.resize(static_cast<size_t>(profile_->pixelCount));
        for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
        {
            const double wavelength = Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), coefficients);
            wavelengths_[static_cast<size_t>(pixel)] = std::round(wavelength * 10000.0) / 10000.0;
        }
    }

    wavelengths = wavelengths_;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getWavenumbers(std::vector<double> &wavenumbers)
{
    QMHS_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    if (wavenumbers_.empty())
    {
        std::vector<double> wavelengths;
        terra_status_t status = getWavelengths(wavelengths);
        if (status != TERRA_OK)
        {
            return status;
        }

        int excitedWaveLength = 0;
        status = IDevice::getExcitedWaveLength(excitedWaveLength);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (excitedWaveLength <= 0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        wavenumbers_.resize(wavelengths.size());
        for (size_t pixel = 0; pixel < wavelengths.size(); ++pixel)
        {
            if (wavelengths[pixel] <= 0.0)
            {
                wavenumbers_[pixel] = 0.0;
                continue;
            }
            const double ramanShift = 1.0e7 / static_cast<double>(excitedWaveLength) - 1.0e7 / wavelengths[pixel];
            wavenumbers_[pixel] = std::round(ramanShift * 100.0) / 100.0;
        }
    }

    wavenumbers = wavenumbers_;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getSpectrum(std::vector<double> &spectrum)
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
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    // QMHS及其派生型号的普通单光谱采集固定使用一帧缓存。
    if (frameBufferNumber_ != 1)
    {
        const auto frameStatus = setFrameBufferNumber(1);
        if (frameStatus != TERRA_OK)
        {
            return frameStatus;
        }
    }

    const int sampleCount = std::max(1, averageTimes);
    std::vector<double> sum;
    for (int i = 0; i < sampleCount; ++i)
    {
        const auto readyStatus = waitForFrameBufferReady();
        if (readyStatus != TERRA_OK)
        {
            return readyStatus;
        }
        std::vector<std::vector<double>> frames;
        const auto st = readSpectrumFrames(1, frames);
        if (st != TERRA_OK)
        {
            clearFrameBuffer();
            return st;
        }
        if (frames.empty())
        {
            clearFrameBuffer();
            return TERRA_ERR_INVALID_RESPONSE;
        }
        clearFrameBuffer();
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

terra_status_t QMHSSpectrometer::clearFrameBuffer()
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
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const auto writeStatus = transport_->write(SpectrometerCmd::cmd_clear_frame_buffer, 0);
    if (writeStatus != TERRA_OK)
    {
        return writeStatus;
    }

    // Read the EP1 acknowledgement so it cannot affect the next command.
    std::vector<uint8_t> response;
    int actual = 0;
    return transport_->read(response, 16, actual);
}

terra_status_t QMHSSpectrometer::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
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
        return commandExecutor_.execute([this, &spectra, autoCheck]()
        {
            return getSpectraFromFrameBuffer(spectra, autoCheck);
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
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    if (autoCheck)
    {
        const auto status = waitForFrameBufferReady();
        if (status != TERRA_OK)
        {
            return status;
        }
    }

    // QMHS状态响应中的计数不是本批应读取帧数，始终按已配置帧数读取。
    // Read the configured batch size, matching the validated C# implementation.
    const auto readStatus = readSpectrumFrames(frameBufferNumber_, spectra);
    if (readStatus != TERRA_OK)
    {
        clearFrameBuffer();
        return readStatus;
    }

    return clearFrameBuffer();
}

terra_status_t QMHSSpectrometer::getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck)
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
        return commandExecutor_.execute(
            [this, &frames, autoCheck]() { return getSpectraInfoFromFrameBuffer(frames, autoCheck); });
    }

    std::vector<std::vector<double>> spectra;
    lastFrameInfos_.clear();
    collectFrameInfo_ = true;
    const terra_status_t status = getSpectraFromFrameBuffer(spectra, autoCheck);
    collectFrameInfo_ = false;
    if (status != TERRA_OK)
    {
        return status;
    }
    if (spectra.size() != lastFrameInfos_.size())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    frames.clear();
    frames.reserve(spectra.size());
    for (size_t index = 0; index < spectra.size(); ++index)
    {
        SpectrumFrameInfo frame = lastFrameInfos_[index];
        frame.spectrum.swap(spectra[index]);
        frames.push_back(frame);
    }
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setMotherboardPower(bool enabled)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(enabled ? SpectrometerCmd::cmd_set_motherboard_power_on : SpectrometerCmd::cmd_set_motherboard_power_off);
}

terra_status_t QMHSSpectrometer::getMotherboardPowerState(bool &enabled)
{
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

terra_status_t QMHSSpectrometer::getNonlinearCalibrationOrder(int &order)
{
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

terra_status_t QMHSSpectrometer::setNonlinearCalibrationOrder(int order)
{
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

terra_status_t QMHSSpectrometer::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
{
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

terra_status_t QMHSSpectrometer::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
{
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

terra_status_t QMHSSpectrometer::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
{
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

terra_status_t QMHSSpectrometer::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
{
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

terra_status_t QMHSSpectrometer::getSpectrumInversion(bool &inverted)
{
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

terra_status_t QMHSSpectrometer::setSpectrumInversion(bool inverted)
{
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

terra_status_t QMHSSpectrometer::waitForFrameBufferReady()
{
    const double minReadTimeMs = profile_ ? profile_->minReadDataTime : 0.0;
    const int timeoutMs = static_cast<int>((std::max)((integrationTimeMs_ + minReadTimeMs) * frameBufferNumber_ * 5.0, 1000.0));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;)
    {
        if (closing_ || stopRequested_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        bool complete = false;
        int frameCount = 0;
        const auto status = checkFrameBuffer(complete, frameCount);
        if (status != TERRA_OK && status != TERRA_ERR_INVALID_RESPONSE)
        {
            return status;
        }
        if (status == TERRA_OK && complete)
        {
            return TERRA_OK;
        }
        if (triggerMode_ == 0 && std::chrono::steady_clock::now() >= deadline)
        {
            return TERRA_ERR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

terra_status_t QMHSSpectrometer::isSpectrumReady(bool &ready)
{
    ready = false;
    int count = 0;
    return checkFrameBuffer(ready, count);
}

terra_status_t QMHSSpectrometer::checkFrameBuffer(bool &complete, int &frameCount)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const auto writeStatus = transport_->write(SpectrometerCmd::cmd_check_frame_buffer_status, 0);
    if (writeStatus != TERRA_OK)
    {
        return writeStatus;
    }
    std::vector<uint8_t> response;
    int actual = 0;
    const auto st = transport_->read(response, 10, actual);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (actual < 5 || response.size() < 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    complete = response[2] == 0x11;
    frameCount = (static_cast<int>(response[3]) << 8) | response[4];
    std::ostringstream statusText;
    statusText << std::hex << std::uppercase << std::setfill('0');
    for (int i = 0; i < actual && i < static_cast<int>(response.size()); ++i)
    {
        if (i > 0)
        {
            statusText << ' ';
        }
        statusText << std::setw(2) << static_cast<int>(response[i]);
    }
    logging::info("QMHSSpectrometer", "checkFrameBuffer response: complete=" + std::to_string(complete ? 1 : 0) +
                                          ", frameCount=" + std::to_string(frameCount) + ", data=[" + statusText.str() + "]");
    return TERRA_OK;
}

#if 0
    terra_status_t QMHSSpectrometer::readSpectrumFrames(
        int frameCount, std::vector<std::vector<double>> &spectra) {
        if (!opened_)
            return TERRA_ERR_DEVICE_CLOSED;
        if (frameCount <= 0 || !profile_ || profile_->pixelCount <= 0)
            return TERRA_ERR_INVALID_PARAM;

        const int frameBytes = profile_->pixelCount * 2;
        const auto writeStatus = transport_->write(SpectrometerCmd::cmd_read_spectrum, 0);
        if (writeStatus != TERRA_OK)
            return writeStatus;
        // 0x09 由设备切换到 EP2 输出，确保数据端点已经准备好。
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        // QMHS鏍规嵁璁惧甯х紦瀛樿繛缁緭鍑猴紝EP2鎸夊崟甯уぇ灏忓垎娆¤鍙栥€?
        // 閬垮厤Windows/libusb鍦ㄨ法澶氫釜USB鐭寘鏃剁瓑寰呮暣鎵归暱搴﹁€岃秴鏃躲€?
        waitForUsbResponse();
        const int expectedBytes = frameBytes * frameCount;
        // 0x09 命令后设备连续输出整批缓存数据，单次读取完整批次。
        // 这与 C# 的 EP2Reader 读取策略一致，避免改变 USB 请求边界。
        std::vector<uint8_t> raw;
        int actual = 0;
        // 使用短超时取得当前 EP2 已完成的数据，避免整帧边界没有短包时等待默认 1 秒。
        const double minReadTimeMs = profile_->minReadDataTime;
        const int timeoutMs = static_cast<int>((std::max)(
            (integrationTimeMs_ + minReadTimeMs) * frameCount * 5.0, 1000.0));
        const auto readStatus = transport_->read(raw, expectedBytes, actual, timeoutMs);
        std::vector<uint8_t> raw;
        const double minReadTimeMs = profile_->minReadDataTime;
        const int timeoutMs = static_cast<int>((std::max)(
            (integrationTimeMs_ + minReadTimeMs) * frameCount * 5.0, 1000.0));
        const auto readStatus = transport_->read(raw, expectedBytes, actual, timeoutMs);
        if (readStatus != TERRA_OK)
            return readStatus;
        if (actual <= 0 || actual % frameBytes != 0 ||
            raw.size() != static_cast<size_t>(actual))
            return TERRA_ERR_INVALID_RESPONSE;

        const int actualFrameCount = actual / frameBytes;
        spectra.assign(actualFrameCount, std::vector<double>(profile_->pixelCount));
        for (int frame = 0; frame < actualFrameCount; ++frame) {
            for (int pixel = 0; pixel < profile_->pixelCount; ++pixel) {
                const int offset = frame * frameBytes + pixel * 2;
                spectra[frame][pixel] = static_cast<double>(
                    static_cast<uint16_t>(raw[offset]) |
                    (static_cast<uint16_t>(raw[offset + 1]) << 8));
            }
            if (spectrumInverted_)
                std::reverse(spectra[frame].begin(), spectra[frame].end());
        }
        return TERRA_OK;
    }

#endif

terra_status_t QMHSSpectrometer::readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (frameCount <= 0 || !profile_ || profile_->pixelCount <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    const int frameBytes = profile_->pixelCount * 2;
    const double minReadTimeMs = profile_->minReadDataTime;
    const int timeoutMs = static_cast<int>((std::max)((integrationTimeMs_ + minReadTimeMs) * frameCount * 5.0, 1000.0));
    const int expectedBytes = frameBytes * frameCount;
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(expectedBytes));
    const int maxChunkFrameCount = 100;
    int framesRead = 0;
    while (framesRead < frameCount)
    {
        const int chunkFrameCount = (std::min)(maxChunkFrameCount, frameCount - framesRead);
        const int chunkBytes = chunkFrameCount * frameBytes;
        if (framesRead == 0)
        {
            // 读谱命令仅发送一次，避免长积分期间 E0 确认超时后重复触发；后续按动态超时读取并校验完整数据。
            logging::spectrumReadDebug("QMHSSpectrometer", profile_->serialNumber, 0, frameCount);
            const terra_status_t writeStatus = transport_->writeNoVerify(SpectrometerCmd::cmd_read_spectrum, 0);
            if (writeStatus != TERRA_OK)
            {
                return writeStatus;
            }
        }

        std::vector<uint8_t> chunk;
        int actual = 0;
        const terra_status_t readStatus = transport_->read(chunk, chunkBytes, actual, timeoutMs);
        if (readStatus != TERRA_OK)
        {
            return readStatus;
        }
        if (actual != chunkBytes || chunk.size() != static_cast<size_t>(chunkBytes))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        raw.insert(raw.end(), chunk.begin(), chunk.end());
        framesRead += chunkFrameCount;
    }

    if (collectFrameInfo_)
    {
        lastFrameInfos_.clear();
        lastFrameInfos_.reserve(static_cast<size_t>(frameCount));
        for (int frame = 0; frame < frameCount; ++frame)
        {
            uint32_t integrationTicks = 0;
            uint32_t frameIndex = 0;
            const uint8_t *rawFrame = raw.data() + static_cast<size_t>(frame) * frameBytes;
            if (!utils::AlgorithmHelper::parseBufferedFrameTail(rawFrame, static_cast<size_t>(frameBytes), integrationTicks, frameIndex)
                || profile_->integrationRatio <= 0.0)
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }

            SpectrumFrameInfo frameInfo;
            frameInfo.integrationTimeMs = static_cast<double>(integrationTicks) / profile_->integrationRatio;
            frameInfo.frameIndex = frameIndex;
            lastFrameInfos_.push_back(frameInfo);
        }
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

terra_status_t QMHSSpectrometer::startSpectrumStreaming(const SpectrumCallback &cb)
{
    QMHS_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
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
    const terra_status_t status = commandExecutor_.postAcquisition([this]() { return acquireStreamingSpectra(); });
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

terra_status_t QMHSSpectrometer::stopSpectrumStreaming()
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

terra_status_t QMHSSpectrometer::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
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

terra_status_t QMHSSpectrometer::acquireStreamingSpectra()
{
    if (!streamRunning_ || !opened_)
    {
        return TERRA_OK;
    }

    // 限制批量原始数据与解码结果的估算内存，避免大缓存请求耗尽内存。
    const size_t maxBatchBytes = 64u * 1024u * 1024u;
    const size_t pixelCount = profile_ && profile_->pixelCount > 0 ? static_cast<size_t>(profile_->pixelCount) : 0;
    const size_t bytesPerFrame = pixelCount * (4u + 2u * sizeof(double)) + 24u + sizeof(std::vector<double>);
    if (pixelCount == 0 || static_cast<size_t>((std::max)(1, frameBufferNumber_)) > maxBatchBytes / bytesPerFrame)
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        streamRunning_ = false;
        streamLastError_ = TERRA_ERR_INVALID_PARAM;
        streamStopping_ = callbackActive_;
        streamCallback_ = SpectrumCallback();
        callbackEvents_.clear();
        logging::warn("QMHSSpectrometer", "Streaming batch exceeds temporary memory limit");
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<std::vector<double>> spectra;
    const terra_status_t status = getSpectraFromFrameBuffer(spectra, true);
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
            for (size_t index = 0; index < spectra.size(); ++index)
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
                        logging::warn("QMHSSpectrometer", "Streaming queue full; dropped=" + std::to_string(droppedCallbackFrames_));
                    }
                }
                callbackEvents_.push_back(std::move(spectra[index]));
            }
            callbackCondition_.notify_one();
        }
    }
    if (streamRunning_ && opened_)
    {
        const terra_status_t next = commandExecutor_.postAcquisition([this]() { return acquireStreamingSpectra(); });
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

void QMHSSpectrometer::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&QMHSSpectrometer::callbackLoop, this);
}

void QMHSSpectrometer::stopCallbackDispatcher()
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

void QMHSSpectrometer::callbackLoop()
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
            const QMHSSpectrometer *previousCallbackDevice = callbackDevice;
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
terra_status_t QMHSSpectrometer::setActiveWavelengthCalicoeff(int groupId)
{
    QMHS_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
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
    wavelengths_.clear();
    wavenumbers_.clear();
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t QMHSSpectrometer::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    QMHS_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<double> valuesRead;
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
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
    coeffs = valuesRead;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t QMHSSpectrometer::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    QMHS_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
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
    wavelengths_.clear();
    wavenumbers_.clear();
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
{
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
    applyNonlinearCoefficients("QMHSSpectrometer", status, values, coeffs);
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
{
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

terra_status_t QMHSSpectrometer::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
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
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
{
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
    return TERRA_OK;
}


terra_status_t QMHSSpectrometer::getStrayLightPoints(std::vector<int> &points)
{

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

terra_status_t QMHSSpectrometer::setStrayLightPoints(const std::vector<int> &points)
{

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

terra_status_t QMHSSpectrometer::getBadPixels(std::vector<int> &pixels)
{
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

    int count = static_cast<int>(badRaw.length()) / 4;
    for (size_t i = 0; i < count; i++)
    {
        std::string item;
        if (badRaw.length() < i * 4 + 4)
        {
            item = badRaw.substr(i * 4, i * 4 + badRaw.length() % 4);
        }
        else
        {
            item = badRaw.substr(i * 4, (i + 1) * 4);
        }
        if ("0000" != item && !item.empty())
        {
            try
            {
                pixels.push_back(stoi(item));
            }
            catch (...)
            {
            }
        }
    }
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setBadPixels(const std::vector<int> &pixels)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (pixels.size() > 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    //转换参数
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
    auto req = SpectrometerCmd::cmd_set_bad_pixel;
    req.insert(req.end(), result.begin(), result.end());
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getExcitedWaveLength(std::string &excitedWaveLength)
{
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

terra_status_t QMHSSpectrometer::setExcitedWaveLength(const std::string &excitedWaveLength)
{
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

terra_status_t QMHSSpectrometer::getIntegrationRatio(double &ratio) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ratio = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getMinReadDataTime(double &ms) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ms = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getMaxIntensity(double &intensity) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    intensity = profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getPixelCount(int &pixelCountOut) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    pixelCountOut = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getSlit(std::string &slit)
{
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

terra_status_t QMHSSpectrometer::setSlit(const std::string &slit)
{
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

terra_status_t QMHSSpectrometer::isSupportMotherboardControl(bool &isSupport)
{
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

terra_status_t QMHSSpectrometer::setSupportMotherboardControl(bool isSupport)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_supports_motherboard_control;
    req.push_back(0xA0);
    req.push_back(isSupport ? 0x11 : 0x00);
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::setTriggerDelayEnable(bool enable)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = enable ? SpectrometerCmd::cmd_set_trigger_delay_on : SpectrometerCmd::cmd_set_trigger_delay_off;
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::setTriggerDelayTime(double delayTime)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    int dTime = static_cast<int>(delayTime * 48);
    auto req = SpectrometerCmd::cmd_set_trigger_delay_time;
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime % 256));
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getTriggerDelayTime(double &delayTime)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_trigger_delay_time, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (resp.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks =
        (static_cast<uint32_t>(resp[2]) << 24) | (static_cast<uint32_t>(resp[3]) << 16) | (static_cast<uint32_t>(resp[4]) << 8) | resp[5];
    delayTime = ticks / 48.0;
    return TERRA_OK;
}

// ---- lamp control ----
terra_status_t QMHSSpectrometer::setLampEnable(bool enable)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off;
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::setLampDelayTime(double delayTime)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    int dTime = static_cast<int>(delayTime * 48);
    auto req = SpectrometerCmd::cmd_set_lamp_delay_time;
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime % 256));
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getLampDelayTime(double &delayTime)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_lamp_delay_time, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (resp.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks =
        (static_cast<uint32_t>(resp[2]) << 24) | (static_cast<uint32_t>(resp[3]) << 16) | (static_cast<uint32_t>(resp[4]) << 8) | resp[5];
    delayTime = ticks / 48.0;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setLampInterval(double interval)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    int dTime = static_cast<int>(interval * 48);
    auto req = SpectrometerCmd::cmd_set_lamp_delay_interval;
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime % 256));
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getLampInterval(double &interval)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_lamp_delay_interval, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (resp.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks =
        (static_cast<uint32_t>(resp[2]) << 24) | (static_cast<uint32_t>(resp[3]) << 16) | (static_cast<uint32_t>(resp[4]) << 8) | resp[5];
    interval = ticks / 48.0;
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setLampWidth(double width)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    int dTime = static_cast<int>(width * 48);
    auto req = SpectrometerCmd::cmd_set_lamp_delay_width;
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime / 256 % 256));
    req.push_back(static_cast<uint8_t>(dTime % 256));
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getLampWidth(double &width)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_lamp_delay_width, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (resp.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks =
        (static_cast<uint32_t>(resp[2]) << 24) | (static_cast<uint32_t>(resp[3]) << 16) | (static_cast<uint32_t>(resp[4]) << 8) | resp[5];
    width = ticks / 48.0;
    return TERRA_OK;
}

// ---- CCD/TEC ----
terra_status_t QMHSSpectrometer::setCcdTecEnable(const bool &isOn)
{
    QMHS_DISPATCH_TO_DEVICE([this, isOn]() { return setCcdTecEnable(isOn); });
    auto req = isOn ? SpectrometerCmd::cmd_set_spectrometer_ccd_tec_on : SpectrometerCmd::cmd_set_spectrometer_ccd_tec_off;
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::setCcdTecTemperature(const int &temperature)
{
    QMHS_DISPATCH_TO_DEVICE([this, temperature]() { return setCcdTecTemperature(temperature); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    int temp = temperature;
    if (temperature < -30)
    {
        temp = -30;
    }
    else if (temperature > 60)
    {
        temp = 60;
    }
    targetTemperature = temp;
    auto req = SpectrometerCmd::cmd_set_spectrometer_ccd_tec_temperature;
    req.push_back(temperature < 0 ? 0x01 : 0x00);
    req.push_back(static_cast<uint8_t>(std::abs(temp)));
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getCcdTecState(std::vector<uint8_t> &state)
{
    QMHS_DISPATCH_TO_DEVICE([this, &state]() { return getCcdTecState(state); });
    std::vector<uint8_t> resp;
    auto st = transport_->transfer(SpectrometerCmd::cmd_get_ccd_tec_status, resp, RESP_DATA_LENGTH);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (resp.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    state = std::move(resp);
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::getRamanShiftGap(int &gap)
{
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

terra_status_t QMHSSpectrometer::setRamanShiftGap(int gap)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_raman_shift_gap;
    const std::string value = std::to_string(gap);
    command.insert(command.end(), value.begin(), value.end());
    return transport_->write(SpectrometerCmd::cmd_wrapper(command, 18));
}

terra_status_t QMHSSpectrometer::getCcdTecTemperature(float &temperature)
{
    std::vector<uint8_t> state;
    const terra_status_t status = getCcdTecState(state);
    if (status != TERRA_OK)
    {
        return status;
    }
    return decodeCcdTecTemperature(state, temperature);
}

terra_status_t QMHSSpectrometer::getCCDModel(std::string &model) const
{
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

terra_status_t QMHSSpectrometer::setCCDModel(const std::string &model) const
{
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

terra_status_t QMHSSpectrometer::setCCDFrequency(const std::string &frequency) const
{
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

terra_status_t QMHSSpectrometer::getCCDFrequency(std::string &frequency) const
{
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
        logging::warn("QMHSSpectrometer", "Invalid CCD frequency response: " + frequency);
    }
    return TERRA_OK;
}

terra_status_t QMHSSpectrometer::setCCDAdcBits(const int &adcBits) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_ccd_adc_bits;
    req.push_back(static_cast<uint8_t>(adcBits));
    return transport_->write(req);
}

terra_status_t QMHSSpectrometer::getCCDAdcBits(int &adcBits) const
{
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
terra_status_t QMHSSpectrometer::universalWrite(const std::vector<uint8_t> &data)
{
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

terra_status_t QMHSSpectrometer::universalRead(std::vector<uint8_t> &buf)
{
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

bool QMHSSpectrometer::isFirmwareSupportsControl()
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

} // namespace driver
} // namespace terra

#undef QMHS_DISPATCH_TO_DEVICE
