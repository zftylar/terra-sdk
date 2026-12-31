#include "../../../utils/StrayLightPoints.h"
//
// Created by DELL on 2026/6/1.
//

#include "GODPSpectrometer.h"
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
thread_local const GODPSpectrometer *callbackDevice = nullptr; // 当前线程正在执行的设备回调。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待分发回调的最大帧数。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志最短间隔。
}

#define GODP_DISPATCH_TO_DEVICE(...)                                                                                      \
    if (closing_)                                                                                                         \
    {                                                                                                                     \
        return TERRA_ERR_DEVICE_CLOSED;                                                                                   \
    }                                                                                                                     \
    if (!commandExecutor_.isWorkerThread())                                                                               \
    {                                                                                                                     \
        return commandExecutor_.execute(__VA_ARGS__);                                                                     \
    }

GODPSpectrometer::GODPSpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile,
                                   const std::shared_ptr<transport::IUsbTransport> &transport)
    : profile_(modelProfile), transport_(transport)
{
}

GODPSpectrometer::~GODPSpectrometer()
{
    GODPSpectrometer::close();
}

terra_status_t GODPSpectrometer::open()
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
    }
    else
    {
        startCallbackDispatcher();
    }
    return st;
}

terra_status_t GODPSpectrometer::close()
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
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    terra_status_t powerStatus = TERRA_OK;
    if (motherboardPowered_)
    {
        powerStatus = transport_->write(SpectrometerCmd::cmd_set_motherboard_power_off);
    }
    const terra_status_t closeStatus = transport_->close();
    motherboardPowered_ = false;
    opened_ = false;
    return powerStatus != TERRA_OK ? powerStatus : closeStatus;
}

bool GODPSpectrometer::isOpen() const
{
    return opened_;
}

terra_status_t GODPSpectrometer::getSerialNumber(std::string &sn)
{
    GODP_DISPATCH_TO_DEVICE([this, &sn]() { return getSerialNumber(sn); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setSerialNumber(const std::string &sn)
{
    GODP_DISPATCH_TO_DEVICE([this, &sn]() { return setSerialNumber(sn); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setFirmwareVersion(const std::string &ver)
{
    GODP_DISPATCH_TO_DEVICE([this, &ver]() { return setFirmwareVersion(ver); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getFirmwareVersion(std::string &ver)
{
    GODP_DISPATCH_TO_DEVICE([this, &ver]() { return getFirmwareVersion(ver); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getFpgaVersion(std::string &ver)
{
    GODP_DISPATCH_TO_DEVICE([this, &ver]() { return getFpgaVersion(ver); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getZynqFirmwareVersion(std::string &version)
{
    GODP_DISPATCH_TO_DEVICE([this, &version]() { return getZynqFirmwareVersion(version); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setIntegrationTime(double ms)
{
    // 连续采集与设置命令共用设备队列，当前批次结束后更新积分时间。
    GODP_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    double integrationTime = ms;
    if (ms < profile_->minIntegrationTimeMs)
    {
        integrationTime = profile_->minIntegrationTimeMs;
    }
    if (profile_->maxIntegrationTimeMs > 0.0 && integrationTime > profile_->maxIntegrationTimeMs)
    {
        integrationTime = profile_->maxIntegrationTimeMs;
    }
    auto req = SpectrometerCmd::cmd_set_integration_time;
    int iTime = Terra::doubleToInt(integrationTime * profile_->integrationRatio);
    auto t = Terra::intToByteVector(Terra::intToUint32Safe(iTime));
    req.insert(req.end(), t.begin(), t.end());
    const auto status = writeAndCheckResponse(req, 1);
    if (status == TERRA_OK)
    {
        integrationTimeMs_ = integrationTime;
        return clearFrameBuffer();
    }
    return status;
}

terra_status_t GODPSpectrometer::getIntegrationTime(double &outIntegrationTime)
{
    GODP_DISPATCH_TO_DEVICE([this, &outIntegrationTime]() { return getIntegrationTime(outIntegrationTime); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    // 检查 profile
    if (!profile_ || profile_->integrationRatio <= 0)
    {
        logging::error("GODPSpectrometer", "Invalid profile or integrationRatio");
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> resp(10);
    auto st = transport_->controlTransfer(SpectrometerCmd::cmd_get_integration_time[0], resp);
    if (st != TERRA_OK)
    {
        logging::error("GODPSpectrometer", "controlTransfer failed");
        return st;
    }

    // Electron封装按D3响应的前4字节读取积分时间。
    if (resp.size() < 4)
    {
        logging::error("GODPSpectrometer", "Response too short");
        return TERRA_ERR_INVALID_RESPONSE;
    }
    std::vector<uint8_t> targetIntegrationTime(resp.begin(), resp.begin() + 4);
    uint32_t it = Terra::vectorToInt(targetIntegrationTime);
    outIntegrationTime = (static_cast<double>(it)) / profile_->integrationRatio;
    integrationTimeMs_ = outIntegrationTime;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getMinMaxIntegrationTime(double &min, double &max) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    min = profile_->minIntegrationTimeMs;
    max = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::setAverageTimes(int times)
{
    GODP_DISPATCH_TO_DEVICE([this, times]() { return setAverageTimes(times); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    averageTimes = (std::max)(1, times);
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::setTriggerMode(int mode)
{
    if (mode < 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    GODP_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    const auto status = writeAndCheckResponse(req, 1);
    if (status == TERRA_OK)
    {
        triggerMode_ = mode;
    }
    return status;
}

terra_status_t GODPSpectrometer::setFrameBufferNumber(int n)
{
    GODP_DISPATCH_TO_DEVICE([this, n]() { return setFrameBufferNumber(n); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (n <= 0)
    {
        n = 1;
    }
    if (n > 30000)
    {
        n = 30000;
    }

    auto req = SpectrometerCmd::cmd_set_frame_buffer;
    req.push_back(static_cast<uint8_t>((n >> 8) & 0xFF));
    req.push_back(static_cast<uint8_t>(n & 0xFF));
    const auto st = writeAndCheckResponse(req, 2);
    if (st == TERRA_OK)
    {
        frameBufferNumber_ = n;
    }
    return st;
}

terra_status_t GODPSpectrometer::getWavelengths(std::vector<double> &wavelengths)
{
    GODP_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (wavelengthCoefficients_.empty())
    {
        const auto status = getWavelengthCalicoeffByGroup(activeWavelengthGroup_, wavelengthCoefficients_);
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    wavelengths_.resize(static_cast<size_t>(profile_->pixelCount));
    for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
    {
        const double wavelength = Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), wavelengthCoefficients_);
        wavelengths_[static_cast<size_t>(pixel)] = std::round(wavelength * 10000.0) / 10000.0;
    }
    wavelengths = wavelengths_;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getWavenumbers(std::vector<double> &wavenumbers)
{
    GODP_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (wavelengths_.empty())
    {
        const auto status = getWavelengths(wavelengths_);
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    if (ramanShiftCoefficients_.empty())
    {
        // 拉曼定标系数不可用时，后续退回激发波长公式计算。
        getRamanShiftCalibrationCoefficient(ramanShiftCoefficients_);
    }
    if (excitedWaveLength_ <= 0)
    {
        int excitedWaveLength = 0;
        if (IDevice::getExcitedWaveLength(excitedWaveLength) == TERRA_OK)
        {
            excitedWaveLength_ = excitedWaveLength;
        }
    }

    // Electron封装将0x1F作为拉曼位移偏移量单独读取。
    std::vector<uint8_t> gapResponse;
    if (transport_->transfer(std::vector<uint8_t>{0x05, 0x1F}, gapResponse, RESP_DATA_LENGTH) == TERRA_OK)
    {
        const auto end = std::find(gapResponse.begin(), gapResponse.end(), 0);
        try
        {
            ramanShiftGap_ = std::stod(std::string(gapResponse.begin(), end));
        }
        catch (...)
        {
            ramanShiftGap_ = 0.0;
        }
    }

    wavenumbers_.resize(wavelengths_.size());
    for (size_t pixel = 0; pixel < wavelengths_.size(); ++pixel)
    {
        if (!ramanShiftCoefficients_.empty())
        {
            wavenumbers_[pixel] = Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), ramanShiftCoefficients_) - ramanShiftGap_;
        }
        else if (excitedWaveLength_ > 0 && wavelengths_[pixel] > 0.0)
        {
            wavenumbers_[pixel] = 1.0e7 / static_cast<double>(excitedWaveLength_) - 1.0e7 / wavelengths_[pixel] - ramanShiftGap_;
        }
        else
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
    }
    wavenumbers = wavenumbers_;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getSpectrum(std::vector<double> &spectrum)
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

    // GODP普通单光谱采集固定使用一帧缓存。
    if (frameBufferNumber_ != 1)
    {
        const auto frameStatus = setFrameBufferNumber(1);
        if (frameStatus != TERRA_OK)
        {
            return frameStatus;
        }
        const auto clearStatus = clearFrameBuffer();
        if (clearStatus != TERRA_OK)
        {
            return clearStatus;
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
            return st;
        }
        const auto clearStatus = clearFrameBuffer();
        if (clearStatus != TERRA_OK)
        {
            return clearStatus;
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
        // 多帧平均后的强度只保留整数部分，单帧维持原有处理。
        spectrum[pixel] = sampleCount > 1 ? std::trunc(sum[pixel] / sampleCount) : std::round(sum[pixel] / sampleCount);
    }
    applyBadPixelCorrection(spectrum);
    removeNoise(spectrum);
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::clearFrameBuffer()
{
    GODP_DISPATCH_TO_DEVICE([this]() { return clearFrameBuffer(); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return writeAndCheckResponse(SpectrometerCmd::cmd_clear_frame_buffer, 2);
}

terra_status_t GODPSpectrometer::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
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

    const auto readStatus = readSpectrumFrames(frameBufferNumber_, spectra);
    const auto clearStatus = clearFrameBuffer();
    return readStatus != TERRA_OK ? readStatus : clearStatus;
}

terra_status_t GODPSpectrometer::getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck)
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

terra_status_t GODPSpectrometer::setMotherboardPower(bool enabled)
{
    GODP_DISPATCH_TO_DEVICE([this, enabled]() { return setMotherboardPower(enabled); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    // GODP 主板电源命令仅需写入 EP1；部分固件不会及时更新 EP0 最近命令，不能以 EP0 回读作为命令是否生效的依据。
    const auto status = transport_->writeNoVerify(
        enabled ? SpectrometerCmd::cmd_set_motherboard_power_on : SpectrometerCmd::cmd_set_motherboard_power_off);
    if (status == TERRA_OK)
    {
        motherboardPowered_ = enabled;
    }
    return status;
}

terra_status_t GODPSpectrometer::getMotherboardPowerState(bool &enabled)
{
    GODP_DISPATCH_TO_DEVICE([this, &enabled]() { return getMotherboardPowerState(enabled); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getNonlinearCalibrationOrder(int &order)
{
    GODP_DISPATCH_TO_DEVICE([this, &order]() { return getNonlinearCalibrationOrder(order); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setNonlinearCalibrationOrder(int order)
{
    GODP_DISPATCH_TO_DEVICE([this, order]() { return setNonlinearCalibrationOrder(order); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return getLaserPowerCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return setLaserPowerCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return getYAxisCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return setYAxisCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getSpectrumInversion(bool &inverted)
{
    GODP_DISPATCH_TO_DEVICE([this, &inverted]() { return getSpectrumInversion(inverted); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    if (response.size() < 2 )
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    inverted = response[1] == 0x11;
    spectrumInverted_ = inverted;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::setSpectrumInversion(bool inverted)
{
    GODP_DISPATCH_TO_DEVICE([this, inverted]() { return setSpectrumInversion(inverted); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::isSpectrumReady(bool &ready)
{
    ready = false;
    int count = 0;
    return checkFrameBuffer(ready, count);
}

terra_status_t GODPSpectrometer::checkFrameBuffer(bool &complete, int &frameCount)
{
    GODP_DISPATCH_TO_DEVICE([this, &complete, &frameCount]() { return checkFrameBuffer(complete, frameCount); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> response;
    const auto st = transport_->transfer(SpectrometerCmd::cmd_check_frame_buffer_status, response, 10);
    if (st != TERRA_OK)
    {
        return st;
    }
    if (response.size() < 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    complete = response[2] == 0x11;
    frameCount = (static_cast<int>(response[3]) << 8) | response[4];
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra)
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (frameCount <= 0 || !profile_ || profile_->pixelCount <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    // USB 帧由有效像素和 24 字节帧尾组成，帧尾只用于读取帧信息。
    const int frameTailBytes = 24;
    const int frameBytes = profile_->pixelCount * 4 + frameTailBytes;
    const int framesPerChunk = 10;
    const double minReadTimeMs = profile_->minReadDataTime;
    const int timeoutMs = static_cast<int>((std::max)((integrationTimeMs_ + minReadTimeMs) * frameCount * 5.0, 1000.0));
    std::vector<uint8_t> raw;
    raw.reserve(static_cast<size_t>(frameBytes) * frameCount);
    for (int firstFrame = 0; firstFrame < frameCount; firstFrame += framesPerChunk)
    {
        const int chunkFrames = (std::min)(framesPerChunk, frameCount - firstFrame);
        const int chunkBytes = chunkFrames * frameBytes;

        // GODP的0x09命令需要同时指定缓存起始帧和本次读取帧数。
        const std::vector<uint8_t> readCommand = {0x09, static_cast<uint8_t>((firstFrame >> 8) & 0xFF), static_cast<uint8_t>(firstFrame & 0xFF),
                                                  static_cast<uint8_t>((chunkFrames >> 8) & 0xFF), static_cast<uint8_t>(chunkFrames & 0xFF)};
        // 每块读谱命令仅发送一次，保留起始帧和帧数；不在长积分期间执行 E0 确认或自动重发。
        logging::spectrumReadDebug("GODPSpectrometer", profile_->serialNumber, firstFrame, chunkFrames);
        const auto writeStatus = transport_->writeNoVerify(readCommand, 0);
        if (writeStatus != TERRA_OK)
        {
            return writeStatus;
        }

        std::vector<uint8_t> chunk;
        int actual = 0;
        const auto readStatus = transport_->read(chunk, chunkBytes, actual, timeoutMs);
        if (readStatus != TERRA_OK)
        {
            return readStatus;
        }
        if (actual != chunkBytes || chunk.size() != static_cast<size_t>(chunkBytes))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        raw.insert(raw.end(), chunk.begin(), chunk.end());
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

    spectra.assign(frameCount, std::vector<double>(profile_->pixelCount, 0.0));
    for (int frame = 0; frame < frameCount; ++frame)
    {
        std::vector<double> &spectrum = spectra[frame];
        for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
        {
            const int offset = frame * frameBytes + pixel * 4;
            // GODP每个像素占4字节，有效值由18位像素数据组成。
            const int value =
                ((static_cast<int>(raw[offset]) & 0x03) << 16) | (static_cast<int>(raw[offset + 3]) << 8) | static_cast<int>(raw[offset + 2]);
            spectrum[pixel] = static_cast<double>(value);
        }

        if (spectrumInverted_)
        {
            std::reverse(spectrum.begin(), spectrum.end());
        }
    }
    return TERRA_OK;
}

void GODPSpectrometer::removeNoise(std::vector<double> &spectrum)
{
    if (spectrum.size() < 2)
    {
        return;
    }

    std::vector<double> result(spectrum.size(), 0.0);
    result[0] = (spectrum[0] + spectrum[1]) / 2.0;
    for (size_t pixel = 1; pixel < spectrum.size(); ++pixel)
    {
        const double difference =
            spectrum[pixel - 1] > spectrum[pixel] ? spectrum[pixel - 1] - spectrum[pixel] : spectrum[pixel] - spectrum[pixel - 1];
        if (difference <= 20.0)
        {
            result[pixel] = (spectrum[pixel - 1] + spectrum[pixel]) / 2.0;
        }
        else
        {
            const double weight = difference / 20.0;
            result[pixel] = (weight * spectrum[pixel] + spectrum[pixel - 1]) / (weight + 1.0);
        }
        result[pixel] = std::floor(result[pixel]);
    }
    result[0] = std::floor(result[0]);
    spectrum.swap(result);
}

terra_status_t GODPSpectrometer::writeAndCheckResponse(const std::vector<uint8_t> &request, size_t prefixLength)
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!transport_ || request.empty() || prefixLength == 0 || prefixLength > request.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    // C#实现首次应答不匹配时会重新发送一次，GODP保持相同行为。
    const int maxAttempts = 2;
    terra_status_t lastStatus = TERRA_ERR_INVALID_RESPONSE;
    for (int attempt = 0; attempt < maxAttempts; ++attempt)
    {
        lastStatus = transport_->write(request, 0);
        if (lastStatus != TERRA_OK)
        {
            continue;
        }

        std::vector<uint8_t> response;
        int actual = 0;
        lastStatus = transport_->read(response, 10, actual);
        if (lastStatus != TERRA_OK)
        {
            continue;
        }
        if (actual >= static_cast<int>(prefixLength) && response.size() >= prefixLength &&
            std::equal(request.begin(), request.begin() + prefixLength, response.begin()))
        {
            return TERRA_OK;
        }
        lastStatus = TERRA_ERR_INVALID_RESPONSE;
    }
    return lastStatus;
}

terra_status_t GODPSpectrometer::initializeDevice()
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    std::string serialNumber;
    terra_status_t status = getSerialNumber(serialNumber);
    if (status != TERRA_OK)
    {
        return status;
    }

    std::string version;
    status = getFirmwareVersion(version);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "getFirmwareVersion failed during initialization, status=" + std::to_string(status));
    }

    std::string ccdFrequency;
    status = getCCDFrequency(ccdFrequency);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "getCCDFrequency failed during initialization, status=" + std::to_string(status));
    }

    bool motherboardControlSupported = false;
    const terra_status_t supportStatus = isSupportMotherboardControl(motherboardControlSupported);
    if (supportStatus == TERRA_OK && motherboardControlSupported)
    {
        const terra_status_t motherboardStatus = initMotherboardPower();
        if (motherboardStatus != TERRA_OK)
        {
            logging::warn("GODPSpectrometer",
                          "initMotherboardPower failed during initialization, status=" + std::to_string(motherboardStatus));
        }
    }
    else if (supportStatus != TERRA_OK && supportStatus != TERRA_ERR_NOT_SUPPORTED)
    {
        logging::warn("GODPSpectrometer",
                      "isSupportMotherboardControl failed during initialization, status=" + std::to_string(supportStatus));
    }

    status = getSpectrumInversion(spectrumInverted_);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "getSpectrumInversion failed during initialization, status=" + std::to_string(status));
    }

    status = getBadPixels(badPixels_);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "getBadPixels failed during initialization, status=" + std::to_string(status));
    }

    status = getWavelengthCalibrationCoefficient(wavelengthCoefficients_);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer",
                      "getWavelengthCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    status = getRamanShiftCalibrationCoefficient(ramanShiftCoefficients_);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer",
                      "getRamanShiftCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    status = IDevice::getExcitedWaveLength(excitedWaveLength_);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "getExcitedWaveLength failed during initialization, status=" + std::to_string(status));
    }

    status = setCcdTecTemperature(targetTemperature);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "setCcdTecTemperature failed during initialization, status=" + std::to_string(status));
    }

    status = setFrameBufferNumber(frameBufferNumber_);
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "setFrameBufferNumber failed during initialization, status=" + std::to_string(status));
        return TERRA_OK;
    }

    status = clearFrameBuffer();
    if (status != TERRA_OK)
    {
        logging::warn("GODPSpectrometer", "clearFrameBuffer failed during initialization, status=" + std::to_string(status));
    }
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::initMotherboardPower()
{
    const terra_status_t status = UsbMotherboardPowerInitializer::initialize(transport_);
    if (status == TERRA_OK)
    {
        motherboardPowered_ = true;
    }
    return status;
}

terra_status_t GODPSpectrometer::waitForFrameBufferReady()
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    const double frameTimeMs = (std::max)(integrationTimeMs_ + profile_->minReadDataTime, 20.0);
    const double expectedMs = frameTimeMs * frameBufferNumber_;
    const int timeoutMs = static_cast<int>((std::max)(expectedMs * 5.0, 100.0));
    const int pollMs = expectedMs / 5.0 >= 10.0 ? 10 : 1;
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
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(pollMs));
    }

    // 与Electron封装一致，超时后恢复积分时间和缓存配置并清缓存。
    setIntegrationTime(integrationTimeMs_);
    setFrameBufferNumber(frameBufferNumber_);
    clearFrameBuffer();
    return TERRA_ERR_TIMEOUT;
}

void GODPSpectrometer::applyBadPixelCorrection(std::vector<double> &spectrum) const
{
    if (spectrum.size() < 2)
    {
        return;
    }
    for (size_t i = 0; i < badPixels_.size(); ++i)
    {
        const int pixel = badPixels_[i];
        if (pixel < 0 || pixel >= static_cast<int>(spectrum.size()))
        {
            continue;
        }
        if (pixel == 0)
        {
            spectrum[0] = spectrum[1];
        }
        else if (pixel == static_cast<int>(spectrum.size()) - 1)
        {
            spectrum[static_cast<size_t>(pixel)] = spectrum[static_cast<size_t>(pixel - 1)];
        }
        else
        {
            spectrum[static_cast<size_t>(pixel)] = (spectrum[static_cast<size_t>(pixel - 1)] + spectrum[static_cast<size_t>(pixel + 1)]) / 2.0;
        }
    }
}

terra_status_t GODPSpectrometer::startSpectrumStreaming(const SpectrumCallback &cb)
{
    GODP_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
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

terra_status_t GODPSpectrometer::stopSpectrumStreaming()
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

terra_status_t GODPSpectrometer::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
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

terra_status_t GODPSpectrometer::acquireStreamingSpectrum()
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
        logging::warn("GODPSpectrometer", "Streaming batch exceeds temporary memory limit");
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<std::vector<double>> spectra;
    const terra_status_t status = acquireStreamingSpectra(spectra);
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
                        logging::warn("GODPSpectrometer", "Streaming queue full; dropped=" + std::to_string(droppedCallbackFrames_));
                    }
                }
                callbackEvents_.push_back(std::move(spectra[index]));
            }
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

terra_status_t GODPSpectrometer::acquireStreamingSpectra(std::vector<std::vector<double>> &spectra)
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    const terra_status_t readyStatus = waitForFrameBufferReady();
    if (readyStatus != TERRA_OK)
    {
        return readyStatus;
    }

    const int frameCount = (std::max)(1, frameBufferNumber_);
    const terra_status_t readStatus = readSpectrumFrames(frameCount, spectra);
    const terra_status_t clearStatus = clearFrameBuffer();
    if (readStatus != TERRA_OK)
    {
        return readStatus;
    }
    if (clearStatus != TERRA_OK)
    {
        return clearStatus;
    }

    for (std::vector<std::vector<double>>::iterator it = spectra.begin(); it != spectra.end(); ++it)
    {
        applyBadPixelCorrection(*it);
        removeNoise(*it);
    }
    return TERRA_OK;
}

void GODPSpectrometer::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&GODPSpectrometer::callbackLoop, this);
}

void GODPSpectrometer::stopCallbackDispatcher()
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

void GODPSpectrometer::callbackLoop()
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
            const GODPSpectrometer *previousCallbackDevice = callbackDevice;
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
terra_status_t GODPSpectrometer::setActiveWavelengthCalicoeff(int groupId)
{
    GODP_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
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

terra_status_t GODPSpectrometer::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t GODPSpectrometer::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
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

terra_status_t GODPSpectrometer::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t GODPSpectrometer::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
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

terra_status_t GODPSpectrometer::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return getNonlinearCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    applyNonlinearCoefficients("GODPSpectrometer", status, values, coeffs);
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return setNonlinearCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return getRamanShiftCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
{
    GODP_DISPATCH_TO_DEVICE([this, &coeffs]() { return setRamanShiftCalibrationCoefficient(coeffs); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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


terra_status_t GODPSpectrometer::getStrayLightPoints(std::vector<int> &points)
{
    GODP_DISPATCH_TO_DEVICE([this, &points]() { return getStrayLightPoints(points); });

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

terra_status_t GODPSpectrometer::setStrayLightPoints(const std::vector<int> &points)
{
    GODP_DISPATCH_TO_DEVICE([this, &points]() { return setStrayLightPoints(points); });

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

terra_status_t GODPSpectrometer::getBadPixels(std::vector<int> &pixels)
{
    GODP_DISPATCH_TO_DEVICE([this, &pixels]() { return getBadPixels(pixels); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    const auto end = std::find(resp.begin(), resp.end(), 0);
    std::string badRaw(resp.begin(), end);

    pixels.clear();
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
                pixels.clear();
                return TERRA_ERR_INVALID_RESPONSE;
            }
        }
    }
    badPixels_ = pixels;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::setBadPixels(const std::vector<int> &pixels)
{
    GODP_DISPATCH_TO_DEVICE([this, &pixels]() { return setBadPixels(pixels); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    const auto status = transport_->write(req);
    if (status == TERRA_OK)
    {
        badPixels_ = pixels;
    }
    return status;
}

terra_status_t GODPSpectrometer::getExcitedWaveLength(std::string &excitedWaveLength)
{
    GODP_DISPATCH_TO_DEVICE([this, &excitedWaveLength]() { return getExcitedWaveLength(excitedWaveLength); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getRamanShiftGap(int &gap)
{
    GODP_DISPATCH_TO_DEVICE([this, &gap]() { return getRamanShiftGap(gap); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setRamanShiftGap(int gap)
{
    GODP_DISPATCH_TO_DEVICE([this, gap]() { return setRamanShiftGap(gap); });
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

terra_status_t GODPSpectrometer::setExcitedWaveLength(const std::string &excitedWaveLength)
{
    GODP_DISPATCH_TO_DEVICE([this, &excitedWaveLength]() { return setExcitedWaveLength(excitedWaveLength); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    const auto status = transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
    if (status == TERRA_OK)
    {
        wavenumbers_.clear();
    }
    return status;
}

terra_status_t GODPSpectrometer::getIntegrationRatio(double &ratio) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ratio = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getMinReadDataTime(double &ms) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ms = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getMaxIntensity(double &intensity) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    intensity = profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getPixelCount(int &pixelCountOut) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    pixelCountOut = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getSlit(std::string &slit)
{
    GODP_DISPATCH_TO_DEVICE([this, &slit]() { return getSlit(slit); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setSlit(const std::string &slit)
{
    GODP_DISPATCH_TO_DEVICE([this, &slit]() { return setSlit(slit); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::isSupportMotherboardControl(bool &isSupport)
{
    GODP_DISPATCH_TO_DEVICE([this, &isSupport]() { return isSupportMotherboardControl(isSupport); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setSupportMotherboardControl(bool isSupport)
{
    GODP_DISPATCH_TO_DEVICE([this, isSupport]() { return setSupportMotherboardControl(isSupport); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_supports_motherboard_control;
    req.push_back(0xA0);
    req.push_back(isSupport ? 0x11 : 0x00);
    return transport_->write(req);
}

terra_status_t GODPSpectrometer::setTriggerDelayEnable(bool enable)
{
    GODP_DISPATCH_TO_DEVICE([this, enable]() { return setTriggerDelayEnable(enable); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = enable ? SpectrometerCmd::cmd_set_trigger_delay_on : SpectrometerCmd::cmd_set_trigger_delay_off;
    return transport_->write(req);
}

terra_status_t GODPSpectrometer::setTriggerDelayTime(double delayTime)
{
    GODP_DISPATCH_TO_DEVICE([this, delayTime]() { return setTriggerDelayTime(delayTime); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
    req = SpectrometerCmd::cmd_wrapper(req, 18);
    return transport_->write(req);
}

terra_status_t GODPSpectrometer::getTriggerDelayTime(double &delayTime)
{
    GODP_DISPATCH_TO_DEVICE([this, &delayTime]() { return getTriggerDelayTime(delayTime); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
terra_status_t GODPSpectrometer::setLampEnable(bool enable)
{
    GODP_DISPATCH_TO_DEVICE([this, enable]() { return setLampEnable(enable); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off;
    return transport_->write(req);
}

terra_status_t GODPSpectrometer::setLampDelayTime(double delayTime)
{
    GODP_DISPATCH_TO_DEVICE([this, delayTime]() { return setLampDelayTime(delayTime); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getLampDelayTime(double &delayTime)
{
    GODP_DISPATCH_TO_DEVICE([this, &delayTime]() { return getLampDelayTime(delayTime); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setLampInterval(double interval)
{
    GODP_DISPATCH_TO_DEVICE([this, interval]() { return setLampInterval(interval); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getLampInterval(double &interval)
{
    GODP_DISPATCH_TO_DEVICE([this, &interval]() { return getLampInterval(interval); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setLampWidth(double width)
{
    GODP_DISPATCH_TO_DEVICE([this, width]() { return setLampWidth(width); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getLampWidth(double &width)
{
    GODP_DISPATCH_TO_DEVICE([this, &width]() { return getLampWidth(width); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
terra_status_t GODPSpectrometer::setCcdTecEnable(const bool &isOn)
{
    GODP_DISPATCH_TO_DEVICE([this, isOn]() { return setCcdTecEnable(isOn); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = isOn ? SpectrometerCmd::cmd_set_spectrometer_ccd_tec_on : SpectrometerCmd::cmd_set_spectrometer_ccd_tec_off;
    const auto status = transport_->write(req);
    if (status == TERRA_OK && isOn)
    {
        //std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return status;
}

terra_status_t GODPSpectrometer::setCcdTecTemperature(const int &temperature)
{
    GODP_DISPATCH_TO_DEVICE([this, temperature]() { return setCcdTecTemperature(temperature); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getCcdTecState(std::vector<uint8_t> &state)
{
    GODP_DISPATCH_TO_DEVICE([this, &state]() { return getCcdTecState(state); });
    return readCcdTecStateFromDevice(state);
}

terra_status_t GODPSpectrometer::readCcdTecStateFromDevice(std::vector<uint8_t> &state)
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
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
    state = resp;
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::getCcdTecTemperature(float &temperature)
{
    GODP_DISPATCH_TO_DEVICE([this, &temperature]() { return getCcdTecTemperature(temperature); });
    std::vector<uint8_t> state;
    const terra_status_t status = getCcdTecState(state);
    if (status != TERRA_OK)
    {
        return status;
    }
    return decodeCcdTecTemperature(state, temperature);
}

terra_status_t GODPSpectrometer::getCCDModel(std::string &model) const
{
    GODP_DISPATCH_TO_DEVICE([this, &model]() { return getCCDModel(model); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setCCDModel(const std::string &model) const
{
    GODP_DISPATCH_TO_DEVICE([this, &model]() { return setCCDModel(model); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::setCCDFrequency(const std::string &frequency) const
{
    GODP_DISPATCH_TO_DEVICE([this, &frequency]() { return setCCDFrequency(frequency); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::getCCDFrequency(std::string &frequency) const
{
    GODP_DISPATCH_TO_DEVICE([this, &frequency]() { return getCCDFrequency(frequency); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
        logging::warn("GODPSpectrometer", "Invalid CCD frequency response: " + frequency);
    }
    return TERRA_OK;
}

terra_status_t GODPSpectrometer::setCCDAdcBits(const int &adcBits) const
{
    GODP_DISPATCH_TO_DEVICE([this, &adcBits]() { return setCCDAdcBits(adcBits); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_ccd_adc_bits;
    req.push_back(static_cast<uint8_t>(adcBits));
    return transport_->write(req);
}

terra_status_t GODPSpectrometer::getCCDAdcBits(int &adcBits) const
{
    GODP_DISPATCH_TO_DEVICE([this, &adcBits]() { return getCCDAdcBits(adcBits); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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
terra_status_t GODPSpectrometer::universalWrite(const std::vector<uint8_t> &data)
{
    GODP_DISPATCH_TO_DEVICE([this, &data]() { return universalWrite(data); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

terra_status_t GODPSpectrometer::universalRead(std::vector<uint8_t> &buf)
{
    GODP_DISPATCH_TO_DEVICE([this, &buf]() { return universalRead(buf); });
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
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

bool GODPSpectrometer::isFirmwareSupportsControl()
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

#undef GODP_DISPATCH_TO_DEVICE
