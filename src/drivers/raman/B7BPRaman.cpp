#include "../../utils/StrayLightPoints.h"
#include "B7BPRaman.h"
#include "../spectrometer/usb/UsbMotherboardPowerInitializer.h"
#include "../../utils/AlgorithmHelper.h"
#include "../../utils/Logger.h"
#include "../../utils/utils.h"
#include "../cmd/cmd_spectrometer.h"
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "../cmd/cmd_usb_laser.h"
#include "../cmd/cmd_usb_raman.h"
#include <array>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <locale>
#include <thread>

namespace terra::driver
{
namespace
{
thread_local const B7BPRaman *callbackDevice = nullptr; // 当前线程正在执行的设备回调。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待分发回调的最大帧数。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志最短间隔。
}

namespace
{
/** 将16位整数按协议编码为大端字节序。 */
std::vector<uint8_t> appendUint16(const std::vector<uint8_t> &command, int value)
{
    std::vector<uint8_t> result = command;
    result.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    result.push_back(static_cast<uint8_t>(value & 0xFF));
    return result;
}

/** 将32位tick按协议编码为大端字节序。 */
std::vector<uint8_t> appendUint32(const std::vector<uint8_t> &command, uint32_t value)
{
    std::vector<uint8_t> result = command;
    result.push_back(static_cast<uint8_t>((value >> 24) & 0xFF));
    result.push_back(static_cast<uint8_t>((value >> 16) & 0xFF));
    result.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    result.push_back(static_cast<uint8_t>(value & 0xFF));
    return result;
}

/** 从协议响应的第2至第5字节读取48MHz时间tick。 */
terra_status_t parseTimedResponse(const std::vector<uint8_t> &response, double &milliseconds)
{
    if (response.size() < 6)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16) |
                           (static_cast<uint32_t>(response[4]) << 8) | static_cast<uint32_t>(response[5]);
    milliseconds = static_cast<double>(ticks) / 48.0;
    return TERRA_OK;
}

/** 解析固件版本中的次版本号，用于选择功率校正系数响应格式。 */
int firmwareVersionNumber(const std::string &version)
{
    const size_t separator = version.find('-');
    if (separator == std::string::npos)
    {
        return 0;
    }

    std::string firmware = version.substr(separator + 1);
    firmware.erase(std::remove(firmware.begin(), firmware.end(), '.'), firmware.end());
    char *end = nullptr;
    const long parsed = std::strtol(firmware.c_str(), &end, 10);
    return end != firmware.c_str() && *end == '\0' && parsed >= 0 && parsed <= 65535 ? static_cast<int>(parsed) : 0;
}

/** 根据四个功率校正点拟合三次多项式并计算指定功率对应的驱动等级。 */
int calculateCalibratedPowerLevel(int power, int maxLaserPower, const std::vector<int> &coefficients)
{
    if (coefficients.size() != 4)
    {
        return 0;
    }

    const double x[4] = {maxLaserPower <= 100 ? 20.0 : 5.0, maxLaserPower <= 100 ? 40.0 : 100.0,
                         maxLaserPower <= 100 ? 70.0 : 300.0, maxLaserPower <= 100 ? 100.0 : 500.0};
    double augmented[4][5]{};
    for (int row = 0; row < 4; ++row)
    {
        for (int column = 0; column < 4; ++column)
        {
            for (int sample = 0; sample < 4; ++sample)
            {
                augmented[row][column] += std::pow(x[sample], row + column);
            }
        }
        for (int sample = 0; sample < 4; ++sample)
        {
            augmented[row][4] += static_cast<double>(coefficients[static_cast<size_t>(sample)]) *
                                 std::pow(x[sample], row);
        }
    }

    for (int column = 0; column < 4; ++column)
    {
        int pivot = column;
        for (int row = column + 1; row < 4; ++row)
        {
            if (std::fabs(augmented[row][column]) > std::fabs(augmented[pivot][column]))
            {
                pivot = row;
            }
        }
        if (std::fabs(augmented[pivot][column]) < 1e-9)
        {
            return 0;
        }
        if (pivot != column)
        {
            for (int item = column; item < 5; ++item)
            {
                std::swap(augmented[column][item], augmented[pivot][item]);
            }
        }

        const double divisor = augmented[column][column];
        for (int item = column; item < 5; ++item)
        {
            augmented[column][item] /= divisor;
        }
        for (int row = 0; row < 4; ++row)
        {
            if (row == column)
            {
                continue;
            }
            const double factor = augmented[row][column];
            for (int item = column; item < 5; ++item)
            {
                augmented[row][item] -= factor * augmented[column][item];
            }
        }
    }

    double level = 0.0;
    double exponent = 1.0;
    for (int row = 0; row < 4; ++row)
    {
        level += augmented[row][4] * exponent;
        exponent *= static_cast<double>(power);
    }
    return (std::max)(0, static_cast<int>(std::lround(level)));
}

/** 将固件版本主板段转换为整数版本号，用于选择激光功率协议。 */
int mainboardVersion(const std::string &firmwareVersion)
{
    if (firmwareVersion.find("PCB") != std::string::npos || firmwareVersion.empty())
    {
        return 0;
    }

    const size_t separator = firmwareVersion.find('-');
    std::string version = firmwareVersion.substr(0, separator);
    version.erase(std::remove(version.begin(), version.end(), '.'), version.end());
    char *end = nullptr;
    const long parsed = std::strtol(version.c_str(), &end, 10);
    return end != version.c_str() && *end == '\0' && parsed >= 0 && parsed <= 65535 ? static_cast<int>(parsed) : 0;
}
}
} // namespace terra::driver
//
// Created by DELL on 2026/6/1.
//

namespace terra::driver
{
#define B7BP_DISPATCH_TO_DEVICE(...)                                                                                      \
    if (closing_)                                                                                                          \
    {                                                                                                                      \
        return TERRA_ERR_DEVICE_CLOSED;                                                                                    \
    }                                                                                                                      \
    if (!commandExecutor_.isWorkerThread())                                                                                \
    {                                                                                                                      \
        return commandExecutor_.execute(__VA_ARGS__);                                                                      \
    }

B7BPRaman::B7BPRaman(const std::shared_ptr<core::ModelProfile> &modelProfile,
                                   const std::shared_ptr<transport::IUsbTransport> &transport)
    : profile_(modelProfile), transport_(transport)
{
}

B7BPRaman::~B7BPRaman()
{
    B7BPRaman::close();
}

terra_status_t B7BPRaman::executeDeviceCommand(const std::function<terra_status_t()> &command) const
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

terra_status_t B7BPRaman::writeUsbCommand(const std::vector<uint8_t> &command) const
{
    return executeDeviceCommand([this, command]() {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        return transport_->write(command);
    });
}

terra_status_t B7BPRaman::transferUsbCommand(const std::vector<uint8_t> &command, std::vector<uint8_t> &response,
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

terra_status_t B7BPRaman::readUsbControl(uint8_t request, std::vector<uint8_t> &response) const
{
    return executeDeviceCommand([this, request, &response]() {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        return transport_->controlTransfer(request, response);
    });
}





terra_status_t B7BPRaman::open()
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
    laserPowerCoefficients_.clear();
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

terra_status_t B7BPRaman::initMotherboardPower()
{
    return UsbMotherboardPowerInitializer::initialize(transport_);
}

terra_status_t B7BPRaman::initializeDevice()
{
    std::string serialNumber;
    terra_status_t status = getSerialNumber(serialNumber);
    if (status != TERRA_OK)
    {
        return status;
    }

    std::string firmwareVersion;
    status = getFirmwareVersion(firmwareVersion);
    if (status != TERRA_OK)
    {
        logging::warn("B7BPRaman", "getFirmwareVersion failed during initialization, status=" + std::to_string(status));
    }

    bool motherboardControlSupported = false;
    status = isSupportMotherboardControl(motherboardControlSupported);
    if (status == TERRA_OK && motherboardControlSupported)
    {
        status = initMotherboardPower();
        if (status != TERRA_OK)
        {
            logging::warn("B7BPRaman", "initMotherboardPower failed during initialization, status=" + std::to_string(status));
        }
    }
    else if (status != TERRA_OK && status != TERRA_ERR_NOT_SUPPORTED)
    {
        logging::warn("B7BPRaman", "isSupportMotherboardControl failed during initialization, status=" + std::to_string(status));
    }

    status = getSpectrumInversion(spectrumInverted_);
    if (status != TERRA_OK)
    {
        logging::warn("B7BPRaman", "getSpectrumInversion failed during initialization, status=" + std::to_string(status));
    }

    std::vector<double> coefficients;
    status = getWavelengthCalibrationCoefficient(coefficients);
    if (status != TERRA_OK)
    {
        logging::warn("B7BPRaman", "getWavelengthCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    status = getNonlinearCalibrationCoefficient(coefficients);
    if (status != TERRA_OK)
    {
        logging::warn("B7BPRaman", "getNonlinearCalibrationCoefficient failed during initialization, status=" + std::to_string(status));
    }

    std::vector<int> badPixels;
    status = getBadPixels(badPixels);
    if (status != TERRA_OK)
    {
        logging::warn("B7BPRaman", "getBadPixels failed during initialization, status=" + std::to_string(status));
    }

    std::string frequency;
    status = getCCDFrequency(frequency);
    if (status != TERRA_OK)
    {
        logging::warn("B7BPRaman", "getCCDFrequency failed during initialization, status=" + std::to_string(status));
    }

    return TERRA_OK;
}

terra_status_t B7BPRaman::close()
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

    // 关闭USB连接前先停止激光发射，避免对象销毁或关闭设备时激光保持开启。
    // 当前已经处于设备工作线程；直接写入以避免关闭标志拒绝关激光命令。
    const terra_status_t laserStatus = transport_->write(USBLaserCmd::cmd_set_laser_all_off);
    {
        std::lock_guard<std::mutex> lock(cbMutex_);
        streamRunning_ = false;
    }
    const terra_status_t closeStatus = transport_->close();
    opened_ = false;
    return laserStatus != TERRA_OK ? laserStatus : closeStatus;
}

bool B7BPRaman::isOpen() const
{
    return opened_;
}

terra_status_t B7BPRaman::getSerialNumber(std::string &sn)
{
    B7BP_DISPATCH_TO_DEVICE([this, &sn]() { return getSerialNumber(sn); });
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

terra_status_t B7BPRaman::setSerialNumber(const std::string &sn)
{
    B7BP_DISPATCH_TO_DEVICE([this, &sn]() { return setSerialNumber(sn); });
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

terra_status_t B7BPRaman::setFirmwareVersion(const std::string &ver)
{
    B7BP_DISPATCH_TO_DEVICE([this, &ver]() { return setFirmwareVersion(ver); });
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

terra_status_t B7BPRaman::getFirmwareVersion(std::string &ver)
{
    B7BP_DISPATCH_TO_DEVICE([this, &ver]() { return getFirmwareVersion(ver); });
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

terra_status_t B7BPRaman::getFpgaVersion(std::string &ver)
{
    B7BP_DISPATCH_TO_DEVICE([this, &ver]() { return getFpgaVersion(ver); });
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

terra_status_t B7BPRaman::setIntegrationTime(double ms)
{
    B7BP_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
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
        integrationTimeMs_ = integrationTime;
        hasIntegrationTimeMs_ = true;
    }
    return status;
}

terra_status_t B7BPRaman::getIntegrationTime(double &outIntegrationTime)
{
    B7BP_DISPATCH_TO_DEVICE([this, &outIntegrationTime]() { return getIntegrationTime(outIntegrationTime); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    // 检查 profile
    if (!profile_ || profile_->integrationRatio <= 0)
    {
        logging::error("B7BPRaman", "Invalid profile or integrationRatio");
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> resp(10);
    auto st = transport_->controlTransfer(SpectrometerCmd::cmd_get_integration_time[0], resp);
    if (st != TERRA_OK)
    {
        logging::error("B7BPRaman", "controlTransfer failed");
        return st;
    }

    // D3 响应的前四字节为大端积分时间计数，与 C# 设备实现一致。
    if (resp.size() < 4)
    {
        logging::error("B7BPRaman", "Response too short");
        return TERRA_ERR_INVALID_RESPONSE;
    }
    std::vector<uint8_t> targetIntegrationTime(resp.begin(), resp.begin() + 4);
    uint32_t it = Terra::vectorToInt(targetIntegrationTime);
    outIntegrationTime = (static_cast<double>(it)) / profile_->integrationRatio;
    integrationTimeMs_ = outIntegrationTime;
    hasIntegrationTimeMs_ = true;
    return TERRA_OK;
}

terra_status_t B7BPRaman::getMinMaxIntegrationTime(double &min, double &max) const
{
    min = profile_->minIntegrationTimeMs;
    max = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t B7BPRaman::setAverageTimes(int times)
{
    B7BP_DISPATCH_TO_DEVICE([this, times]() { return setAverageTimes(times); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    averageTimes = times;
    return TERRA_OK;
}

terra_status_t B7BPRaman::setTriggerMode(int mode)
{
    B7BP_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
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

terra_status_t B7BPRaman::getWavelengths(std::vector<double> &wavelengths)
{
    B7BP_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::vector<double> coeffs;
    terra_status_t status = getWavelengthCalicoeffByGroup(activeWavelengthGroup_, coeffs);
    if (status != TERRA_OK)
    {
        return status;
    }
    int pixelCount = 0;
    status = getPixelCount(pixelCount);
    if (status != TERRA_OK || pixelCount <= 0)
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    wavelengths.resize(static_cast<size_t>(pixelCount));
    for (int pixel = 0; pixel < pixelCount; ++pixel)
    {
        wavelengths[static_cast<size_t>(pixel)] = std::round(utils::AlgorithmHelper::getWavelengthFromCoeffs(pixel, coeffs) * 10000.0) / 10000.0;
    }
    return TERRA_OK;
}

terra_status_t B7BPRaman::getWavenumbers(std::vector<double> &wavenumbers)
{
    B7BP_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::vector<double> wavelengths;
    terra_status_t status = getWavelengths(wavelengths);
    if (status != TERRA_OK)
    {
        return status;
    }
    wavenumbers.resize(wavelengths.size());
    std::vector<double> ramanCoefficients;
    status = getRamanShiftCalibrationCoefficient(ramanCoefficients);
    const size_t zeroCoefficientCount = static_cast<size_t>(std::count_if(
        ramanCoefficients.begin(), ramanCoefficients.end(), [](double coefficient) { return coefficient == 0.0; }));
    const bool hasRamanCoefficients = status == TERRA_OK && !ramanCoefficients.empty() &&
                                      zeroCoefficientCount <= 1 &&
                                      std::any_of(ramanCoefficients.begin(), ramanCoefficients.end(),
                                                  [](double coefficient) { return coefficient != 0.0; });
    if (hasRamanCoefficients)
    {
        for (size_t index = 0; index < wavenumbers.size(); ++index)
        {
            wavenumbers[index] = std::round(utils::AlgorithmHelper::getWavelengthFromCoeffs(
                                                  static_cast<double>(index), ramanCoefficients) * 100.0) /
                                 100.0;
        }
        return TERRA_OK;
    }

    int excitation = 0;
    status = IDevice::getExcitedWaveLength(excitation);
    if (status != TERRA_OK || excitation <= 0)
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    for (size_t index = 0; index < wavelengths.size(); ++index)
    {
        if (wavelengths[index] <= 0.0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        wavenumbers[index] = std::round((1.0e7 / static_cast<double>(excitation) - 1.0e7 / wavelengths[index]) * 100.0) / 100.0;
    }
    return TERRA_OK;
}

terra_status_t B7BPRaman::getSpectrum(std::vector<double> &spectrum)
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

terra_status_t B7BPRaman::setMotherboardPower(bool enabled)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return transport_->write(enabled ? SpectrometerCmd::cmd_set_motherboard_power_on : SpectrometerCmd::cmd_set_motherboard_power_off);
}

terra_status_t B7BPRaman::getMotherboardPowerState(bool &enabled)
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
    std::cerr<< '\n' << "D1 response[0]: 0x"
           << std::hex << std::uppercase
           << std::setw(2) << std::setfill('0')
           << static_cast<int>(response[4])
           << std::dec << '\n';
    return TERRA_OK;
}

terra_status_t B7BPRaman::getNonlinearCalibrationOrder(int &order)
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

terra_status_t B7BPRaman::setNonlinearCalibrationOrder(int order)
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

terra_status_t B7BPRaman::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
{
    B7BP_DISPATCH_TO_DEVICE([this, &coeffs]() { return getLaserPowerCalibrationCoefficient(coeffs); });
    coeffs.clear();
    if (!laserPowerCoefficients_.empty())
    {
        coeffs = laserPowerCoefficients_;
        return TERRA_OK;
    }

    std::vector<uint8_t> response;
    const terra_status_t status = transferUsbCommand(SpectrometerCmd::cmd_get_laser_power_calibration_coefficient,
                                                                      response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    std::string data(response.begin(), response.begin() + 16);
    const size_t terminator = data.find('\0');
    if (terminator != std::string::npos)
    {
        data.resize(terminator);
    }

    const bool useFourDigitCoefficients = mainboardVersion(firmwareVersion) >= 251 &&
                                          firmwareVersionNumber(firmwareVersion) >= 156;
    const bool hasLegacyPrefix = !useFourDigitCoefficients && data.compare(0, 2, "A0") == 0;
    const size_t firstOffset = hasLegacyPrefix ? 2 : 0;
    const size_t fieldWidth = hasLegacyPrefix ? 2 : 4;
    if (data.size() < firstOffset + fieldWidth * 4)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    std::vector<int> parsedCoefficients;
    for (size_t index = 0; index < 4; ++index)
    {
        const std::string field = data.substr(firstOffset + index * fieldWidth, fieldWidth);
        char *end = nullptr;
        const long value = std::strtol(field.c_str(), &end, 10);
        if (end == field.c_str() || *end != '\0' || value < 0 || value > 65535)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        parsedCoefficients.push_back(static_cast<int>(value));
    }

    laserPowerCoefficients_ = parsedCoefficients;
    coeffs = laserPowerCoefficients_;
    return TERRA_OK;
}

terra_status_t B7BPRaman::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
{
    B7BP_DISPATCH_TO_DEVICE([this, &coeffs]() { return setLaserPowerCalibrationCoefficient(coeffs); });
    if (coeffs.size() != 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::ostringstream payload;
    for (size_t index = 0; index < coeffs.size(); ++index)
    {
        if (coeffs[index] < 0 || coeffs[index] > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        payload.width(4);
        payload.fill('0');
        payload << coeffs[index];
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_laser_power_calibration_coefficient;
    const std::string value = payload.str();
    command.insert(command.end(), value.begin(), value.end());
    const terra_status_t status = writeUsbCommand(SpectrometerCmd::cmd_wrapper(command, 18));
    if (status == TERRA_OK)
    {
        laserPowerCoefficients_.clear();
    }
    return status;
}

terra_status_t B7BPRaman::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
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

terra_status_t B7BPRaman::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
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

// 清理单帧设备缓存时，用当前积分时间重新配置设备。
terra_status_t B7BPRaman::clearFrameBuffer()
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
terra_status_t B7BPRaman::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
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

terra_status_t B7BPRaman::getSpectrumInversion(bool &inverted)
{
    std::vector<uint8_t> response;
    const terra_status_t status = transferUsbCommand(SpectrometerCmd::cmd_get_spectrum_inversion_status, response,
                                                                      RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 2)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    // Raman.cs仅以第二字节判断状态，B7BP固件首字节不固定为0xA0。
    inverted = response[1] == 0x11;
    return TERRA_OK;
}

terra_status_t B7BPRaman::setSpectrumInversion(bool inverted)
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

terra_status_t B7BPRaman::isSpectrumReady(bool &ready)
{
    B7BP_DISPATCH_TO_DEVICE([this, &ready]() { return isSpectrumReady(ready); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    std::vector<uint8_t> response(1, 0);
    const terra_status_t status = transport_->controlTransfer(SpectrometerCmd::cmd_check_spectrum_status[0], response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    ready = response[0] == 0x11;
    /*std::cerr << "response[0]: 0x"
           << std::hex << std::uppercase
           << std::setw(2) << std::setfill('0')
           << static_cast<int>(response[0])
           << std::dec << '\n';*/
    return TERRA_OK;
}

terra_status_t B7BPRaman::waitForSpectrumReady()
{
    //如果没有初始化积分时间，则读取
    if (!hasIntegrationTimeMs_)
    {
        double integrationTimeMs = 0.0;
        const terra_status_t integrationStatus = getIntegrationTime(integrationTimeMs);
        //读取失败默认10ms
        if (integrationStatus != TERRA_OK)
        {
            integrationTimeMs_ = 10;
        }
    }

    const double timeoutMs = 3.0 * std::max(200.0, integrationTimeMs_);
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                               std::chrono::duration<double, std::milli>(timeoutMs));
    for (;;)
    {
        if (closing_ || stopRequested_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        bool ready = false;
        const terra_status_t readyStatus = isSpectrumReady(ready);
        if (readyStatus != TERRA_OK && readyStatus != TERRA_ERR_INVALID_RESPONSE)
        {
            return readyStatus;
        }
        if (readyStatus == TERRA_OK && ready)
        {
            return TERRA_OK;
        }
        if (triggerMode_ == 0 && std::chrono::steady_clock::now() >= deadline)
        {
            return TERRA_ERR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

terra_status_t B7BPRaman::readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra)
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
    logging::spectrumReadDebug("B7BPRaman", profile_->serialNumber, 0, frameCount);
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

terra_status_t B7BPRaman::startSpectrumStreaming(const SpectrumCallback &cb)
{
    B7BP_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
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

terra_status_t B7BPRaman::stopSpectrumStreaming()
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

terra_status_t B7BPRaman::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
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

terra_status_t B7BPRaman::acquireStreamingSpectrum()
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
                    logging::warn("B7BPRaman", "Streaming queue full; dropped=" + std::to_string(droppedCallbackFrames_));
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

void B7BPRaman::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(cbMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&B7BPRaman::callbackLoop, this);
}

void B7BPRaman::stopCallbackDispatcher()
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

void B7BPRaman::callbackLoop()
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
            const B7BPRaman *previousCallbackDevice = callbackDevice;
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
terra_status_t B7BPRaman::setActiveWavelengthCalicoeff(int groupId)
{
    B7BP_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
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

terra_status_t B7BPRaman::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t B7BPRaman::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    B7BP_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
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

terra_status_t B7BPRaman::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t B7BPRaman::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    B7BP_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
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

terra_status_t B7BPRaman::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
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
    applyNonlinearCoefficients("B7BPRaman", status, values, coeffs);
    return TERRA_OK;
}

terra_status_t B7BPRaman::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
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

terra_status_t B7BPRaman::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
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

terra_status_t B7BPRaman::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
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


terra_status_t B7BPRaman::getStrayLightPoints(std::vector<int> &points)
{

    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> request(18, 0);
    request[0] = 0x05;
    request[1] = 0x31;
    std::vector<uint8_t> raw;
    const terra_status_t status = transferUsbCommand(request, raw, 16);
    const std::string response(raw.begin(), raw.end());
    return status == TERRA_OK ? utils::decodeStrayLightPoints(response, points) : status;
}

terra_status_t B7BPRaman::setStrayLightPoints(const std::vector<int> &points)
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
    return writeUsbCommand(request);
}

terra_status_t B7BPRaman::getBadPixels(std::vector<int> &pixels)
{
    std::vector<uint8_t> response;
    const terra_status_t status = transferUsbCommand(SpectrometerCmd::cmd_get_bad_pixel, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    std::string digits;
    for (size_t index = 0; index < response.size(); ++index)
    {
        if (response[index] >= '0' && response[index] <= '9')
        {
            digits.push_back(static_cast<char>(response[index]));
        }
    }
    pixels.clear();
    for (size_t index = 0; index + 3 < digits.size(); index += 4)
    {
        const int pixel = std::atoi(digits.substr(index, 4).c_str());
        // 0000是未使用的协议槽位，不应作为坏像素返回。
        if (pixel != 0)
        {
            pixels.push_back(pixel);
        }
    }
    // Raman.cs对空坏像素表返回含一个0的数组，保持与C# SDK一致。
    if (pixels.empty())
    {
        pixels.push_back(0);
    }
    return TERRA_OK;
}

terra_status_t B7BPRaman::setBadPixels(const std::vector<int> &pixels)
{
    if (pixels.size() > 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    // 协议固定使用四个四位ASCII槽位，0000表示未设置的坏像素。
    std::string payload;
    for (int pixel : pixels)
    {
        if (pixel < 0 || pixel > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const std::string text = std::to_string(pixel);
        payload += std::string(4 - text.size(), '0') + text;
    }
    while (payload.size() < 16)
    {
        payload += "0000";
    }

    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_bad_pixel;
    command.insert(command.end(), payload.begin(), payload.end());
    return writeUsbCommand(command);
}

terra_status_t B7BPRaman::getExcitedWaveLength(std::string &excitedWaveLength)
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

terra_status_t B7BPRaman::setExcitedWaveLength(const std::string &excitedWaveLength)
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
    return transport_->write(SpectrometerCmd::cmd_wrapper(req, 18));
}

terra_status_t B7BPRaman::getIntegrationRatio(double &ratio) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ratio = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t B7BPRaman::getMinReadDataTime(double &ms) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ms = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t B7BPRaman::getMaxIntensity(double &intensity) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    intensity = profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t B7BPRaman::getPixelCount(int &pixelCountOut) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    pixelCountOut = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t B7BPRaman::getSlit(std::string &slit)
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

terra_status_t B7BPRaman::setSlit(const std::string &slit)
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

terra_status_t B7BPRaman::isSupportMotherboardControl(bool &isSupport)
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
    std::cerr<< '\n' << "isSupportMotherboardControl resp[0]: 0x"
               << std::hex << std::uppercase
               << std::setw(2) << std::setfill('0')
               << static_cast<int>(resp[1])
               << std::dec << '\n';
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

terra_status_t B7BPRaman::setSupportMotherboardControl(bool isSupport)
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

terra_status_t B7BPRaman::setTriggerDelayEnable(bool enable)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = enable ? SpectrometerCmd::cmd_set_trigger_delay_on : SpectrometerCmd::cmd_set_trigger_delay_off;
    return transport_->write(req);
}

terra_status_t B7BPRaman::setTriggerDelayTime(double delayTime)
{
    return setTimedCommand(SpectrometerCmd::cmd_set_trigger_delay_time, delayTime);
}

terra_status_t B7BPRaman::getTriggerDelayTime(double &delayTime)
{
    return getTimedCommand(SpectrometerCmd::cmd_get_trigger_delay_time, delayTime);
}

// ---- lamp control ----
terra_status_t B7BPRaman::setLampEnable(bool enable)
{
    return writeUsbCommand(enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off);
}

terra_status_t B7BPRaman::setLampDelayTime(double delayTime)
{
    return setTimedCommand(SpectrometerCmd::cmd_set_lamp_delay_time, delayTime);
}

terra_status_t B7BPRaman::getLampDelayTime(double &delayTime)
{
    return getTimedCommand(SpectrometerCmd::cmd_get_lamp_delay_time, delayTime);
}

terra_status_t B7BPRaman::setLampInterval(double interval)
{
    return setTimedCommand(SpectrometerCmd::cmd_set_lamp_delay_interval, interval);
}

terra_status_t B7BPRaman::getLampInterval(double &interval)
{
    return getTimedCommand(SpectrometerCmd::cmd_get_lamp_delay_interval, interval);
}

terra_status_t B7BPRaman::setLampWidth(double width)
{
    return setTimedCommand(SpectrometerCmd::cmd_set_lamp_delay_width, width);
}

terra_status_t B7BPRaman::getLampWidth(double &width)
{
    return getTimedCommand(SpectrometerCmd::cmd_get_lamp_delay_width, width);
}

// ---- CCD/TEC ----
terra_status_t B7BPRaman::setCcdTecEnable(const bool &isOn)
{
    return writeUsbCommand(isOn ? SpectrometerCmd::cmd_set_spectrometer_ccd_tec_on
                                                : SpectrometerCmd::cmd_set_spectrometer_ccd_tec_off);
}

terra_status_t B7BPRaman::setCcdTecTemperature(const int &temperature)
{
    const int bounded = (std::max)(-30, (std::min)(60, temperature));
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_spectrometer_ccd_tec_temperature;
    command.push_back(bounded < 0 ? 0x01 : 0x00);
    command.push_back(static_cast<uint8_t>(std::abs(bounded)));
    return writeUsbCommand(command);
}

terra_status_t B7BPRaman::getCcdTecState(std::vector<uint8_t> &state)
{
    return transferUsbCommand(SpectrometerCmd::cmd_get_ccd_tec_status, state, RESP_DATA_LENGTH);
}

terra_status_t B7BPRaman::getCcdTecTemperature(float &temperature)
{
    std::vector<uint8_t> state;
    const terra_status_t status = getCcdTecState(state);
    if (status != TERRA_OK)
    {
        return status;
    }
    return decodeCcdTecTemperature(state, temperature);
}

terra_status_t B7BPRaman::getCCDModel(std::string &model) const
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

terra_status_t B7BPRaman::setCCDModel(const std::string &model) const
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

terra_status_t B7BPRaman::setCCDFrequency(const std::string &frequency) const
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

terra_status_t B7BPRaman::getCCDFrequency(std::string &frequency) const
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
        logging::warn("B7BPRaman", "Invalid CCD frequency response: " + frequency);
    }
    return TERRA_OK;
}

terra_status_t B7BPRaman::setCCDAdcBits(const int &adcBits) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    auto req = SpectrometerCmd::cmd_set_ccd_adc_bits;
    req.push_back(static_cast<uint8_t>(adcBits));
    return transport_->write(req);
}

terra_status_t B7BPRaman::getCCDAdcBits(int &adcBits) const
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
terra_status_t B7BPRaman::universalWrite(const std::vector<uint8_t> &data)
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

terra_status_t B7BPRaman::universalRead(std::vector<uint8_t> &buf)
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

bool B7BPRaman::isFirmwareSupportsControl()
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


terra_status_t B7BPRaman::setTimedCommand(const std::vector<uint8_t> &command, double milliseconds) const
{
    if (!std::isfinite(milliseconds) || milliseconds < 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const double ticks = milliseconds * 48.0;
    if (ticks > static_cast<double>((std::numeric_limits<uint32_t>::max)()))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    return writeUsbCommand(SpectrometerCmd::cmd_wrapper(appendUint32(command, static_cast<uint32_t>(ticks)), 18));
}

terra_status_t B7BPRaman::getTimedCommand(const std::vector<uint8_t> &command, double &milliseconds) const
{
    std::vector<uint8_t> response;
    const terra_status_t status = transferUsbCommand(command, response, RESP_DATA_LENGTH);
    return status == TERRA_OK ? parseTimedResponse(response, milliseconds) : status;
}

terra_status_t B7BPRaman::setLaserAllEnabled(bool enabled)
{
    return writeUsbCommand(enabled ? USBLaserCmd::cmd_set_laser_all_on : USBLaserCmd::cmd_set_laser_all_off);
}

terra_status_t B7BPRaman::setLaserPowerEnabled(bool enabled)
{
    return writeUsbCommand(enabled ? USBLaserCmd::cmd_set_laser_power_on : USBLaserCmd::cmd_set_laser_power_off);
}

terra_status_t B7BPRaman::startLaserEmission()
{
    return writeUsbCommand(USBLaserCmd::cmd_set_laser_on);
}

terra_status_t B7BPRaman::stopLaserEmission()
{
    return writeUsbCommand(USBLaserCmd::cmd_set_laser_off);
}

terra_status_t B7BPRaman::setLaserPower(int power)
{
    return executeDeviceCommand([this, power]()
    {
        const auto apply = [this, power]() -> terra_status_t
        {
            const std::shared_ptr<core::ModelProfile> &profile = profile_;
            if (!profile || profile->maxLaserPower <= 0)
            {
                return TERRA_ERR_INVALID_PARAM;
            }

            const int boundedPower = (std::max)(0, (std::min)(power, profile->maxLaserPower));
            const int version = mainboardVersion(firmwareVersion);
            terra_status_t status = TERRA_OK;
            if (version >= 270)
            {
                std::vector<int> coefficients;
                status = getLaserPowerCalibrationCoefficient(coefficients);
                if (status != TERRA_OK)
                {
                    return status;
                }

                const int level = calculateCalibratedPowerLevel(boundedPower, profile->maxLaserPower, coefficients);
                std::string serialNumber;
                status = getSerialNumber(serialNumber);
                if (status != TERRA_OK)
                {
                    return status;
                }
                const size_t tbPosition = serialNumber.find("TB");
                const bool isEarlyTb = tbPosition != std::string::npos && tbPosition + 6 <= serialNumber.size() &&
                                       std::isdigit(static_cast<unsigned char>(serialNumber[tbPosition + 4])) &&
                                       std::isdigit(static_cast<unsigned char>(serialNumber[tbPosition + 5])) &&
                                       std::atoi(serialNumber.substr(tbPosition + 4, 2).c_str()) <= 23;
                const std::vector<uint8_t> &command = isEarlyTb ? USBLaserCmd::cmd_set_laser_current
                                                                : USBLaserCmd::cmd_set_laser_pwm_power;
                return writeUsbCommand(appendUint16(command, level));
            }
            if (version >= 251)
            {
                return writeUsbCommand(appendUint16(USBLaserCmd::cmd_set_laser_power, boundedPower));
            }

            std::vector<int> coefficients;
            status = getLaserPowerCalibrationCoefficient(coefficients);
            if (status != TERRA_OK)
            {
                return status;
            }
            const int level = calculateCalibratedPowerLevel(boundedPower, profile->maxLaserPower, coefficients);
            const std::vector<uint8_t> command{0x04, static_cast<uint8_t>((level >> 4) & 0xFF),
                                               static_cast<uint8_t>((level << 4) & 0xFF)};
            return writeUsbCommand(command);
        };
        const auto status = apply();
        if (status == TERRA_OK)
        {
            lastRequestedPowerMw_ = (std::max)(0, (std::min)(power, profile_->maxLaserPower));
        }
        return status;
    });
}

terra_status_t B7BPRaman::setLaserPwmPower(int power)
{
    return executeDeviceCommand([this, power]() {
        const int boundedPower = (std::max)(0, (std::min)(power, 4800));
        return writeUsbCommand(appendUint16(USBLaserCmd::cmd_set_laser_pwm_power, boundedPower));
    });
}

terra_status_t B7BPRaman::getLaserPower(int &power) const
{
    return executeDeviceCommand([this, &power]()
    {
        power = lastRequestedPowerMw_;
        return TERRA_OK;
    });
}

terra_status_t B7BPRaman::getMaxLaserPower(int &power) const
{
    const std::shared_ptr<core::ModelProfile> &profile = profile_;
    if (!profile)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    power = profile->maxLaserPower;
    return TERRA_OK;
}

terra_status_t B7BPRaman::setLaserTecEnabled(bool enabled)
{
    return writeUsbCommand(enabled ? USBLaserCmd::cmd_set_laser_tec_on : USBLaserCmd::cmd_set_laser_tec_off);
}

terra_status_t B7BPRaman::setLaserTecTemperature(int celsius)
{
    const int bounded = (std::max)(-20, (std::min)(60, celsius));
    std::vector<uint8_t> command = USBLaserCmd::cmd_set_laser_tec_temperature;
    command.push_back(bounded < 0 ? 0x01 : 0x00);
    command.push_back(static_cast<uint8_t>(std::abs(bounded)));
    return writeUsbCommand(command);
}

terra_status_t B7BPRaman::getLaserTecTemperature(float &celsius) const
{
    std::vector<uint8_t> response;
    const terra_status_t status = transferUsbCommand(USBLaserCmd::cmd_get_laser_status, response,
                                                                      USBLaserCmd::RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 3)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const float magnitude = static_cast<float>(response[1]) + static_cast<float>(response[2]) / 100.0F;
    celsius = response[0] == 0 ? magnitude : -magnitude;
    return TERRA_OK;
}

terra_status_t B7BPRaman::isLaserTecReady(bool &ready) const
{
    return executeDeviceCommand([this, &ready]() {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }

        // 与 raman.js 一致：旧版主板不支持 TEC 就绪查询，直接按就绪处理。
        if (mainboardVersion(firmwareVersion) < 240)
        {
            ready = true;
            return TERRA_OK;
        }

        uint8_t response = 0;
        const terra_status_t status = readRamanControl(USBLaserCmd::cmd_check_laser_tec_status[0], &response, 1);
        if (status == TERRA_OK)
        {
            ready = response == 0x11;
        }
        return status;
    });
}

terra_status_t B7BPRaman::getLaserStatus(std::vector<uint8_t> &status)
{
    return transferUsbCommand(USBLaserCmd::cmd_get_laser_status, status, USBLaserCmd::RESP_DATA_LENGTH);
}

terra_status_t B7BPRaman::setRamanScanEnabled(bool enabled)
{
    return writeUsbCommand(enabled ? USBRamanCmd::cmd_set_raman_scan_on : USBRamanCmd::cmd_set_raman_scan_off);
}

terra_status_t B7BPRaman::readRamanControl(uint8_t request, uint8_t *output, size_t outputLength) const
{
    if (!output || outputLength == 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> response(outputLength, 0);
    const terra_status_t status = readUsbControl(request, response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < outputLength)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    std::memcpy(output, response.data(), outputLength);
    return TERRA_OK;
}

terra_status_t B7BPRaman::getBatteryTemperature(double &temperature)
{
    std::array<uint8_t, 2> response{};
    const terra_status_t status = readRamanControl(USBRamanCmd::cmd_get_battery_temperature[0], response.data(), response.size());
    if (status == TERRA_OK)
    {
        temperature = static_cast<double>(response[0]) + static_cast<double>(response[1]) / 256.0;
    }
    return status;
}

terra_status_t B7BPRaman::getBatteryVoltage(std::array<uint8_t, 2> &voltage)
{
    return readRamanControl(USBRamanCmd::cmd_get_battery_voltage[0], voltage.data(), voltage.size());
}

terra_status_t B7BPRaman::getBatteryInfo(std::array<uint8_t, 3> &info)
{
    return readRamanControl(USBRamanCmd::cmd_get_battery_status[0], info.data(), info.size());
}

terra_status_t B7BPRaman::getPmicRegisterStatus(std::array<uint8_t, 2> &status)
{
    return readRamanControl(USBRamanCmd::cmd_get_register_status[0], status.data(), status.size());
}

terra_status_t B7BPRaman::isPmicCommunicationNormal(bool &normal)
{
    std::array<uint8_t, 2> status{};
    const terra_status_t result = getPmicRegisterStatus(status);
    if (result == TERRA_OK)
    {
        normal = (status[0] == 0 && (status[1] == 0 || status[1] == 0x80));
    }
    return result;
}

terra_status_t B7BPRaman::isCcdTecReady(bool &ready)
{
    uint8_t response = 0;
    const terra_status_t status = readRamanControl(USBRamanCmd::cmd_check_ccd_tec_status[0], &response, 1);
    if (status == TERRA_OK)
    {
        ready = response == 0x11;
    }
    return status;
}

terra_status_t B7BPRaman::getRamanShiftGap(double &gap)
{
    std::vector<uint8_t> response;
    const terra_status_t status = transferUsbCommand(USBRamanCmd::cmd_get_raman_shift_gap, response, RESP_DATA_LENGTH);
    if (status != TERRA_OK)
    {
        return status;
    }
    const std::vector<uint8_t>::const_iterator end = std::find(response.cbegin(), response.cend(), 0);
    const std::string text(response.cbegin(), end);
    char *parseEnd = nullptr;
    const double value = std::strtod(text.c_str(), &parseEnd);
    if (parseEnd == text.c_str() || *parseEnd != '\0' || !std::isfinite(value))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    gap = value;
    return TERRA_OK;
}

terra_status_t B7BPRaman::setRamanShiftGap(double gap)
{
    if (!std::isfinite(gap))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    // C++11：选择可精确还原原值的最低有效位数，避免 0.09 展开为 20 字符。
    const size_t maxGapTextLength = 16;
    std::string text;
    for (int precision = 1; precision <= std::numeric_limits<double>::max_digits10; ++precision)
    {
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream << std::setprecision(precision) << gap;
        const std::string candidate = stream.str();
        std::istringstream parser(candidate);
        parser.imbue(std::locale::classic());
        double restored = 0;
        if ((parser >> restored) && restored == gap && candidate.size() <= maxGapTextLength)
        {
            text = candidate;
            break;
        }
    }
    if (text.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = USBRamanCmd::cmd_set_raman_shift_gap;
    command.insert(command.end(), text.begin(), text.end());
    return writeUsbCommand(SpectrometerCmd::cmd_wrapper(command, 18));
}

} // namespace terra::driver
