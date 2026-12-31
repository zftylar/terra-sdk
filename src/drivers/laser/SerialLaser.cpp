#include "SerialLaser.h"
#include "../../utils/Logger.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <thread>

namespace terra::driver
{
namespace
{
const int kCommandPacketLength = 18;
const int kMaxPayloadLength = 16;
const int kLaserTecMinCelsius = -20;
const int kLaserTecMaxCelsius = 60;
const int kLaserCurrentMaxMilliampere = 1200;
const int kLaserPwmMaxLevel = 4800;
const int kLaserPeriodMax = 10000;
// 功率标尺锚点的合法取值范围与个数。
const int kLaserAnchorCount = 4;
const int kLaserAnchorMinMilliwatt = 1;
const int kLaserAnchorMaxMilliwatt = 9999;
// 使用 05 15 / 06 15 锚点命令的主板固件版本，取值为 mainboardVersion() 去掉小数点后的数值。
const int kLaserAnchorLegacyVersion810 = 810;
const int kLaserAnchorLegacyVersion811 = 811;
// 每个写命令发出后等待设备完成解析的时长。
const int kCommandSettleDelayMs = 50;

bool parseInteger(const std::string &text, int &value)
{
    if (text.empty())
    {
        return false;
    }

    char *end = nullptr;
    const long parsed = std::strtol(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0' || parsed < 0 || parsed > 65535)
    {
        return false;
    }

    value = static_cast<int>(parsed);
    return true;
}

} // namespace

SerialLaser::SerialLaser(const std::shared_ptr<transport::ISerialTransport> &transport) : transport_(transport)
{
}

SerialLaser::~SerialLaser()
{
    close();
}

terra_status_t SerialLaser::open()
{
    std::unique_lock<std::mutex> closeLock(closeMutex_);
    if (!transport_)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    if (opened_)
    {
        return TERRA_OK;
    }

    const terra_status_t transportStatus = transport_->open();
    if (transportStatus != TERRA_OK)
    {
        return transportStatus;
    }

    // 串口芯片打开后需要等待设备完成稳定，避免首个查询命令被设备丢弃。
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    const terra_status_t executorStatus = commandExecutor_.start();
    if (executorStatus != TERRA_OK)
    {
        transport_->close();
        return executorStatus;
    }

    opened_ = true;
    const terra_status_t infoStatus = executeDeviceCommand([this]() { return readInitialDeviceInfo(); });
    if (infoStatus != TERRA_OK)
    {
        closeLock.unlock();
        close();
        return infoStatus;
    }

    return TERRA_OK;
}

terra_status_t SerialLaser::close()
{
    std::lock_guard<std::mutex> closeLock(closeMutex_);
    if (!opened_)
    {
        commandExecutor_.shutdown();
        return transport_ ? transport_->close() : TERRA_OK;
    }

    // 拒绝并取消排队命令，等待当前事务结束后在设备线程停止发射并关闭串口。
    return commandExecutor_.shutdownWithFinalizer([this]()
    {
        const terra_status_t laserStatus = writeLaserCommand(USBLaserCmd::cmd_set_laser_off);
        opened_ = false;
        const terra_status_t closeStatus = transport_ ? transport_->close() : TERRA_OK;
        return laserStatus != TERRA_OK ? laserStatus : closeStatus;
    });
}

bool SerialLaser::isOpen() const
{
    return opened_ && transport_ && transport_->isOpen();
}

terra_status_t SerialLaser::getSerialNumber(std::string &serialNumber)
{
    return executeDeviceCommand([this, &serialNumber]() {
        std::string response;
        const terra_status_t status = queryAscii(USBLaserCmd::cmd_get_serial_number, response);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (response.empty())
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        updateModelProfile(response);
        serialNumber = serialNumber_;
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::setSerialNumber(const std::string &serialNumber)
{
    return executeDeviceCommand([this, &serialNumber]() {
        const terra_status_t status = writeAscii(USBLaserCmd::cmd_set_serial_number, serialNumber);
        if (status == TERRA_OK)
        {
            updateModelProfile(serialNumber);
        }
        return status;
    });
}

terra_status_t SerialLaser::getFirmwareVersion(std::string &version)
{
    return executeDeviceCommand([this, &version]() {
        std::string response;
        const terra_status_t status = readFirmwareVersion(response);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (response.empty())
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        firmwareVersion_ = response;
        updateFirmwareVersions();
        version = firmwareVersion_;
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::setFirmwareVersion(const std::string &version)
{
    return executeDeviceCommand([this, &version]() {
        const terra_status_t status = writeAscii(USBLaserCmd::cmd_set_firmware_version, version);
        if (status == TERRA_OK)
        {
            firmwareVersion_ = version;
            updateFirmwareVersions();
        }
        return status;
    });
}

terra_status_t SerialLaser::getExcitedWaveLength(std::string &wavelength)
{
    return executeDeviceCommand([this, &wavelength]() {
        std::string response;
        const terra_status_t status = queryAscii(USBLaserCmd::cmd_get_excitation_wavelength, response);
        if (status == TERRA_OK && !response.empty())
        {
            excitationWavelengths_ = response;
        }
        else if (modelProfile_ && modelProfile_->excitedWaveNumber > 0)
        {
            // 设备不支持读取或未保存波长时，使用型号配置的默认激发波长。
            excitationWavelengths_ = std::to_string(modelProfile_->excitedWaveNumber);
        }
        else
        {
            return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
        }
        wavelength = excitationWavelengths_;
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::setExcitedWaveLength(const std::string &wavelength)
{
    if (wavelength.empty() || wavelength.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    return executeDeviceCommand([this, &wavelength]() {
        const terra_status_t status = writeAscii(USBLaserCmd::cmd_set_excitation_wavelength, wavelength);
        if (status == TERRA_OK)
        {
            excitationWavelengths_ = wavelength;
        }
        return status;
    });
}

terra_status_t SerialLaser::getFpgaVersion(std::string &version)
{
    version.clear();
    return TERRA_ERR_NOT_SUPPORTED;
}

terra_device_type_t SerialLaser::deviceType() const
{
    return TERRA_DEV_LASER_SERIAL;
}

terra_capability_t SerialLaser::capabilities() const
{
    return TERRA_CAP_NONE;
}

terra_status_t SerialLaser::setLaserAllOn()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_all_on);
    });
}


terra_status_t SerialLaser::setLaserAllOff()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_all_off);
    });
}


terra_status_t SerialLaser::setLaserDrivePowerOn()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_serial_laser_power_on);
    });
}


terra_status_t SerialLaser::setLaserDrivePowerOff()
{
    return executeDeviceCommand([this]() {
       return writeLaserCommand(USBLaserCmd::cmd_set_laser_power_off);
    });
}


terra_status_t SerialLaser::setLaserEmissionOn()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_on);
    });
}


terra_status_t SerialLaser::setLaserEmissionOff()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_off);
    });
}


terra_status_t SerialLaser::setLaserShutterOn()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_shutter_on);
    });
}


terra_status_t SerialLaser::setLaserShutterOff()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_shutter_off);
    });
}

terra_status_t SerialLaser::setLaserPower(int power)
{
    return executeDeviceCommand([this, power]() {
        if (!modelProfile_ || modelProfile_->maxLaserPower <= 0)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        const int boundedPower = (std::max)(0, (std::min)(power, modelProfile_->maxLaserPower));
        const int version = mainboardVersion();
        terra_status_t status = TERRA_OK;

        if (version >= 270)
        {
            std::vector<int> coefficients;
            status = readLaserPowerCalibration(coefficients);
            if (status != TERRA_OK)
            {
                return status;
            }

            const int level = calculateCalibratedPowerLevel(boundedPower, coefficients);
            const size_t tbPosition = serialNumber_.find("TB");
            const bool isEarlyTb = tbPosition != std::string::npos && tbPosition + 6 <= serialNumber_.size() &&
                                   std::isdigit(static_cast<unsigned char>(serialNumber_[tbPosition + 4])) &&
                                   std::isdigit(static_cast<unsigned char>(serialNumber_[tbPosition + 5])) &&
                                   std::atoi(serialNumber_.substr(tbPosition + 4, 2).c_str()) <= 23;
            status = isEarlyTb ? writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_laser_current, level))
                               : writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_laser_pwm_power, level));
        }
        else if (version >= 251)
        {
            status = writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_laser_power, boundedPower));
        }
        else
        {
            std::vector<int> coefficients;
            status = readLaserPowerCalibration(coefficients);
            if (status != TERRA_OK)
            {
                return status;
            }

            const int level = calculateCalibratedPowerLevel(boundedPower, coefficients);
            std::vector<uint8_t> command{0x04, static_cast<uint8_t>((level >> 4) & 0xFF),
                                         static_cast<uint8_t>((level << 4) & 0xFF)};
            status = writeLaserCommand(command);
        }

        if (status == TERRA_OK)
        {
            lastRequestedPowerMw_ = boundedPower;
        }
        return status;
    });
}

terra_status_t SerialLaser::getLaserPower(int &power) const
{
    return executeDeviceCommand([this, &power]()
    {
        power = lastRequestedPowerMw_;
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::getMaxLaserPower(int &power) const
{
    return executeDeviceCommand([this, &power]() {
        if (!modelProfile_ || modelProfile_->maxLaserPower <= 0)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        power = modelProfile_->maxLaserPower;
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::setLaserDriveCurrent(int current)
{
    return executeDeviceCommand([this, current]() {
        const int boundedCurrent = (std::max)(0, (std::min)(current, kLaserCurrentMaxMilliampere));
        return writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_laser_current, boundedCurrent));
    });
}

terra_status_t SerialLaser::setLaserPwmPower(int power)
{
    return executeDeviceCommand([this, power]() {
        const int boundedPower = (std::max)(0, (std::min)(power, kLaserPwmMaxLevel));
        return writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_laser_pwm_power, boundedPower));
    });
}

terra_status_t SerialLaser::setLaserPwmFrequency(int frequency)
{
    return executeDeviceCommand([this, frequency]() {
        const int boundedFrequency = (std::max)(0, (std::min)(frequency, kLaserPeriodMax));
        return writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_laser_frequency, boundedFrequency));
    });
}

terra_status_t SerialLaser::setLaserPwmCurrent(int current)
{
    return executeDeviceCommand([this, current]() {
        const int boundedCurrent = (std::max)(0, (std::min)(current, kLaserPwmMaxLevel));
        return writeLaserCommand(appendUint16(USBLaserCmd::cmd_set_pwm_current, boundedCurrent));
    });
}

terra_status_t SerialLaser::setLaserTecOn()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_tec_on);
    });
}


terra_status_t SerialLaser::setLaserTecOff()
{
    return executeDeviceCommand([this]() {
        return writeLaserCommand(USBLaserCmd::cmd_set_laser_tec_off);
    });
}

terra_status_t SerialLaser::setLaserTecTemperature(int celsius)
{
    return executeDeviceCommand([this, celsius]() {
        const int bounded = (std::max)(kLaserTecMinCelsius, (std::min)(celsius, kLaserTecMaxCelsius));
        std::vector<uint8_t> command = USBLaserCmd::cmd_set_laser_tec_temperature;
        command.push_back(bounded < 0 ? 0x01 : 0x00);
        command.push_back(static_cast<uint8_t>(std::abs(bounded)));
        return writeLaserCommand(command);
    });
}

terra_status_t SerialLaser::getLaserTecTemperature(float &celsius) const
{
    return executeDeviceCommand([this, &celsius]() {
        std::vector<uint8_t> response;
        const terra_status_t transferStatus = transferLaserCommand(USBLaserCmd::cmd_get_laser_status, response);
        if (transferStatus != TERRA_OK)
        {
            return transferStatus;
        }
        if (response.size() < 3)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        const float magnitude = static_cast<float>(response[1]) + static_cast<float>(response[2]) / 100.0F;
        celsius = response[0] == 0 ? magnitude : -magnitude;
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::getLaserPowerCalibrationCoefficient(std::vector<int> &coefficients)
{
    return executeDeviceCommand([this, &coefficients]() {
        return readLaserPowerCalibration(coefficients);
    });
}

terra_status_t SerialLaser::setLaserPowerCalibrationCoefficient(const std::vector<int> &coefficients)
{
    if (coefficients.size() != 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::ostringstream payload;
    payload << std::setfill('0');
    for (const int coefficient : coefficients)
    {
        if (coefficient < 0 || coefficient > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        payload << std::setw(4) << coefficient;
    }

    const std::string value = payload.str();
    return executeDeviceCommand([this, &value]() {
        return writeAscii(USBLaserCmd::cmd_set_laser_power_calibration_coefficient, value);
    });
}


terra_status_t SerialLaser::getLaserPowerCalibrationAnchors(std::vector<int> &anchorsMw)
{
    return executeDeviceCommand([this, &anchorsMw]() {
        std::vector<int> anchors;
        const terra_status_t status = readLaserPowerCalibrationAnchors(anchors);
        if (status != TERRA_OK)
        {
            return status;
        }

        deviceAnchorsMw_ = anchors;
        anchorsMw = anchors;
        return TERRA_OK;
    });
}


terra_status_t SerialLaser::setLaserPowerCalibrationAnchors(const std::vector<int> &anchorsMw)
{
    if (!isValidAnchors(anchorsMw))
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::ostringstream payload;
    payload << std::setfill('0');
    for (const int anchor : anchorsMw)
    {
        payload << std::setw(4) << anchor;
    }

    const std::string value = payload.str();
    return executeDeviceCommand([this, &anchorsMw, &value]() {
        const std::vector<uint8_t> &command = usesLegacyAnchorCommand()
            ? USBLaserCmd::cmd_set_laser_power_calibration_coefficient_anchor_v810
            : USBLaserCmd::cmd_set_laser_power_calibration_coefficient_anchor;
        const terra_status_t status = writeAscii(command, value);
        if (status == TERRA_OK)
        {
            // 写入成功后同步刷新缓存，后续功率插值立即使用新锚点。
            deviceAnchorsMw_ = anchorsMw;
        }
        return status;
    });
}


terra_status_t SerialLaser::getLaserStatus(terra_laser_status_t &status, std::vector<uint8_t> &rawStatus) const
{
    return executeDeviceCommand([this, &status, &rawStatus]() {
        std::vector<uint8_t> response;
        const terra_status_t transferStatus = transferLaserCommand(USBLaserCmd::cmd_get_laser_status, response);
        if (transferStatus != TERRA_OK)
        {
            return transferStatus;
        }
        if (response.size() < USBLaserCmd::RESP_DATA_LENGTH)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        rawStatus.assign(response.begin(), response.begin() + USBLaserCmd::RESP_DATA_LENGTH);
        std::memset(&status, 0, sizeof(status));
        status.tec_temperature_sign = response[0];
        status.tec_temperature_integer = response[1];
        status.tec_temperature_decimal = response[2];
        status.tec_pid_p = static_cast<uint16_t>((static_cast<uint16_t>(response[3]) << 8) | response[4]);
        status.tec_pid_i = response[5];
        status.tec_pid_d = response[6];
        status.tec_current_direction = response[7];
        status.tec_current_ma = static_cast<uint16_t>((static_cast<uint16_t>(response[8]) << 8) | response[9]);
        status.tec_ready_state = response[10];
        status.tec_target_temperature_sign = response[11];
        status.tec_target_temperature_integer = response[12];
        status.pd_amplified_voltage_raw = static_cast<uint16_t>((static_cast<uint16_t>(response[13]) << 8) | response[14]);
        status.drive_power_on = response[15];
        return TERRA_OK;
    });
}

terra_status_t SerialLaser::executeDeviceCommand(const std::function<terra_status_t()> &command) const
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    return commandExecutor_.execute(command);
}

terra_status_t SerialLaser::writeLaserCommand(const std::vector<uint8_t> &command) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_ || !transport_ || !transport_->isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (command.empty() || command.size() > kCommandPacketLength)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> packet(command);
    packet.resize(kCommandPacketLength, 0);
    return transport_->write(packet, kCommandSettleDelayMs);
}

terra_status_t SerialLaser::transferLaserCommand(const std::vector<uint8_t> &command,
                                                      std::vector<uint8_t> &response) const
{
    std::lock_guard<std::recursive_mutex> lock(deviceMutex_);
    if (!opened_ || !transport_ || !transport_->isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (command.empty() || command.size() > kCommandPacketLength)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> packet(command);
    packet.resize(kCommandPacketLength, 0);
    return transport_->transfer(packet, response, USBLaserCmd::RESP_DATA_LENGTH);
}

terra_status_t SerialLaser::queryAscii(const std::vector<uint8_t> &command, std::string &response) const
{
    std::vector<uint8_t> raw;
    const terra_status_t status = transferLaserCommand(command, raw);
    if (status != TERRA_OK)
    {
        return status;
    }

    response = decodeAsciiResponse(raw);
    return TERRA_OK;
}

terra_status_t SerialLaser::writeAscii(const std::vector<uint8_t> &command, const std::string &payload) const
{
    if (payload.size() > kMaxPayloadLength)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<uint8_t> request(command);
    request.insert(request.end(), payload.begin(), payload.end());
    return writeLaserCommand(request);
}

terra_status_t SerialLaser::readFirmwareVersion(std::string &version) const
{
    version.clear();
    std::vector<uint8_t> raw;
    const terra_status_t status = transferLaserCommand(USBLaserCmd::cmd_get_firmware_version, raw);
    const bool shortReply = status == TERRA_ERR_TIMEOUT && raw.size() == USBLaserCmd::RESP_DATA_LENGTH - 1;
    if (status != TERRA_OK && !shortReply)
    {
        return status;
    }
    const std::string text = decodeAsciiResponse(raw);
    if (text.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    if (shortReply)
    {
        // 仅允许可打印版本文本及尾部填充，拒绝二进制内容、空回复和没有数字的错误文本。
        bool padding = false;
        bool hasDigit = false;
        for (uint8_t value : raw)
        {
            if (value == 0 || value == '\r' || value == '\n')
            {
                padding = true;
            }
            else if (value < 0x20 || value > 0x7E || (padding && value != ' '))
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
            hasDigit = hasDigit || (value >= '0' && value <= '9');
        }
        if (!hasDigit)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        logging::warn("SerialLaser", "Accepted 15-byte firmware version reply after timeout: serial=" + serialNumber_
                      + ", version=" + text);
    }
    version = text;
    return TERRA_OK;
}

terra_status_t SerialLaser::readInitialDeviceInfo()
{
    std::string serialNumber;
    terra_status_t status = queryAscii(USBLaserCmd::cmd_get_serial_number, serialNumber);
    if (status != TERRA_OK || serialNumber.empty())
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    updateModelProfile(serialNumber);

    std::string firmwareVersion;
    status = readFirmwareVersion(firmwareVersion);
    if (status != TERRA_OK || firmwareVersion.empty())
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    firmwareVersion_ = firmwareVersion;
    updateFirmwareVersions();

    std::string wavelength;
    status = queryAscii(USBLaserCmd::cmd_get_excitation_wavelength, wavelength);
    if (status == TERRA_OK && !wavelength.empty())
    {
        excitationWavelengths_ = wavelength;
    }
    else
    {
        // 设备读取失败时才使用型号默认值，TB12/TB13 的不同实际波长以设备返回为准。
        excitationWavelengths_ = modelProfile_ && modelProfile_->excitedWaveNumber > 0
            ? std::to_string(modelProfile_->excitedWaveNumber) : std::string();
    }

    // 读取功率标尺锚点；部分老设备不支持该命令，读取失败只告警并回退型号硬编码锚点。
    deviceAnchorsMw_.clear();
    std::vector<int> anchors;
    const terra_status_t anchorStatus = readLaserPowerCalibrationAnchors(anchors);
    if (anchorStatus == TERRA_OK)
    {
        deviceAnchorsMw_ = anchors;
    }
    else
    {
        logging::warn("SerialLaser", "Read power calibration anchors failed, fallback to model anchors: serial="
                      + serialNumber_ + ", version=" + firmwareVersion_ + ", status="
                      + std::to_string(anchorStatus));
    }

    return TERRA_OK;
}

terra_status_t SerialLaser::readLaserPowerCalibration(std::vector<int> &coefficients) const
{
    std::string response;
    const terra_status_t status = queryAscii(USBLaserCmd::cmd_get_laser_power_calibration_coefficient, response);
    if (status != TERRA_OK)
    {
        return status;
    }

    coefficients.clear();
    if (mainboardVersion() < 251)
    {
        if (response.size() < 10 || response.compare(0, 2, "A0") != 0)
        {
            if (response.size() >= 16){
                for (size_t index = 0; index < 16; index += 4)
                {
                    int value = 0;
                    if (!parseInteger(response.substr(index, 4), value))
                    {
                        return TERRA_ERR_INVALID_RESPONSE;
                    }
                    coefficients.push_back(value);
                }
            }else {
                return TERRA_ERR_INVALID_RESPONSE;
            }
        }

        for (size_t index = 2; index < 10; index += 2)
        {
            int value = 0;
            if (!parseInteger(response.substr(index, 2), value))
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
            coefficients.push_back(value);
        }
    }
    else
    {
        if (response.size() < 16)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        for (size_t index = 0; index < 16; index += 4)
        {
            int value = 0;
            if (!parseInteger(response.substr(index, 4), value))
            {
                return TERRA_ERR_INVALID_RESPONSE;
            }
            coefficients.push_back(value);
        }
    }

    const bool allZero = std::all_of(coefficients.begin(), coefficients.end(), [](int value) { return value == 0; });
    if (allZero)
    {
        // 与现有串口 SDK 一致：设备未写入校正点时使用安全的默认驱动等级。
        coefficients = {1200, 2400, 3200, 4200};
    }

    return coefficients.size() == 4 ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE;
}


terra_status_t SerialLaser::readLaserPowerCalibrationAnchors(std::vector<int> &anchorsMw) const
{
    const std::vector<uint8_t> &command = usesLegacyAnchorCommand()
        ? USBLaserCmd::cmd_get_laser_power_calibration_coefficient_anchor_v810
        : USBLaserCmd::cmd_get_laser_power_calibration_coefficient_anchor;
    std::vector<uint8_t> response;
    const terra_status_t status = transferLaserCommand(command, response);
    if (status != TERRA_OK)
    {
        return status;
    }
    // 锚点回复固定为 16 字节 ASCII，不接受固件版本查询那种 15 字节短回复。
    if (response.size() != static_cast<size_t>(USBLaserCmd::RESP_DATA_LENGTH))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    const std::string text(response.begin(), response.end());
    std::vector<int> anchors;
    for (size_t offset = 0; offset < text.size(); offset += 4)
    {
        int value = 0;
        if (!parseInteger(text.substr(offset, 4), value))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        anchors.push_back(value);
    }
    if (!isValidAnchors(anchors))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    anchorsMw = anchors;
    return TERRA_OK;
}


bool SerialLaser::isValidAnchors(const std::vector<int> &anchorsMw)
{
    if (anchorsMw.size() != static_cast<size_t>(kLaserAnchorCount))
    {
        return false;
    }
    for (size_t index = 0; index < anchorsMw.size(); ++index)
    {
        if (anchorsMw[index] < kLaserAnchorMinMilliwatt || anchorsMw[index] > kLaserAnchorMaxMilliwatt)
        {
            return false;
        }
        if (index > 0 && anchorsMw[index] <= anchorsMw[index - 1])
        {
            return false;
        }
    }
    return true;
}


bool SerialLaser::usesLegacyAnchorCommand() const
{
    return usbVersion_ == kLaserAnchorLegacyVersion810 || usbVersion_ == kLaserAnchorLegacyVersion811;
}


void SerialLaser::updateFirmwareVersions()
{
    // 固件格式为 "PCB-USB"；缺少 "-" 时按单段处理，两段取同一个值。
    const size_t separator = firmwareVersion_.find('-');
    const std::string pcbText = separator == std::string::npos ? firmwareVersion_ : firmwareVersion_.substr(0, separator);
    const std::string usbText = separator == std::string::npos ? firmwareVersion_ : firmwareVersion_.substr(separator + 1);
    pcbVersion_ = parseVersionSegment(pcbText);
    usbVersion_ = parseVersionSegment(usbText);
}


int SerialLaser::parseVersionSegment(const std::string &text)
{
    std::string digits(text);
    digits.erase(std::remove(digits.begin(), digits.end(), '.'), digits.end());
    int version = 0;
    return parseInteger(digits, version) ? version : 0;
}


void SerialLaser::updateModelProfile(const std::string &serialNumber)
{
    if (serialNumber_ == serialNumber && modelProfile_)
    {
        return;
    }
    serialNumber_ = serialNumber;
    modelProfile_ = core::getModelProfileBySerialNumber(serialNumber_);
    if (modelProfile_ && modelProfile_->deviceType != core::TerraDeviceType::LASER)
    {
        modelProfile_.reset();
    }
}

int SerialLaser::calculateCalibratedPowerLevel(int power, const std::vector<int> &coefficients) const
{
    if (coefficients.size() != 4)
    {
        return 0;
    }

    const int maximumPower = modelProfile_->maxLaserPower;
    const double lowPowerAnchors[4] = {2.0, 7.0, 15.0, 20.0}; // TB65 的功率校正锚点，单位 mW。
    const double standardAnchors[4] = {20.0, 40.0, 70.0, 100.0}; // 100 mW 型号的功率校正锚点。
    const double highPowerAnchors[4] = {5.0, 100.0, 300.0, 500.0}; // 500 mW 型号的功率校正锚点。
    const double *fallbackAnchors = modelProfile_->modelName == "TB65" ? lowPowerAnchors
        : (maximumPower <= 100 ? standardAnchors : highPowerAnchors);

    // 设备上报的功率标尺锚点优先，未读到或不合法时回退到型号声明的硬编码锚点。
    double anchors[4] = {};
    const bool useDeviceAnchors = isValidAnchors(deviceAnchorsMw_);
    for (size_t index = 0; index < 4; ++index)
    {
        anchors[index] = useDeviceAnchors ? static_cast<double>(deviceAnchorsMw_[index]) : fallbackAnchors[index];
    }
    const double *x = anchors;
    double augmented[4][5]{};
    for (int row = 0; row < 4; ++row)
    {
        for (int column = 0; column < 4; ++column)
        {
            double sum = 0.0;
            for (int sample = 0; sample < 4; ++sample)
            {
                sum += std::pow(x[sample], row + column);
            }
            augmented[row][column] = sum;
        }

        double sum = 0.0;
        for (int sample = 0; sample < 4; ++sample)
        {
            sum += static_cast<double>(coefficients[static_cast<size_t>(sample)]) * std::pow(x[sample], row);
        }
        augmented[row][4] = sum;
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

int SerialLaser::mainboardVersion() const
{
    if (firmwareVersion_.empty())
    {
        return 260;
    }

    const size_t separator = firmwareVersion_.find('-');
    std::string mainboardVersion = firmwareVersion_.substr(0, separator);
    // 协议中的 8.0.0 表示主板版本 800，而不是版本 8。
    // 与现有串口 SDK 一致，去掉小数点后再用于选择功率设置协议。
    mainboardVersion.erase(std::remove(mainboardVersion.begin(), mainboardVersion.end(), '.'), mainboardVersion.end());
    int version = 260;
    return parseInteger(mainboardVersion, version) ? version : 260;
}

std::string SerialLaser::decodeAsciiResponse(const std::vector<uint8_t> &response)
{
    std::string decoded(response.begin(), response.end());
    const size_t terminator = decoded.find('\0');
    if (terminator != std::string::npos)
    {
        decoded.resize(terminator);
    }

    if (decoded.find("BBAAAAPP") != std::string::npos)
    {
        std::string compact;
        for (size_t index = 2; index < decoded.size(); index += 2)
        {
            compact.push_back(decoded[index]);
        }
        decoded = compact;
    }

    while (!decoded.empty() && (decoded.back() == '\0' || decoded.back() == ' ' || decoded.back() == '\r' ||
                                decoded.back() == '\n'))
    {
        decoded.pop_back();
    }
    return decoded;
}

std::vector<uint8_t> SerialLaser::appendUint16(const std::vector<uint8_t> &command, int value)
{
    std::vector<uint8_t> result(command);
    result.push_back(static_cast<uint8_t>((value >> 8) & 0xFF));
    result.push_back(static_cast<uint8_t>(value & 0xFF));
    return result;
}

} // namespace terra::driver
