#pragma once

#include "../../drivers/cmd/cmd_usb_laser.h"
#include "../../drivers/execution/DeviceCommandExecutor.h"
#include "../../drivers/execution/DeviceOperationProxy.h"
#include "../../drivers/interfaces/ILaser.hpp"
#include "../../core/ModelProfile.h"
#include "../../transports/serial/ISerialTransport.hpp"
#include "../../../include/terra/terra_export.h"

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace terra::driver
{
/**
 * 串口激光器驱动。
 *
 * 设备所有命令均使用18字节固定包，通过每台设备独立命令线程串行执行。
 */
class TERRA_API SerialLaser final : public ILaser, public IDeviceOperationExecutor
{
  public:
    // 引入 IDevice 的整数波长读取重载；多波长时返回第一个波长。
    using IDevice::getExcitedWaveLength;

    explicit SerialLaser(const std::shared_ptr<transport::ISerialTransport> &transport);
    ~SerialLaser() override;
    /** @brief 获取设备独立的命令执行器。 */
    DeviceCommandExecutor &deviceOperationExecutor() override
    {
        return commandExecutor_;
    }

    // IDevice 基础生命周期和设备信息接口。
    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;
    terra_status_t getSerialNumber(std::string &serialNumber) override;
    terra_status_t setSerialNumber(const std::string &serialNumber) override;
    terra_status_t getFirmwareVersion(std::string &version) override;
    terra_status_t setFirmwareVersion(const std::string &version) override;
    terra_status_t getExcitedWaveLength(std::string &wavelength) override;
    terra_status_t setExcitedWaveLength(const std::string &wavelength) override;
    terra_status_t getFpgaVersion(std::string &version) override;
    terra_device_type_t deviceType() const override;
    terra_capability_t capabilities() const override;

    // ILaser 激光器控制与状态接口。
    terra_status_t setLaserAllOn() override;
    terra_status_t setLaserAllOff() override;
    terra_status_t setLaserDrivePowerOn() override;
    terra_status_t setLaserDrivePowerOff() override;
    terra_status_t setLaserEmissionOn() override;
    terra_status_t setLaserEmissionOff() override;
    // 开启激光快门，对应 cmd_set_laser_shutter_on。
    terra_status_t setLaserShutterOn() override;
    // 关闭激光快门，对应 cmd_set_laser_shutter_off。
    terra_status_t setLaserShutterOff() override;
    terra_status_t setLaserPower(int power) override;
    terra_status_t getLaserPower(int &power) const override;
    terra_status_t getMaxLaserPower(int &power) const override;
    terra_status_t setLaserDriveCurrent(int current) override;
    terra_status_t setLaserPwmPower(int power) override;
    terra_status_t setLaserPwmFrequency(int frequency) override;
    terra_status_t setLaserPwmCurrent(int current) override;
    terra_status_t setLaserTecOn() override;
    terra_status_t setLaserTecOff() override;
    terra_status_t setLaserTecTemperature(int celsius) override;
    terra_status_t getLaserTecTemperature(float &celsius) const override;
    // 获取四个激光器功率校正系数。
    terra_status_t getLaserPowerCalibrationCoefficient(std::vector<int> &coefficients) override;
    // 设置四个激光器功率校正系数。
    terra_status_t setLaserPowerCalibrationCoefficient(const std::vector<int> &coefficients) override;
    // 读取四个激光器功率标尺锚点，单位毫瓦。
    terra_status_t getLaserPowerCalibrationAnchors(std::vector<int> &anchorsMw) override;
    // 设置四个激光器功率标尺锚点，单位毫瓦。
    terra_status_t setLaserPowerCalibrationAnchors(const std::vector<int> &anchorsMw) override;
    // 获取解析后的激光器状态及 16 字节原始状态数据。
    terra_status_t getLaserStatus(terra_laser_status_t &status, std::vector<uint8_t> &rawStatus) const override;

  private:
    // 投递并同步等待本设备命令线程执行硬件操作。
    terra_status_t executeDeviceCommand(const std::function<terra_status_t()> &command) const;
    // 将逻辑命令补零为18字节后发送给串口激光器。
    terra_status_t writeLaserCommand(const std::vector<uint8_t> &command) const;
    // 发送逻辑命令并读取16字节设备响应。
    terra_status_t transferLaserCommand(const std::vector<uint8_t> &command, std::vector<uint8_t> &response) const;
    // 查询ASCII文本参数，兼容旧固件关机后的交错字节响应。
    terra_status_t queryAscii(const std::vector<uint8_t> &command, std::string &response) const;
    // 发送最多16字节的ASCII参数命令。
    terra_status_t writeAscii(const std::vector<uint8_t> &command, const std::string &payload) const;
    // 在打开设备后读取设备序列号、固件和激发波长缓存。
    /**
     * @brief
     * 读取固件版本，兼容部分设备仅返回15字节的有效版本回复。
     * @param version 输出版本文本，失败时清空。
     * @return 查询及版本校验状态。
     */
    terra_status_t readFirmwareVersion(std::string &version) const;

    terra_status_t readInitialDeviceInfo();
    // 读取并解析设备保存的四个激光功率校正点。
    terra_status_t readLaserPowerCalibration(std::vector<int> &coefficients) const;
    // 发送锚点查询命令并解析 16 字节 ASCII 回复，不更新缓存。
    terra_status_t readLaserPowerCalibrationAnchors(std::vector<int> &anchorsMw) const;
    // 校验四个锚点是否为 1 至 9999 的严格递增序列。
    static bool isValidAnchors(const std::vector<int> &anchorsMw);
    // 判断当前固件是否为使用 05 15 / 06 15 锚点命令的 8.1.0 或 8.1.1 版本。
    bool usesLegacyAnchorCommand() const;
    // 拆分固件版本文本为 PCB 段（"-" 前）与 USB 段（"-" 后）并各自转换为整数。
    void updateFirmwareVersions();
    // 将形如 8.3.0 的版本段转换为整数 830；无数字时返回 0。
    static int parseVersionSegment(const std::string &text);
    // 序列号改变时更新当前设备的型号配置缓存。
    void updateModelProfile(const std::string &serialNumber);
    // 根据四个校正点拟合三次多项式并计算指定功率对应的驱动等级。
    int calculateCalibratedPowerLevel(int power, const std::vector<int> &coefficients) const;
    // 解析主板固件版本首段，用于选择功率设置协议。
    int mainboardVersion() const;
    // 从16字节ASCII响应去除填充字符并兼容旧固件交错返回格式。
    static std::string decodeAsciiResponse(const std::vector<uint8_t> &response);
    // 组装一个两字节大端无符号参数命令。
    static std::vector<uint8_t> appendUint16(const std::vector<uint8_t> &command, int value);

    // 串口字节传输对象，每个激光器实例独占一个串口。
    std::shared_ptr<transport::ISerialTransport> transport_;
    // 单设备命令队列，避免多线程调用交叉读写同一串口。
    mutable DeviceCommandExecutor commandExecutor_{128};
    std::mutex closeMutex_; // 串行化关闭及工作线程回收。
    // 保护设备关闭期间的传输事务。
    mutable std::recursive_mutex deviceMutex_;
    // 当前串口是否已成功打开。
    std::atomic<bool> opened_{false};
    // 最近一次从设备读取的序列号和固件版本。
    std::string serialNumber_;
    std::string firmwareVersion_;
    // PCB 段固件版本数值，例如 "4.0.0-8.3.0" 中的 400。
    int pcbVersion_ = 0;
    // USB（主控）段固件版本数值，例如 "4.0.0-8.3.0" 中的 830。
    int usbVersion_ = 0;
    // 设备实际读取或写入的激发波长文本；多个波长以英文逗号分隔。
    std::string excitationWavelengths_;
    // 当前设备的型号配置；未匹配到激光器型号时为空。
    std::optional<core::ModelProfile> modelProfile_;
    // 最近一次成功写入的请求功率，仅用于本地状态展示，不表示设备回读值。
    int lastRequestedPowerMw_ = 0;
    // 设备上报的四个功率标尺锚点，单位毫瓦；为空表示未读取成功，功率计算回退型号硬编码锚点。
    // 仅在设备命令线程内读写，无需额外加锁。
    std::vector<int> deviceAnchorsMw_;
};

} // namespace terra::driver
