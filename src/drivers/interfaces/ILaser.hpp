#pragma once
#include "IDevice.hpp"

namespace terra::driver
{
/**
 * 激光器驱动接口
 */
class ILaser : public virtual IDevice
{
  public:
    virtual ~ILaser() = default;

    // 开启激光器总电源、LD 和 TEC，对应cmd_set_laser_all_on。
    virtual terra_status_t setLaserAllOn() = 0;
    // 关闭激光器总电源、LD 和 TEC，对应cmd_set_laser_all_off。
    virtual terra_status_t setLaserAllOff() = 0;
    // 开启激光驱动电源，串口设备依次发送 cmd_set_serial_laser_power_on 和 cmd_set_laser_power_on。
    virtual terra_status_t setLaserDrivePowerOn() = 0;
    // 关闭激光驱动电源，串口设备依次发送 cmd_set_laser_power_off 和 cmd_set_serial_laser_power_off。
    virtual terra_status_t setLaserDrivePowerOff() = 0;
    // 开始发射激光，对应cmd_set_laser_on。
    virtual terra_status_t setLaserEmissionOn() = 0;
    // 停止发射激光，对应cmd_set_laser_off。
    virtual terra_status_t setLaserEmissionOff() = 0;

    // 开启激光快门，对应cmd_set_laser_shutter_on。
    virtual terra_status_t setLaserShutterOn() = 0;
    // 关闭激光快门，对应cmd_set_laser_shutter_off。
    virtual terra_status_t setLaserShutterOff() = 0;
    // 设置激光功率，对应cmd_set_laser_power。
    virtual terra_status_t setLaserPower(int power) = 0;
    // 读取设备可报告的激光功率。
    virtual terra_status_t getLaserPower(int &power) const = 0;
    // 获取型号声明的最大激光功率。
    virtual terra_status_t getMaxLaserPower(int &power) const = 0;
    // 设置LD驱动电流，对应cmd_set_laser_current。
    virtual terra_status_t setLaserDriveCurrent(int current) = 0;
    // 设置 PWM 模式下的激光功率，对应 cmd_set_laser_pwm_power。
    virtual terra_status_t setLaserPwmPower(int power) = 0;
    // 设置PWM频率，对应cmd_set_laser_frequency。
    virtual terra_status_t setLaserPwmFrequency(int frequency) = 0;
    // 设置 PWM 模式下的激光电流，对应 cmd_set_pwm_current。
    virtual terra_status_t setLaserPwmCurrent(int current) = 0;
    // 开启激光TEC，对应cmd_set_laser_tec_on。
    virtual terra_status_t setLaserTecOn() = 0;
    // 关闭激光TEC，对应cmd_set_laser_tec_off。
    virtual terra_status_t setLaserTecOff() = 0;
    // 设置激光TEC目标温度，对应cmd_set_laser_tec_temperature。
    virtual terra_status_t setLaserTecTemperature(int celsius) = 0;
    // 读取激光TEC当前温度，对应cmd_get_laser_status。
    virtual terra_status_t getLaserTecTemperature(float &celsius) const = 0;
    /**
     * @brief 获取激光器功率校正系数。
     *
     * @param coeffs [out] 四个整数校正系数。
     * @return TERRA_OK 表示成功。
     */
    virtual terra_status_t getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs) = 0;

    /**
     * @brief 设置激光器功率校正系数。
     *
     * @param coeffs [in] 四个取值范围为 0 至 9999 的整数校正系数。
     * @return TERRA_OK 表示成功。
     */
    virtual terra_status_t setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs) = 0;

    /**
     * @brief 读取激光器功率校正的四个定标功率锚点。
     *
     * 对应命令 05 30，设备返回 16 字节 ASCII，格式为 WWWWXXXXYYYYZZZZ。
     *
     * @param anchorsMw [out] 四个严格递增的定标功率锚点，单位毫瓦。
     * @return TERRA_OK 表示成功。
     */
    virtual terra_status_t getLaserPowerCalibrationAnchors(std::vector<int> &anchorsMw) = 0;

    /**
     * @brief 写入激光器功率校正的四个定标功率锚点。
     *
     * 对应命令 06 30，四个值各格式化为 4 位十进制零填充后按 16 字节下发，设备无返回。
     *
     * @param anchorsMw [in] 四个取值 1 至 9999 且严格递增的定标功率锚点，单位毫瓦。
     * @return TERRA_OK 表示成功。
     */
    virtual terra_status_t setLaserPowerCalibrationAnchors(const std::vector<int> &anchorsMw) = 0;

    /**
     * @brief 读取激光器状态及其原始响应。
     *
     * @param status [out] 解析后的激光器状态。
     * @param rawStatus [out] 设备返回的 16 字节原始状态数据。
     * @return TERRA_OK 表示成功。
     */
    virtual terra_status_t getLaserStatus(terra_laser_status_t &status, std::vector<uint8_t> &rawStatus) const = 0;

    /**
     * @brief 查询激光器制冷是否到位，使用状态响应中的制冷就绪标志。
     *
     * @param ready [out] 制冷到位时为 true，读取失败时为 false。
     * @return 设备状态读取结果。
     */
    virtual terra_status_t isLaserTecReady(bool &ready) const
    {
        ready = false;
        terra_laser_status_t status{};
        std::vector<uint8_t> rawStatus;
        const terra_status_t result = getLaserStatus(status, rawStatus);
        if (result == TERRA_OK)
        {
            ready = status.tec_ready_state == 1;
        }
        return result;
    }

};

} // namespace terra::driver
