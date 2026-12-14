#pragma once

#include "ISpectrometer.hpp"
#include <array>

namespace terra::driver
{
/**
 * 拉曼一体机接口。
 *
 * 拉曼设备在同一个物理连接中同时提供光谱仪与激光器能力；派生类必须保证全部命令
 * 在同一设备工作线程中串行执行。
 */
class IRaman : public virtual ISpectrometer
{
  public:
    virtual ~IRaman() = default;

    // 设置拉曼扫描电机启停状态。
    virtual terra_status_t setRamanScanEnabled(bool enabled) = 0;
    // 获取电池温度，单位为摄氏度。
    virtual terra_status_t getBatteryTemperature(double &temperature) = 0;
    // 获取电池电压协议原始字节，避免在未确认字节序前错误换算。
    virtual terra_status_t getBatteryVoltage(std::array<uint8_t, 2> &voltage) = 0;
    // 获取电池信息协议原始字节，字段含义与固件版本相关。
    virtual terra_status_t getBatteryInfo(std::array<uint8_t, 3> &info) = 0;
    // 获取PMIC寄存器状态协议原始字节。
    virtual terra_status_t getPmicRegisterStatus(std::array<uint8_t, 2> &status) = 0;
    // 判断PMIC通信状态是否为协议定义的正常值0000或0080。
    virtual terra_status_t isPmicCommunicationNormal(bool &normal) = 0;
    // 查询CCD TEC是否已达到稳定状态。
    virtual terra_status_t isCcdTecReady(bool &ready) = 0;
    // 获取拉曼位移gap，保留设备返回的小数精度。
    virtual terra_status_t getRamanShiftGap(double &gap) = 0;
    // 设置拉曼位移gap，设备以ASCII数值格式保存。
    virtual terra_status_t setRamanShiftGap(double gap) = 0;

    /***********激光器**************/
    // 设置激光电源、LD和TEC的全部开关，对应cmd_set_laser_all_on/off。
    virtual terra_status_t setLaserAllEnabled(bool enabled) = 0;
    // 设置激光电源开关，对应cmd_set_laser_power_on/off。
    virtual terra_status_t setLaserPowerEnabled(bool enabled) = 0;
    // 发射激光，对应cmd_set_laser_on。
    virtual terra_status_t startLaserEmission() = 0;
    // 停止激光发射，对应cmd_set_laser_off。
    virtual terra_status_t stopLaserEmission() = 0;
    // 设置激光功率，对应cmd_set_laser_power。
    virtual terra_status_t setLaserPower(int power) = 0;
    // 直接设置PWM功率等级，对应cmd_set_laser_pwm_power；参数范围由设备实现限幅。
    virtual terra_status_t setLaserPwmPower(int power) = 0;
    // 读取设备可报告的激光功率。
    virtual terra_status_t getLaserPower(int &power) const = 0;
    // 获取型号声明的最大激光功率。
    virtual terra_status_t getMaxLaserPower(int &power) const = 0;
    // 设置激光TEC开关，对应cmd_set_laser_tec_on/off。
    virtual terra_status_t setLaserTecEnabled(bool enabled) = 0;
    // 设置激光TEC目标温度，对应cmd_set_laser_tec_temperature。
    virtual terra_status_t setLaserTecTemperature(int celsius) = 0;
    // 读取激光TEC当前温度，对应cmd_get_laser_status。
    virtual terra_status_t getLaserTecTemperature(float &celsius) const = 0;
    // 获取激光状态原始16字节，对应cmd_get_laser_status。
    virtual terra_status_t getLaserStatus(std::vector<uint8_t> &status) = 0;
    // 查询激光TEC是否到位，对应cmd_check_laser_tec_status。
    virtual terra_status_t isLaserTecReady(bool &ready) const = 0;
};

} // namespace terra::driver
