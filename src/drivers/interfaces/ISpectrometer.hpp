#pragma once
#include "IDevice.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <mutex>
#include <string>
#include "WavelengthGroups.hpp"
#include "../../utils/Logger.h"

namespace terra::driver
{
/**
 * 光谱仪驱动接口
 */
class ISpectrometer : public virtual IDevice
{
  public:
    virtual ~ISpectrometer() = default;

    // ---- 基本信息 ----
    virtual terra_status_t getMinMaxIntegrationTime(double &minValue, double &maxValue) const = 0;
    virtual terra_status_t getIntegrationRatio(double &ratio) const = 0;
    virtual terra_status_t getMinReadDataTime(double &ms) const = 0;
    virtual terra_status_t getMaxIntensity(double &intensity) const = 0;
    virtual terra_status_t getPixelCount(int &pixelCount) const = 0; //像素数
    virtual terra_status_t getSlit(std::string &slit) = 0;
    virtual terra_status_t setSlit(const std::string &slit) = 0;
    virtual terra_status_t isSupportMotherboardControl(bool &isSupport) = 0; //主板控制
    virtual terra_status_t setSupportMotherboardControl(bool isSupport) = 0;

    /**
     * @brief 获取拉曼位移偏移量。
     *
     * @param gap [out] 设备保存的拉曼位移偏移量。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t getRamanShiftGap(int &gap)
    {
        (void)gap;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief 设置拉曼位移偏移量。
     *
     * @param gap [in] 要写入设备的拉曼位移偏移量。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t setRamanShiftGap(int gap)
    {
        (void)gap;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 重建当前设备的 TCP 控制会话。
     * @return 不支持重连的驱动返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t reconnectTcp()
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 立即发送一次全零心跳并校验回显。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    virtual terra_status_t heartbeat()
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 设置设备心跳使能并同步启动或停止 SDK 定时发送。
     * @param enabled 传 1 开启，0 关闭。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    virtual terra_status_t setHeartbeatEnabled(int enabled)
    {
        (void)enabled;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 设置设备端心跳超时时间。
     * @param seconds 超时秒数，范围 5 至 65535。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    virtual terra_status_t setHeartbeatTimeout(int seconds)
    {
        (void)seconds;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 读取设备当前的心跳配置。
     * @param enabled 输出使能状态，1 开启，0 关闭。
     * @param seconds 输出设备超时秒数。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    virtual terra_status_t getHeartbeatConfig(int *enabled, int *seconds)
    {
        (void)enabled;
        (void)seconds;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 查询 SDK 心跳状态，不发送网络请求。
     * @param status 输出定时发送状态及最近错误。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    virtual terra_status_t getHeartbeatStatus(terra_heartbeat_status_t *status)
    {
        (void)status;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    // ---- 采集参数 ----
    virtual terra_status_t setIntegrationTime(double ms) = 0;
    virtual terra_status_t getIntegrationTime(double &ms) = 0;
    virtual terra_status_t setAverageTimes(int times) = 0;
    //外触发
    virtual terra_status_t setTriggerMode(int mode) = 0;
    virtual terra_status_t setTriggerDelayEnable(bool enable) = 0;
    virtual terra_status_t setTriggerDelayTime(double delayTime) = 0;
    virtual terra_status_t getTriggerDelayTime(double &delayTime) = 0;
    virtual terra_status_t setLampEnable(bool enable) = 0;
    virtual terra_status_t setLampDelayTime(double delayTime) = 0;
    virtual terra_status_t getLampDelayTime(double &delayTime) = 0;
    virtual terra_status_t setLampInterval(double interval) = 0;
    virtual terra_status_t getLampInterval(double &interval) = 0;
    virtual terra_status_t setLampWidth(double width) = 0;
    virtual terra_status_t getLampWidth(double &width) = 0;

    // ---- 波长轴 ----
    virtual terra_status_t getWavelengths(std::vector<double> &wavelengths) = 0;
    virtual terra_status_t getWavenumbers(std::vector<double> &wavenumbers) = 0;

    // ---- 采谱 ----
    virtual terra_status_t getSpectrum(std::vector<double> &spectrum) = 0;
    /**
     * @brief 清理当前待读取的光谱帧。
     *
     * @return TERRA_OK 表示成功；设备不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t clearFrameBuffer() = 0;
    /**
     * @brief 获取当前可读取的光谱帧集合；单帧设备返回仅包含一帧的二维数组。
     *
     * @param spectra [out] 按帧组织的光谱二维数组。
     * @param autoCheck [in] 为 true 时先等待光谱就绪。
     * @return TERRA_OK 表示成功；设备不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck) = 0;
    // 查询当前是否已有一帧光谱可读取；查询成功时通过ready返回就绪状态。
    virtual terra_status_t isSpectrumReady(bool &ready)
    {
        ready = false;
        return TERRA_ERR_NOT_SUPPORTED;
    }
    // 设置光谱仪主板电源状态。
    virtual terra_status_t setMotherboardPower(bool enabled) = 0;
    // 获取光谱仪主板电源状态。
    virtual terra_status_t getMotherboardPowerState(bool &enabled) = 0;

    // ---- 连续采谱 ----
    using SpectrumCallback = std::function<void(const std::vector<double> &)>;
    virtual terra_status_t startSpectrumStreaming(const SpectrumCallback &cb) = 0;
    virtual terra_status_t stopSpectrumStreaming() = 0;

    /**
     * @brief 获取连续采集状态快照。
     * @param status [out] 连续采集状态。
     * @return 成功或设备不支持的状态码。
     */
    virtual terra_status_t getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
    {
        (void)status;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    // ---- 校准系数 ----
    virtual terra_status_t getWavelengthCalibrationCoefficient(std::vector<double> &coeffs) = 0;
    virtual terra_status_t setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs) = 0;

    /**
     * @brief 读取指定组的四个波长校准系数，不改变当前组。
     * @param groupId 组号 0、1、2。
     * @param coeffs 输出系数。
     */
    virtual terra_status_t getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs) = 0;

    /**
     * @brief 写入指定组的四个波长校准系数。
     * @param groupId 组号 0、1、2。
     * @param coeffs 输入系数。
     */
    virtual terra_status_t setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs) = 0;

    /**
     * @brief 指定用于计算波长轴的组，仅改变当前连接的运行状态。
     * @param groupId 组号 0、1、2。
     */
    virtual terra_status_t setActiveWavelengthCalicoeff(int groupId) = 0;

  protected:
    // 当前连接使用的系数组，默认第一组。
    int activeWavelengthGroup_ = 0;
    // 保证切组、系数读写与轴缓存访问一致。
    std::recursive_mutex wavelengthGroupMutex_;

  public:

    virtual terra_status_t getNonlinearCalibrationCoefficient(std::vector<double> &coeffs) = 0;
    virtual terra_status_t setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs) = 0;

    virtual terra_status_t getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs) = 0;
    virtual terra_status_t setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs) = 0;

    // 获取非线性校正多项式阶数。
    virtual terra_status_t getNonlinearCalibrationOrder(int &order) = 0;
    // 设置非线性校正多项式阶数。
    virtual terra_status_t setNonlinearCalibrationOrder(int order) = 0;

    // 获取激光功率校正系数。
    virtual terra_status_t getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs) = 0;
    // 设置激光功率校正系数。
    virtual terra_status_t setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs) = 0;

    // 获取Y轴校正系数。
    virtual terra_status_t getYAxisCalibrationCoefficient(std::vector<double> &coeffs) = 0;
    // 设置Y轴校正系数。
    virtual terra_status_t setYAxisCalibrationCoefficient(const std::vector<double> &coeffs) = 0;

    // 获取光谱反转配置。
    virtual terra_status_t getSpectrumInversion(bool &inverted) = 0;
    // 设置光谱反转配置。
    virtual terra_status_t setSpectrumInversion(bool inverted) = 0;

    // 获取坏像素位置。
    /**
     * @brief
     * 读取设备保存的一起始杂散光点位。
     * @param points 输出点位，最多四个。
     * @return 协议或设备状态。
     */
    virtual terra_status_t getStrayLightPoints(std::vector<int> &points)
    {
        points.clear();
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief
     * 写入一起始杂散光点位。
     * @param points 输入点位，空列表清除。
     * @return 协议或设备状态。
     */
    virtual terra_status_t setStrayLightPoints(const std::vector<int> &points)
    {
        (void)points;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    virtual terra_status_t getBadPixels(std::vector<int> &pixels) = 0;
    /** 驱动已在自身处理链路校正坏点时返回 true。 */
    virtual bool correctsBadPixelsInternally() const
    {
        return false;
    }
    // 设置坏像素位置。
    virtual terra_status_t setBadPixels(const std::vector<int> &pixels) = 0;

    // ---- CCD ----
    virtual terra_status_t setCcdTecEnable(const bool &isOn) = 0;
    virtual terra_status_t setCcdTecTemperature(const int &temperature) = 0;
    virtual terra_status_t getCcdTecState(std::vector<uint8_t> &state) = 0;
    // 获取 CCD TEC 当前温度，单位为摄氏度。
    virtual terra_status_t getCcdTecTemperature(float &temperature) = 0;
    virtual terra_status_t getCCDModel(std::string &model) const = 0;
    virtual terra_status_t setCCDModel(const std::string &model) const = 0;
    virtual terra_status_t setCCDFrequency(const std::string &frequency) const = 0;
    virtual terra_status_t getCCDFrequency(std::string &frequency) const = 0;
    virtual terra_status_t setCCDAdcBits(const int &adcBits) const = 0;
    virtual terra_status_t getCCDAdcBits(int &adcBits) const = 0;

    // ---- 原始 IO ----
    virtual terra_status_t universalWrite(const std::vector<uint8_t> &data) = 0;
    virtual terra_status_t universalRead(std::vector<uint8_t> &buf) = 0;

  protected:
    // 非线性校正系数个数，与 0x05 0x06 至 0x05 0x0D 共 8 条读取命令一一对应。
    static constexpr std::size_t kNonlinearCoefficientCount = 8;

    /**
     * @brief
     * 获取非线性校正系数的默认值，该值表示线性映射，等价于不做非线性校正。
     *
     * @return 恒为 [1,0,0,0,0,0,0,0] 的默认系数。
     */
    static const std::vector<double> &defaultNonlinearCoefficients()
    {
        static const std::vector<double> kDefaultCoeffs{1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return kDefaultCoeffs;
    }

    /**
     * @brief
     * 判断设备返回的非线性校正系数是否可用于校正计算。
     *
     * @param coeffs 设备返回的原始系数。
     * @return true 表示长度正确、全部为有限值、不是全零系数，也不是设备占位值 [1,1,0,0,0,0,0,0]。
     */
    static bool isValidNonlinearCoefficients(const std::vector<double> &coeffs)
    {
        if (coeffs.size() != kNonlinearCoefficientCount)
        {
            return false;
        }
        const bool allFinite = std::all_of(coeffs.begin(), coeffs.end(), [](double value) { return std::isfinite(value); });
        if (!allFinite)
        {
            return false;
        }
        const bool allZero = std::all_of(coeffs.begin(), coeffs.end(), [](double value) { return value == 0.0; });
        if (allZero)
        {
            return false;
        }
        static const std::vector<double> kPlaceholderCoeffs{1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        return coeffs != kPlaceholderCoeffs;
    }

    /**
     * @brief
     * 按设备读取结果输出非线性校正系数，读取失败或数据无效时回退默认值并记录告警日志。
     *
     * @param source 日志中的设备类名，用于区分不同型号。
     * @param readStatus 本次读取设备的状态码。
     * @param rawCoeffs 设备返回的原始系数。
     * @param coeffs 输出系数；读取失败或数据无效时为默认值。
     */
    static void applyNonlinearCoefficients(const char *source, terra_status_t readStatus,
                                           const std::vector<double> &rawCoeffs, std::vector<double> &coeffs)
    {
        if (readStatus == TERRA_OK && isValidNonlinearCoefficients(rawCoeffs))
        {
            coeffs = rawCoeffs;
            return;
        }
        logging::warn(source,
                      "nonlinear calibration coefficient invalid, use default; status=" + std::to_string(readStatus));
        coeffs = defaultNonlinearCoefficients();
    }

    /**
     * 根据 CCD TEC 状态响应的前三字节解析当前温度。
     * 第一个字节为符号位，第二个字节为整数部分，第三个字节为小数部分。
     */
    static terra_status_t decodeCcdTecTemperature(const std::vector<uint8_t> &state, float &temperature)
    {
        if (state.size() < 3)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        if (state[0] != 0x00 && state[0] != 0x01)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        uint8_t fractionalDigits = state[2];
        float divisor = 10.0F;
        while (fractionalDigits >= 10)
        {
            divisor *= 10.0F;
            fractionalDigits = static_cast<uint8_t>(fractionalDigits / 10);
        }

        const float magnitude =
            static_cast<float>(state[1]) + static_cast<float>(state[2]) / divisor;
        temperature = state[0] == 0x01 ? -magnitude : magnitude;
        return TERRA_OK;
    }
};

} // namespace terra::driver
