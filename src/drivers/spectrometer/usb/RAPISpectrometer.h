// src/drivers/spectrometer/usb/RAPISpectrometer.h
#pragma once

#include "../../execution/DeviceCommandExecutor.h"
#include "../../execution/DeviceOperationProxy.h"
#include <chrono>
#include "../../../../include/terra/terra_export.h"
#include "../../../core/ModelProfile.h"
#include "../../../transports/usb/IUsbTransport.hpp"
#include "../../interfaces/ISpectrometer.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace terra::driver
{
class TERRA_API RAPISpectrometer : public virtual ISpectrometer, public IDeviceOperationExecutor
{
  public:
    /**
     * @param modelProfile 型号配置（含像素数、位数、SN等）
     * @param transport    USB 传输层
*/
    RAPISpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile, const std::shared_ptr<transport::IUsbTransport> &transport);

    ~RAPISpectrometer() override;
    /** @brief 获取设备独立命令队列。 */
    DeviceCommandExecutor &deviceOperationExecutor() override
    {
        return commandExecutor_;
    }

    // ---- 生命周期 ----
    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;

    // ---- 基础信息 ----
    terra_status_t getSerialNumber(std::string &sn) override;
    terra_status_t setSerialNumber(const std::string &sn) override;
    terra_status_t getFirmwareVersion(std::string &ver) override;
    terra_status_t setFirmwareVersion(const std::string &ver) override;
    terra_status_t getFpgaVersion(std::string &ver) override;

    terra_device_type_t deviceType() const override
    {
        return TERRA_DEV_SPECTROMETER_USB;
    }
    terra_capability_t capabilities() const override
    {
        return TERRA_CAP_BOARD_POWER | TERRA_CAP_TRIGGER;
    }

    int pixelCount() const
    {
        return profile_->pixelCount;
    }

    // ---- 积分参数 ----
    terra_status_t setIntegrationTime(double ms) override;
    terra_status_t getIntegrationTime(double &ms) override;
    terra_status_t getMinMaxIntegrationTime(double &min, double &max) const override;
    terra_status_t setAverageTimes(int times) override;
    terra_status_t setTriggerMode(int mode) override;

    // ---- 波长轴 ----
    terra_status_t getWavelengths(std::vector<double> &wavelengths) override;
    terra_status_t getWavenumbers(std::vector<double> &wavenumbers) override;

    // ---- 采谱 ----
    terra_status_t getSpectrum(std::vector<double> &spectrum) override;
    // 清理当前单帧缓存。
    terra_status_t clearFrameBuffer() override;
    // 读取当前单帧缓存并以二维帧数组返回。
    terra_status_t getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck) override;
    // 查询当前积分是否完成，完成后才允许发送0x09读取光谱。
    terra_status_t isSpectrumReady(bool &ready) override;

    /** Turns the spectrometer motherboard power on or off. */
    terra_status_t setMotherboardPower(bool enabled) override;

    /** Reads whether the spectrometer motherboard reports an enabled state. */
    terra_status_t getMotherboardPowerState(bool &enabled) override;

    /** Reads the configured nonlinear-calibration polynomial order. */
    terra_status_t getNonlinearCalibrationOrder(int &order) override;

    /** Writes the nonlinear-calibration polynomial order. */
    terra_status_t setNonlinearCalibrationOrder(int order) override;

    /** Reads the four laser-power calibration values stored by the spectrometer. */
    terra_status_t getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs) override;

    /** Writes four laser-power calibration values to the spectrometer. */
    terra_status_t setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs) override;

    /** Reads the five Y-axis calibration coefficients. */
    terra_status_t getYAxisCalibrationCoefficient(std::vector<double> &coeffs) override;

    /** Writes the five Y-axis calibration coefficients. */
    terra_status_t setYAxisCalibrationCoefficient(const std::vector<double> &coeffs) override;

    /** Reads the spectrum-inversion configuration flag. */
    terra_status_t getSpectrumInversion(bool &inverted) override;

    /** Writes the spectrum-inversion configuration flag. */
    terra_status_t setSpectrumInversion(bool inverted) override;

    // ---- 连续采谱 ----
    terra_status_t startSpectrumStreaming(const SpectrumCallback &cb) override;
    terra_status_t stopSpectrumStreaming() override;
    /**
     * @brief 获取连续采集状态快照。
     * @param status [out] 当前采集状态。
     * @return 查询结果。
     */
    terra_status_t getSpectrumStreamStatus(terra_spectrum_stream_status_t &status) override;

    // ---- 校准系数 ----
    /**
     * @brief 读取指定组四个波长校准系数，不切换活动组。
     * @param groupId 组号 0、1、2。
     * @param coeffs 输出系数。
     */
    terra_status_t getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs) override;

    /**
     * @brief 写入指定组四个波长校准系数。
     * @param groupId 组号 0、1、2。
     * @param coeffs 输入系数。
     */
    terra_status_t setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs) override;

    /**
     * @brief 切换当前连接用于波长计算的系数组，不写设备。
     * @param groupId 组号 0、1、2。
     */
    terra_status_t setActiveWavelengthCalicoeff(int groupId) override;

    terra_status_t getWavelengthCalibrationCoefficient(std::vector<double> &coeffs) override;
    terra_status_t setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs) override;

    terra_status_t getNonlinearCalibrationCoefficient(std::vector<double> &coeffs) override;
    terra_status_t setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs) override;

    terra_status_t getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs) override;
    terra_status_t setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs) override;
    // 获取设备保存的拉曼位移偏移量。
    terra_status_t getRamanShiftGap(int &gap) override;
    // 设置设备保存的拉曼位移偏移量。
    terra_status_t setRamanShiftGap(int gap) override;

    // 获取坏像素位置。
    // 读取设备保存的杂散光点位，使用05 31命令。
    terra_status_t getStrayLightPoints(std::vector<int> &points) override;
    // 写入最多四个一起始杂散光点位，使用06 31命令。
    terra_status_t setStrayLightPoints(const std::vector<int> &points) override;
    terra_status_t getBadPixels(std::vector<int> &pixels) override;
    // 设置坏像素位置。
    terra_status_t setBadPixels(const std::vector<int> &pixels) override;

    // ---- IDevice: excited wavelength ----
    terra_status_t getExcitedWaveLength(std::string &excitedWaveLength) override;
    terra_status_t setExcitedWaveLength(const std::string &excitedWaveLength) override;

    // ---- ISpectrometer: 基本信息 ----
    terra_status_t getIntegrationRatio(double &ratio) const override;
    terra_status_t getMinReadDataTime(double &ms) const override;
    terra_status_t getMaxIntensity(double &intensity) const override;
    terra_status_t getPixelCount(int &pixelCount) const override;

    terra_status_t getSlit(std::string &slit) override;
    terra_status_t setSlit(const std::string &slit) override;

    terra_status_t isSupportMotherboardControl(bool &isSupport) override;
    terra_status_t setSupportMotherboardControl(bool isSupport) override;

    // ---- ISpectrometer: 触发/灯控制 ----
    terra_status_t setTriggerDelayEnable(bool enable) override;
    // RAPI设备不支持设置触发延迟时间。
    terra_status_t setTriggerDelayTime(double delayTime) override;
    // RAPI设备不支持读取触发延迟时间。
    terra_status_t getTriggerDelayTime(double &delayTime) override;

    // RAPI设备不支持灯控功能。
    terra_status_t setLampEnable(bool enable) override;
    // RAPI设备不支持灯控功能。
    terra_status_t setLampDelayTime(double delayTime) override;
    // RAPI设备不支持读取灯延迟时间。
    terra_status_t getLampDelayTime(double &delayTime) override;
    // RAPI设备不支持灯控功能。
    terra_status_t setLampInterval(double interval) override;
    // RAPI设备不支持读取灯间隔时间。
    terra_status_t getLampInterval(double &interval) override;
    // RAPI设备不支持灯控功能。
    terra_status_t setLampWidth(double width) override;
    // RAPI设备不支持读取灯宽度时间。
    terra_status_t getLampWidth(double &width) override;

    // ---- ISpectrometer: CCD/TEC ----
    // RAPI设备不支持CCD TEC控制。
    terra_status_t setCcdTecEnable(const bool &isOn) override;
    // RAPI设备不支持CCD TEC控制。
    terra_status_t setCcdTecTemperature(const int &temperature) override;
    // RAPI设备不支持读取CCD TEC状态。
    terra_status_t getCcdTecState(std::vector<uint8_t> &state) override;
    // RAPI设备不支持读取CCD TEC温度。
    terra_status_t getCcdTecTemperature(float &temperature) override;

    terra_status_t getCCDModel(std::string &model) const override;
    terra_status_t setCCDModel(const std::string &model) const override;

    terra_status_t setCCDFrequency(const std::string &frequency) const override;
    terra_status_t getCCDFrequency(std::string &frequency) const override;

    terra_status_t setCCDAdcBits(const int &adcBits) const override;
    terra_status_t getCCDAdcBits(int &adcBits) const override;

    // ---- ISpectrometer: 原始 IO ----
    terra_status_t universalWrite(const std::vector<uint8_t> &data) override;
    terra_status_t universalRead(std::vector<uint8_t> &buf) override;

    // 将扩展设备命令投递到本设备唯一的USB工作线程执行，供拉曼一体机组合驱动复用。
    terra_status_t executeDeviceCommand(const std::function<terra_status_t()> &command) const;
    // 在设备工作线程中发送USB命令，供拉曼一体机组合驱动复用。
    terra_status_t writeUsbCommand(const std::vector<uint8_t> &command) const;
    // 在设备工作线程中执行命令-响应传输，供拉曼一体机组合驱动复用。
    terra_status_t transferUsbCommand(const std::vector<uint8_t> &command, std::vector<uint8_t> &response,
                                      int expectedResponseLength) const;
    // 在设备工作线程中执行EP0读取，供拉曼一体机组合驱动复用。
    terra_status_t readUsbControl(uint8_t request, std::vector<uint8_t> &response) const;
    // 返回当前USB连接是否已经打开。
    bool isUsbDeviceOpen() const;
    // 返回型号配置，供一体化拉曼型号读取固定参数。
    const std::shared_ptr<core::ModelProfile> &modelProfile() const;

  private:
    // 旧版 FPGA 在自由运行模式下设置积分时间前复位 CCD，不更新缓存参数。
    terra_status_t resetCcdState();

    bool needsCcdReset_ = false; // FPGA 2.1.0 及更早版本需要复位 CCD。
    std::atomic<bool> stopRequested_{false}; // 中断外触发等待，避免停止任务被采集任务阻塞。
    int triggerMode_ = 0; // 最近成功下发的触发模式，0 为内触发。

    // 读取设备初始化参数；仅序列号读取失败会阻止设备打开。
    terra_status_t initializeDevice();
    // 开启RAPI主板并通过D1状态确认主板已经就绪。
    terra_status_t initMotherboardPower();

    std::shared_ptr<core::ModelProfile> profile_;
    std::shared_ptr<transport::IUsbTransport> transport_;

    // 保存USB光谱仪默认支持的主板电源、CCD温控、触发和帧缓存能力。
    terra_capability_t caps_ = TERRA_CAP_BOARD_POWER | TERRA_CAP_CCD_TEC | TERRA_CAP_TRIGGER | TERRA_CAP_FRAME_BUFFER;
    std::atomic<bool> opened_{false}; // 设备打开状态。
    std::atomic<bool> closing_{false}; // 正在关闭设备，拒绝新命令。
    // 平均采集次数。
    int averageTimes = 0;
    // 缓存最近一次成功设置或读取的实际积分时间，单位毫秒，用于采谱就绪超时计算。
    double integrationTimeMs_ = 0.0;
    // 标记积分时间缓存是否已由设备实际值初始化。
    bool hasIntegrationTimeMs_ = false;
    //固件版本
    std::string firmwareVersion;

    /** Cached spectrum-inversion state used while decoding acquired pixels. */
    bool spectrumInverted_ = false;

    // 缓存用于生成波长轴的设备波长校正系数。
    std::vector<double> wavelengthCoefficients_;
    // 缓存用于生成拉曼位移轴的设备拉曼位移校正系数。
    std::vector<double> ramanShiftCoefficients_;
    // 缓存波长轴，避免重复读取校正系数和重复计算。
    std::vector<double> wavelengths_;
    // 缓存拉曼位移轴，避免重复读取激发波长和重复计算。
    std::vector<double> wavenumbers_;

    // 连续采谱
    std::atomic<bool> streamRunning_{false};
    SpectrumCallback streamCallback_;
    std::mutex cbMutex_;
    std::condition_variable callbackCondition_; // 唤醒用户回调分发线程。
    std::deque<std::vector<double>> callbackEvents_; // 待执行的光谱回调数据。
    std::thread callbackThread_; // 用户回调分发线程。
    bool callbackActive_ = false; // 是否有回调正在执行。
    bool streamStopping_ = false; // 是否等待流停止。
    unsigned int streamStopWaiters_ = 0; // 等待停止的调用数量。
    size_t droppedCallbackFrames_ = 0; // 当前采集丢弃的回调帧数。
    terra_status_t streamLastError_ = TERRA_OK; // 当前采集的终止错误。
    std::chrono::steady_clock::time_point lastDropWarning_; // 最近一次丢帧警告时间。
    std::mutex closeMutex_; // 串行化关闭设备。
    bool callbackStopping_ = false; // 回调线程退出标志。
    mutable DeviceCommandExecutor commandExecutor_{128}; // 单设备命令工作队列。
    std::recursive_mutex deviceMutex_; // 保护设备工作线程内的传输事务。

    // 在设备工作线程中获取一帧光谱并投递回调。
    terra_status_t acquireStreamingSpectrum();
    // 启动、停止和执行用户回调分发。
    void startCallbackDispatcher();
    void stopCallbackDispatcher();
    void callbackLoop();
    //固件版本是否支持
    bool isFirmwareSupportsControl();

    /** Reads and decodes one or more little-endian 16-bit spectrum frames. */
    terra_status_t readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra);
    // 根据缓存的实际积分时间等待光谱就绪，超时时间为积分时间的三倍且最少3毫秒。
    terra_status_t waitForSpectrumReady();
};

} // namespace terra::driver
