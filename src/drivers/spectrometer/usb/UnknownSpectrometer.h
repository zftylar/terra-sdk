#pragma once

// 未识别 USB 型号使用的通用光谱仪驱动。

#include "../../execution/DeviceCommandExecutor.h"
#include "../../execution/DeviceOperationProxy.h"
#include <chrono>
#include "../../../core/ModelProfile.h"
#include "../../../transports/ITransport.hpp"
#include "../../interfaces/ISpectrometer.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

namespace terra::driver
{
class UnknownSpectrometer : public ISpectrometer, public IDeviceOperationExecutor
{
  public:
    /**
     * @param modelProfile 型号配置（含像素数、位数、SN等）
     * @param configurationOnly 是否仅允许工厂参数配置。
     * @param transport    USB 传输层
     */
    UnknownSpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile,
                        const std::shared_ptr<transport::ITransport> &transport, bool configurationOnly = false);

    ~UnknownSpectrometer() override;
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
        return configurationOnly_ ? 0 : caps_;
    }
    int pixelCount() const
    {
        return hasRecognizedSpectrometerProfile() ? profile_->pixelCount : 0;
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
    terra_status_t getBadPixels(std::vector<int> &pixels) override;

    // 设置坏像素位置。
    terra_status_t setBadPixels(const std::vector<int> &pixels) override;

    // 设置主板电源状态。
    terra_status_t setMotherboardPower(bool enabled) override;
    // 获取主板电源状态。
    terra_status_t getMotherboardPowerState(bool &enabled) override;
    // 获取非线性校正阶数。
    terra_status_t getNonlinearCalibrationOrder(int &order) override;
    // 设置非线性校正阶数。
    terra_status_t setNonlinearCalibrationOrder(int order) override;
    // 获取激光功率校正系数。
    terra_status_t getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs) override;
    // 设置激光功率校正系数。
    terra_status_t setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs) override;
    // 获取Y轴校正系数。
    terra_status_t getYAxisCalibrationCoefficient(std::vector<double> &coeffs) override;
    // 设置Y轴校正系数。
    terra_status_t setYAxisCalibrationCoefficient(const std::vector<double> &coeffs) override;
    // 获取光谱反转配置。
    terra_status_t getSpectrumInversion(bool &inverted) override;
    // 设置光谱反转配置。
    terra_status_t setSpectrumInversion(bool inverted) override;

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

    terra_status_t setTriggerDelayTime(double delayTime) override;

    terra_status_t getTriggerDelayTime(double &delayTime) override;

    terra_status_t setLampEnable(bool enable) override;

    terra_status_t setLampDelayTime(double delayTime) override;

    terra_status_t getLampDelayTime(double &delayTime) override;

    terra_status_t setLampInterval(double interval) override;

    terra_status_t getLampInterval(double &interval) override;

    terra_status_t setLampWidth(double width) override;

    terra_status_t getLampWidth(double &width) override;

    // ---- ISpectrometer: CCD/TEC ----
    terra_status_t setCcdTecEnable(const bool &isOn) override;

    terra_status_t setCcdTecTemperature(const int &temperature) override;

    terra_status_t getCcdTecState(std::vector<uint8_t> &state) override;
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

  private:
    std::atomic<bool> stopRequested_{false}; // 中断外触发等待，避免停止任务被采集任务阻塞。
    int triggerMode_ = 0; // 最近成功下发的触发模式，0 为内触发。
    // 按通用协议等待外触发光谱就绪，支持停止和关闭。
    terra_status_t waitForSpectrumReady();

    bool configurationOnly_ = false; // 工厂配置连接禁止型号初始化和采谱能力启用。
    // 读取未知型号可识别的初始化参数；仅序列号读取失败会阻止设备打开。
    terra_status_t initializeDevice();
    // 开启通用USB光谱仪主板并通过D1状态确认主板已经就绪。
    terra_status_t initMotherboardPower();
    // 根据设备序列号匹配型号配置，并保留扫描阶段获取的USB标识。
    void applyModelProfileForSerialNumber(const std::string &serialNumber);
    // 判断当前配置是否来自已识别的光谱仪型号。
    bool hasRecognizedSpectrometerProfile() const;

    std::shared_ptr<core::ModelProfile> profile_;
    std::shared_ptr<transport::ITransport> transport_;

    // 通用USB光谱仪默认开放标准协议能力，型号参数由序列号匹配的配置提供。
    terra_capability_t caps_ = TERRA_CAP_BOARD_POWER | TERRA_CAP_TRIGGER | TERRA_CAP_CCD_TEC | TERRA_CAP_FRAME_BUFFER;

    // 标识当前设备是否已通过序列号匹配到光谱仪型号配置。
    bool usesModelConfig_ = false;

    // 缓存最近一次成功设置的积分时间，供未知型号的基础参数查询使用。
    double integrationTimeMs_ = 0.0;
    // 标记积分时间缓存是否有效。
    bool hasIntegrationTimeMs_ = false;
    // 缓存设备光谱反转状态，用于单帧数据解析。
    bool spectrumInverted_ = false;

    // 缓存软件平均次数；未知型号不假定设备具备平均次数设置命令。
    int averageTimes_ = 1;
    std::atomic<bool> opened_{false}; // 设备打开状态。
    std::atomic<bool> closing_{false}; // 正在关闭设备，拒绝新命令。

    // 缓存根据设备校正系数计算出的波长轴。
    std::vector<double> wavelengths_;
    // 缓存根据拉曼位移系数或激发波长计算出的波数轴。
    std::vector<double> wavenumbers_;
    // 缓存设备读取到的波长校正系数。
    std::vector<double> wavelengthCoefficients_;
    // 缓存设备读取到的拉曼位移校正系数。
    std::vector<double> ramanShiftCoefficients_;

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

};
} // namespace terra::driver
