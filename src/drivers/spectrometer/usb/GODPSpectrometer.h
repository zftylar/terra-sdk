// src/drivers/spectrometer/usb/GODPSpectrometer.h
#pragma once
#include "../../../../include/terra/terra_export.h"
#include "../../../core/ModelProfile.h"
#include "../../execution/DeviceCommandExecutor.h"
#include "../../execution/DeviceOperationProxy.h"
#include <chrono>
#include "../../../transports/usb/IUsbTransport.hpp"
#include "../../interfaces/IBufferedSpectrometer.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace terra
{
namespace driver
{
class TERRA_API GODPSpectrometer : public IBufferedSpectrometer, public IDeviceOperationExecutor
{
  public:
    /**
     * @param modelProfile 型号配置（含像素数、位数、SN等）
     * @param transport    USB 传输层
*/
    GODPSpectrometer(const std::shared_ptr<core::ModelProfile> &modelProfile, const std::shared_ptr<transport::IUsbTransport> &transport);

    ~GODPSpectrometer() override;
    /** @brief 获取本设备独立命令执行器。 */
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
    // 获取 ZYNQ 的 PS 与 PL 固件版本。
    terra_status_t getZynqFirmwareVersion(std::string &version) override;

    terra_device_type_t deviceType() const override
    {
        return TERRA_DEV_SPECTROMETER_USB;
    }
    terra_capability_t capabilities() const override
    {
        return TERRA_CAP_CCD_TEC | TERRA_CAP_TRIGGER | TERRA_CAP_FRAME_BUFFER;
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
    terra_status_t setFrameBufferNumber(int n) override;

    // ---- 波长轴 ----
    terra_status_t getWavelengths(std::vector<double> &wavelengths) override;
    terra_status_t getWavenumbers(std::vector<double> &wavenumbers) override;

    // ---- 采谱 ----
    terra_status_t getSpectrum(std::vector<double> &spectrum) override;
    // 清空设备中的光谱帧缓冲区。
    terra_status_t clearFrameBuffer() override;
    terra_status_t getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck) override;
    terra_status_t getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck) override;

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

    /** Reads frame-buffer completion and buffered-frame count. */
    terra_status_t checkFrameBuffer(bool &complete, int &frameCount) override;

    // ---- 连续采谱 ----
    terra_status_t startSpectrumStreaming(const SpectrumCallback &callback) override;
    terra_status_t stopSpectrumStreaming() override;
    /**
     * @brief 获取连续采集状态快照。
     * @param status [out] 状态快照。
     * @return 查询结果。
     */
    terra_status_t getSpectrumStreamStatus(terra_spectrum_stream_status_t &status) override;

    // 原子设置积分时间、平均次数、触发模式和帧缓存数。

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

  protected:
    // 获取当前型号配置，供具体型号实现采集格式差异。
    const std::shared_ptr<core::ModelProfile> &modelProfile() const
    {
        return profile_;
    }

    // 获取USB传输层，供具体型号实现专用数据读取流程。
    const std::shared_ptr<transport::IUsbTransport> &usbTransport() const
    {
        return transport_;
    }

    // 获取当前设备是否已经打开。
    bool isDeviceOpened() const
    {
        return opened_;
    }

    // 获取光谱反向配置。
    bool isSpectrumInverted() const
    {
        return spectrumInverted_;
    }

    /** 读取并解析一帧或多帧光谱，具体型号可覆盖其原始数据格式。 */
    virtual terra_status_t readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra);

    // 查询一次缓存就绪状态，不等待外部触发。
    terra_status_t isSpectrumReady(bool &ready) override;

  private:
    std::atomic<bool> stopRequested_{false}; // 中断外触发等待，避免停止任务被采集任务阻塞。

    // 对单帧光谱执行GODP相邻像素加权降噪。
    static void removeNoise(std::vector<double> &spectrum);

    // 发送GODP命令并读取EP1的10字节应答，校验指定长度的命令前缀。
    terra_status_t writeAndCheckResponse(const std::vector<uint8_t> &request, size_t prefixLength);

    // 读取设备初始化参数；仅序列号读取失败会阻止设备打开。
    terra_status_t initializeDevice();

    // 开启GODP主板并通过D1状态确认主板已经就绪。
    terra_status_t initMotherboardPower();

    // 等待设备帧缓存采集完成，超时时恢复缓存配置。
    terra_status_t waitForFrameBufferReady();

    // 在设备工作线程读取CCD TEC状态。
    terra_status_t readCcdTecStateFromDevice(std::vector<uint8_t> &state);

    // 使用设备坏像素列表对光谱中的异常像素进行相邻插值。
    void applyBadPixelCorrection(std::vector<double> &spectrum) const;
    /** GODP 采集链路在降噪前完成坏点校正。 */
    bool correctsBadPixelsInternally() const override
    {
        return true;
    }

    std::shared_ptr<core::ModelProfile> profile_;
    std::shared_ptr<transport::IUsbTransport> transport_;

    // 保存USB光谱仪默认支持的主板电源、CCD温控、触发和帧缓存能力。
    terra_capability_t caps_ = TERRA_CAP_BOARD_POWER | TERRA_CAP_CCD_TEC | TERRA_CAP_TRIGGER | TERRA_CAP_FRAME_BUFFER;
    // 标识USB设备是否已经打开。
    std::atomic<bool> opened_{false};
    // 标识设备正在关闭，阻止回调线程在关闭过程中继续提交命令。
    std::atomic<bool> closing_{false};
    //平均次数
    int averageTimes = 1;
    // 当前积分时间，单位为毫秒，用于计算缓存等待超时。
    double integrationTimeMs_ = 10.0;
    // 当前触发模式，0表示自由运行。
    int triggerMode_ = 0;
    //固件版本
    std::string firmwareVersion;
    //目标温度
    int targetTemperature = -10;

    /** Number of spectrum frames configured in the device frame buffer. */
    int frameBufferNumber_ = 1;

    /** Cached spectrum-inversion state used while decoding acquired pixels. */
    bool spectrumInverted_ = false;

    // 记录主板是否已由当前驱动开启，关闭设备时用于安全断电。
    bool motherboardPowered_ = false;

    // 缓存设备坏像素位置，采集后执行相邻像素修复。
    std::vector<int> badPixels_;

    // 缓存波长定标系数，避免每次生成坐标轴都访问USB。
    std::vector<double> wavelengthCoefficients_;

    // 缓存拉曼位移定标系数。
    std::vector<double> ramanShiftCoefficients_;

    // 缓存激发波长，单位为纳米。
    int excitedWaveLength_ = 0;

    // 缓存拉曼位移偏移量。
    double ramanShiftGap_ = 0.0;

    // 缓存波长
    std::vector<double> wavelengths_;
    std::vector<double> wavenumbers_;

    // 连续采谱
    std::atomic<bool> streamRunning_{false};
    std::vector<SpectrumFrameInfo> lastFrameInfos_; // 最近一次帧缓存读取解析出的逐帧信息。
    bool collectFrameInfo_ = false; // 当前帧缓存读取是否需要解析帧尾信息。
    SpectrumCallback streamCallback_;
    std::mutex cbMutex_;

    // 串行执行本设备全部硬件命令的工作线程和任务队列。
    mutable DeviceCommandExecutor commandExecutor_{128};

    // 使用独立回调线程和同一把锁保护流状态及回调队列。
    std::thread callbackThread_;
    std::condition_variable callbackCondition_;
    std::deque<std::vector<double>> callbackEvents_;
    bool callbackStopping_ = false; // 回调线程停止标志。
    bool callbackActive_ = false; // 是否有回调正在执行。
    bool streamStopping_ = false; // 是否等待流停止。
    unsigned int streamStopWaiters_ = 0; // 等待停止的调用数。
    size_t droppedCallbackFrames_ = 0; // 当前采集丢弃的帧数。
    terra_status_t streamLastError_ = TERRA_OK; // 当前采集的终止错误。
    std::chrono::steady_clock::time_point lastDropWarning_; // 最近丢帧警告时间。
    std::mutex closeMutex_; // 串行化设备关闭。

    // 保护复合设备操作。
    mutable std::recursive_mutex deviceMutex_;

    // 在设备工作线程中采集一条连续光谱并提交下一次采集任务。
    terra_status_t acquireStreamingSpectrum();
    // 在设备工作线程中按当前缓存帧数采集连续光谱。
    terra_status_t acquireStreamingSpectra(std::vector<std::vector<double>> &spectra);
    // 启动连续采集回调分发线程。
    void startCallbackDispatcher();
    // 停止连续采集回调分发线程。
    void stopCallbackDispatcher();
    // 从队列中取出光谱并调用用户回调。
    void callbackLoop();
    //固件版本是否支持
    bool isFirmwareSupportsControl();
};

} // namespace driver
} // namespace terra
