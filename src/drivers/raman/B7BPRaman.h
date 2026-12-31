#pragma once

#include "../execution/DeviceCommandExecutor.h"
#include "../execution/DeviceOperationProxy.h"
#include <chrono>
#include "../interfaces/IRaman.hpp"
#include "../../../include/terra/terra_export.h"
#include "../../core/ModelProfile.h"
#include "../../transports/usb/IUsbTransport.hpp"
#include <array>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

namespace terra::driver
{
/**
 * B7BP USB拉曼一体机驱动。
 *
 * B7BP独立实现单缓存采谱、唯一USB工作线程和拉曼激光控制。
 */
class TERRA_API B7BPRaman : public IRaman, public IDeviceOperationExecutor
{
  public:
    B7BPRaman(const std::shared_ptr<core::ModelProfile> &modelProfile,
              const std::shared_ptr<transport::IUsbTransport> &transport);
    ~B7BPRaman() override;
    /** @brief 获取本设备的命令执行器。 */
    DeviceCommandExecutor &deviceOperationExecutor() override
    {
        return commandExecutor_;
    }

    // ---- IDevice：光谱仪部分 ----
    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;
    terra_status_t getSerialNumber(std::string &sn) override;
    terra_status_t setSerialNumber(const std::string &sn) override;
    terra_status_t getFirmwareVersion(std::string &ver) override;
    terra_status_t setFirmwareVersion(const std::string &ver) override;
    terra_status_t getFpgaVersion(std::string &ver) override;
    terra_status_t getExcitedWaveLength(std::string &value) override;
    terra_status_t setExcitedWaveLength(const std::string &value) override;
    terra_device_type_t deviceType() const override
    {
        return TERRA_DEV_RAMAN_USB;
    }
    terra_capability_t capabilities() const override
    {
        return TERRA_CAP_BOARD_POWER | TERRA_CAP_CCD_TEC | TERRA_CAP_TRIGGER | TERRA_CAP_LAMP;
    }

    // ---- ISpectrometer：采谱、标定和原始IO ----
    terra_status_t getMinMaxIntegrationTime(double &minValue, double &maxValue) const override;
    terra_status_t getIntegrationRatio(double &ratio) const override;
    terra_status_t getMinReadDataTime(double &ms) const override;
    terra_status_t getMaxIntensity(double &intensity) const override;
    terra_status_t getPixelCount(int &pixelCount) const override;
    terra_status_t getSlit(std::string &slit) override;
    terra_status_t setSlit(const std::string &slit) override;
    terra_status_t isSupportMotherboardControl(bool &isSupport) override;
    terra_status_t setSupportMotherboardControl(bool isSupport) override;
    terra_status_t setIntegrationTime(double ms) override;
    terra_status_t getIntegrationTime(double &ms) override;
    terra_status_t setAverageTimes(int times) override;
    terra_status_t setTriggerMode(int mode) override;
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
    terra_status_t getWavelengths(std::vector<double> &wavelengths) override;
    terra_status_t getWavenumbers(std::vector<double> &wavenumbers) override;
    terra_status_t getSpectrum(std::vector<double> &spectrum) override;
    // 清理当前单帧缓存。
    terra_status_t clearFrameBuffer() override;
    // 读取当前单帧缓存并以二维帧数组返回。
    terra_status_t getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck) override;
    terra_status_t isSpectrumReady(bool &ready) override;
    terra_status_t setMotherboardPower(bool enabled) override;
    terra_status_t getMotherboardPowerState(bool &enabled) override;
    terra_status_t startSpectrumStreaming(const SpectrumCallback &callback) override;
    terra_status_t stopSpectrumStreaming() override;
    /**
     * @brief 获取连续采集状态。
     * @param status [out] 状态快照。
     * @return 查询结果。
     */
    terra_status_t getSpectrumStreamStatus(terra_spectrum_stream_status_t &status) override;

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
    terra_status_t getNonlinearCalibrationOrder(int &order) override;
    terra_status_t setNonlinearCalibrationOrder(int order) override;
    terra_status_t getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs) override;
    terra_status_t setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs) override;
    terra_status_t getYAxisCalibrationCoefficient(std::vector<double> &coeffs) override;
    terra_status_t setYAxisCalibrationCoefficient(const std::vector<double> &coeffs) override;
    terra_status_t getSpectrumInversion(bool &inverted) override;
    terra_status_t setSpectrumInversion(bool inverted) override;
    // 读取设备保存的杂散光点位，使用05 31命令。
    terra_status_t getStrayLightPoints(std::vector<int> &points) override;
    // 写入最多四个一起始杂散光点位，使用06 31命令。
    terra_status_t setStrayLightPoints(const std::vector<int> &points) override;
    terra_status_t getBadPixels(std::vector<int> &pixels) override;
    terra_status_t setBadPixels(const std::vector<int> &pixels) override;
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
    terra_status_t universalWrite(const std::vector<uint8_t> &data) override;
    terra_status_t universalRead(std::vector<uint8_t> &buf) override;

    // ---- IRaman：B7BP集成激光器控制 ----
    terra_status_t setLaserAllEnabled(bool enabled) override;
    terra_status_t setLaserPowerEnabled(bool enabled) override;
    terra_status_t startLaserEmission() override;
    terra_status_t stopLaserEmission() override;
    terra_status_t setLaserPower(int power) override;
    terra_status_t setLaserPwmPower(int power) override;
    terra_status_t getLaserPower(int &power) const override;
    terra_status_t getMaxLaserPower(int &power) const override;
    terra_status_t setLaserTecEnabled(bool enabled) override;
    terra_status_t setLaserTecTemperature(int celsius) override;
    terra_status_t getLaserTecTemperature(float &celsius) const override;
    terra_status_t isLaserTecReady(bool &ready) const override;
    terra_status_t getLaserStatus(std::vector<uint8_t> &status) override;

    // ---- IRaman：B7BP拉曼专属命令 ----
    terra_status_t setRamanScanEnabled(bool enabled) override;
    terra_status_t getBatteryTemperature(double &temperature) override;
    terra_status_t getBatteryVoltage(std::array<uint8_t, 2> &voltage) override;
    terra_status_t getBatteryInfo(std::array<uint8_t, 3> &info) override;
    terra_status_t getPmicRegisterStatus(std::array<uint8_t, 2> &status) override;
    terra_status_t isPmicCommunicationNormal(bool &normal) override;
    terra_status_t isCcdTecReady(bool &ready) override;
    terra_status_t getRamanShiftGap(double &gap) override;
    terra_status_t setRamanShiftGap(double gap) override;

  private:
    int lastRequestedPowerMw_ = 0; // 最近成功设置并限幅后的功率，单位 mW；不代表实测功率。
    std::atomic<bool> stopRequested_{false}; // 中断外触发等待，避免停止任务被采集任务阻塞。
    int triggerMode_ = 0; // 最近成功下发的触发模式，0 为内触发。

    // 读取B7BP初始化参数；仅序列号读取失败会阻止设备打开。
    terra_status_t initializeDevice();
    // 初始化主板电源并确认设备已经就绪。
    terra_status_t initMotherboardPower();
    // 将命令投递至本设备唯一USB工作线程执行。
    terra_status_t executeDeviceCommand(const std::function<terra_status_t()> &command) const;
    // 在设备工作线程中发送USB命令。
    terra_status_t writeUsbCommand(const std::vector<uint8_t> &command) const;
    // 在设备工作线程中执行命令-响应传输。
    terra_status_t transferUsbCommand(const std::vector<uint8_t> &command, std::vector<uint8_t> &response,
                                      int expectedResponseLength) const;
    // 在设备工作线程中读取EP0控制响应。
    terra_status_t readUsbControl(uint8_t request, std::vector<uint8_t> &response) const;
    // 获取一帧连续采集光谱并投递给回调线程。
    terra_status_t acquireStreamingSpectrum();
    // 启动、停止和执行用户回调分发线程。
    void startCallbackDispatcher();
    void stopCallbackDispatcher();
    void callbackLoop();
    // 读取设备缓存帧并按小端16位格式解码。
    terra_status_t readSpectrumFrames(int frameCount, std::vector<std::vector<double>> &spectra);
    // 使用缓存积分时间轮询单缓存光谱是否已经就绪。
    terra_status_t waitForSpectrumReady();
    // 判断固件版本是否支持主板控制。
    bool isFirmwareSupportsControl();

    // B7BP型号配置、USB传输层和协议编解码器。
    std::shared_ptr<core::ModelProfile> profile_;
    std::shared_ptr<transport::IUsbTransport> transport_;
    // 设备打开与关闭状态。
    std::atomic<bool> opened_{false};
    std::atomic<bool> closing_{false};
    // 当前平均采集次数与设备实际积分时间缓存。
    int averageTimes = 0;
    double integrationTimeMs_ = 0.0;
    bool hasIntegrationTimeMs_ = false;
    // 最近读取到的固件版本和光谱反转配置。
    std::string firmwareVersion;
    bool spectrumInverted_ = false;
    // 首次读取后缓存的四个激光功率校正系数。
    std::vector<int> laserPowerCoefficients_;
    // 波长与波数缓存。
    std::vector<double> wavelengths_;
    std::vector<double> wavenumbers_;
    // 连续采集状态、回调队列和回调分发线程。
    std::atomic<bool> streamRunning_{false};
    SpectrumCallback streamCallback_;
    std::mutex cbMutex_;
    std::condition_variable callbackCondition_;
    std::deque<std::vector<double>> callbackEvents_;
    std::thread callbackThread_;
    bool callbackActive_ = false; // 是否有回调正在执行。
    bool streamStopping_ = false; // 是否等待流停止。
    unsigned int streamStopWaiters_ = 0; // 正在等待的停止调用数。
    size_t droppedCallbackFrames_ = 0; // 当前采集丢弃的帧数。
    terra_status_t streamLastError_ = TERRA_OK; // 当前采集的终止错误。
    std::chrono::steady_clock::time_point lastDropWarning_; // 最近一次丢帧警告时间。
    std::mutex closeMutex_; // 串行化关闭设备。
    bool callbackStopping_ = false;
    // 单设备USB命令工作队列和传输事务保护锁。
    mutable DeviceCommandExecutor commandExecutor_{128};
    std::recursive_mutex deviceMutex_;

    // 读取固定长度EP0响应并复制到调用方输出。
    terra_status_t readRamanControl(uint8_t request, uint8_t *output, size_t outputLength) const;
    // 写入以48MHz时钟tick表示的触发或灯控时间参数。
    terra_status_t setTimedCommand(const std::vector<uint8_t> &command, double milliseconds) const;
    // 读取以48MHz时钟tick表示的触发或灯控时间参数。
    terra_status_t getTimedCommand(const std::vector<uint8_t> &command, double &milliseconds) const;
};

} // namespace terra::driver
