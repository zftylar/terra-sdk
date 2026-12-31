#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "../../../core/ModelProfile.h"
#include "../../../transports/network/IUdpTransport.hpp"
#include "../../execution/DeviceCommandExecutor.h"
#include "../../execution/DeviceOperationProxy.h"
#include "../../interfaces/IBufferedSpectrometer.hpp"

namespace terra
{
namespace driver
{
/* G11620、G14237-512WA探测器的QCAM网口光谱仪独立实现。 */
class QCAMSpectrometer11620 : public IBufferedSpectrometer, public IDeviceOperationExecutor
{
  public:
    QCAMSpectrometer11620(const std::shared_ptr<core::ModelProfile> &profile, const std::shared_ptr<transport::IUdpTransport> &transport,
                          const std::string &ccdModel);
    ~QCAMSpectrometer11620() override;
    /** @brief 获取当前设备的独立命令执行器。 */
    DeviceCommandExecutor &deviceOperationExecutor() override
    {
        return commandExecutor_;
    }
    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;
    terra_status_t getSerialNumber(std::string &value) override;
    terra_status_t getFirmwareVersion(std::string &value) override;
    /* 返回QCAM网口光谱仪的固定设备类型。 */
    terra_device_type_t deviceType() const override
    {
        return TERRA_DEV_SPECTROMETER_NET;
    }
    /* 返回11620型号支持的CCD温控、触发和帧缓存能力。 */
    terra_capability_t capabilities() const override
    {
        return TERRA_CAP_CCD_TEC | TERRA_CAP_TRIGGER | TERRA_CAP_FRAME_BUFFER;
    }
    /* 设置并写入设备序列号。 */
    terra_status_t setSerialNumber(const std::string &serialNumber) override;
    /* 设置并写入设备固件版本。 */
    terra_status_t setFirmwareVersion(const std::string &version) override;
    terra_status_t getFpgaVersion(std::string &version) override;
    // 获取设备保存的拉曼位移偏移量。
    terra_status_t getRamanShiftGap(int &gap) override;
    // 设置设备保存的拉曼位移偏移量。
    terra_status_t setRamanShiftGap(int gap) override;
    // 获取 ZYNQ 的 PS 与 PL 固件版本。
    terra_status_t getZynqFirmwareVersion(std::string &version) override;
    // 获取设备保存的网口 IP 地址。
    terra_status_t getNetDeviceIp(std::string &ip) override;
    // 获取设备保存的网口端口。
    terra_status_t getNetDevicePort(int &port) override;
    terra_status_t getExcitedWaveLength(std::string &value) override;
    terra_status_t setExcitedWaveLength(const std::string &value) override;
    terra_status_t getSlit(std::string &slit) override;
    terra_status_t setSlit(const std::string &slit) override;
    terra_status_t isSupportMotherboardControl(bool &value) override;
    terra_status_t setSupportMotherboardControl(bool value) override;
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
    terra_status_t setMotherboardPower(bool enabled) override;
    terra_status_t getMotherboardPowerState(bool &enabled) override;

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
    // 读取设备保存的杂散光点位，使用05 31命令。
    terra_status_t getStrayLightPoints(std::vector<int> &points) override;
    // 写入最多四个一起始杂散光点位，使用06 31命令。
    terra_status_t setStrayLightPoints(const std::vector<int> &points) override;
    terra_status_t getBadPixels(std::vector<int> &pixels) override;
    terra_status_t setBadPixels(const std::vector<int> &pixels) override;
    terra_status_t setCcdTecEnable(const bool &enabled) override;
    terra_status_t setCcdTecTemperature(const int &temperature) override;
    terra_status_t getCcdTecState(std::vector<uint8_t> &state) override;
    terra_status_t getCcdTecTemperature(float &temperature) override;
    terra_status_t universalWrite(const std::vector<uint8_t> &data) override;
    terra_status_t universalRead(std::vector<uint8_t> &data) override;
    /* 设置积分时间并读取设备返回的7字节确认应答。 */
    terra_status_t setIntegrationTime(double ms) override;
    terra_status_t getIntegrationTime(double &ms) override;
    terra_status_t getMinMaxIntegrationTime(double &min, double &max) const override;
    terra_status_t getIntegrationRatio(double &value) const override;
    terra_status_t getMinReadDataTime(double &value) const override;
    terra_status_t getMaxIntensity(double &value) const override;
    terra_status_t getPixelCount(int &value) const override;
    terra_status_t setAverageTimes(int times) override;
    terra_status_t setTriggerMode(int mode) override;
    terra_status_t setFrameBufferNumber(int count) override;
    terra_status_t clearFrameBuffer() override;
    terra_status_t checkFrameBuffer(bool &complete, int &count) override;
    terra_status_t getSpectrum(std::vector<double> &spectrum) override;
    terra_status_t getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck) override;
    terra_status_t getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck) override;
    terra_status_t startSpectrumStreaming(const SpectrumCallback &callback) override;
    terra_status_t stopSpectrumStreaming() override;
    /**
     * @brief 获取当前连续采集状态。
     * @param status [out] 采集状态快照。
     * @return 查询结果。
     */
    terra_status_t getSpectrumStreamStatus(terra_spectrum_stream_status_t &status) override;
    terra_status_t getSpectrumInversion(bool &inverted) override;
    terra_status_t setSpectrumInversion(bool inverted) override;
    terra_status_t getCCDModel(std::string &model) const override;
    terra_status_t setCCDModel(const std::string &model) const override;
    terra_status_t getCCDFrequency(std::string &frequency) const override;
    terra_status_t setCCDFrequency(const std::string &frequency) const override;
    terra_status_t getCCDAdcBits(int &adcBits) const override;
    terra_status_t setCCDAdcBits(const int &adcBits) const override;
    std::string remoteIp() const;
    int remotePort() const;
    std::string localIp() const;
    // 设置设备保存的网口 IP 地址。
    terra_status_t setNetDeviceIp(const std::string &ip) override;
    // 设置设备保存的网口端口。
    terra_status_t setNetDevicePort(int port) override;

    // 查询一次缓存就绪状态，不等待外部触发。
    terra_status_t isSpectrumReady(bool &ready) override;

  private:
    // 0x0B 0x01清缓存命令的设备确认包行为。
    enum class ClearFrameBufferResponseMode
    {
        Unknown,
        HasResponse,
        NoResponse
    };

    // 读取设备初始化参数；仅序列号读取失败会阻止设备打开。
    terra_status_t initializeDevice();
    // 在连接初始化阶段识别清缓存命令是否返回7字节确认包。
    terra_status_t detectClearFrameBufferResponseMode();
    /* 发送已经按QCAM协议组织的命令。 */
    terra_status_t sendCommand(const std::vector<uint8_t> &command) const;
    /* 发送查询命令并读取未经解析的设备响应。 */
    terra_status_t queryRawResponse(const std::vector<uint8_t> &command, std::vector<uint8_t> *response) const;
    /* 查询设备并将响应转换为去除尾部填充的ASCII字符串。 */
    terra_status_t queryAscii(const std::vector<uint8_t> &command, std::string &value) const;
    /* 将ASCII参数追加到命令后发送。 */
    terra_status_t sendAscii(const std::vector<uint8_t> &command, const std::string &value) const;
    /* 按多条命令读取浮点校准系数。 */
    terra_status_t queryDoubleCoefficients(const std::vector<std::vector<uint8_t>> &commands, std::vector<double> &coeffs) const;
    /* 按多条命令写入浮点校准系数。 */
    terra_status_t sendDoubleCoefficients(const std::vector<std::vector<uint8_t>> &commands, const std::vector<double> &coeffs) const;
    /* 查询设备并将响应转换为ASCII字符串。 */
    terra_status_t readAscii(const std::vector<uint8_t> &command, std::string &value) const;
    terra_status_t waitForReady();
    /**
     * 配置实际采集帧数并清除旧配置的缓存。
     *
     * @param count 新的实际采集帧数。
     * @return 设备配置和缓存切换的结果。
     */
    terra_status_t applyFrameBufferNumber(int count);
    /* 根据返回帧数和平均次数计算并设置设备实际采集帧数。 */
    terra_status_t configureDetectionFrameCount();
    // 读取指定长度的原始光谱，并丢弃可能迟到的7字节清缓存确认包。
    terra_status_t receiveRawFrames(std::vector<uint8_t> &raw, size_t expectedBytes);
    terra_status_t readRawFrames(int startIndex, int count, std::vector<uint8_t> &raw);
    terra_status_t decodeFrame(const uint8_t *raw, size_t length, std::vector<double> &spectrum) const;
    size_t frameBytes() const;
    /* 在设备工作线程中获取当前缓存组并投递每一帧回调。 */
    terra_status_t acquireStreamingSpectra();
    /* 启动用户回调分发线程，避免回调阻塞设备工作线程。 */
    void startCallbackDispatcher();
    /* 停止用户回调分发线程并释放待回调光谱。 */
    void stopCallbackDispatcher();
    /* 在回调线程中依次执行用户提供的光谱回调。 */
    void callbackLoop();
    int serialCode() const;

    std::shared_ptr<core::ModelProfile> profile_;         // 型号配置。
    std::shared_ptr<transport::IUdpTransport> transport_; // UDP传输层。
    mutable std::string ccdModel_;                        // 缓存最近一次成功读取或设置的CCD型号。
    mutable std::string ccdFrequency_;                    // 缓存最近一次成功读取或设置的CCD频率。
    mutable int ccdAdcBits_ = 0;                          // 缓存最近一次成功读取或设置的CCD ADC位数。
    std::string firmwareVersion_;                         // 缓存最近一次成功读取或设置的固件版本。
    std::string serialNumber_;                            // 设备序列号。
    std::atomic<bool> opened_;                            // 设备打开状态。
    std::mutex closeMutex_; // 串行化设备关闭和线程回收。
    std::atomic<bool> closing_{false};                    // 正在关闭设备，拒绝新的设备命令。
    int frameBufferNumber_;                               // 用户请求的缓存帧数。
    int detectFrameCount_;                                // 当前写入设备的实际采集帧数。
    bool frameBufferNeedsReady_ = false;                 // 切换缓存配置后，首次读取必须等待新帧数缓存就绪。
    int triggerMode_ = 0; // 最近成功下发的触发模式，0为内触发。
    std::atomic<bool> stopRequested_{false}; // 中断外触发等待，避免停止命令被设备队列阻塞。
    int averageTimes_;                                    // 光谱平均次数。
    double integrationTimeMs_;                            // 当前积分时间。
    bool inverted_;                                       // 光谱是否反向。
    // 当前设备固件对0x0B 0x01清缓存命令的确认包行为，仅在连接期间探测一次。
    ClearFrameBufferResponseMode clearFrameBufferResponseMode_ = ClearFrameBufferResponseMode::Unknown;
    std::vector<SpectrumFrameInfo> lastFrameInfos_; // 最近一次帧缓存读取解析出的逐帧信息。
    bool collectFrameInfo_ = false; // 当前帧缓存读取是否需要解析帧尾信息。
    std::vector<double> wavelengthCalibrationCoefficients_; // 最近读取的波长校正系数。
    std::vector<double> nonlinearCalibrationCoefficients_;  // 最近读取的非线性校正系数。
    std::vector<int> badPixels_;                            // 最近读取的坏点位置。
    std::atomic<bool> streamRunning_;                     // 连续采集任务状态。
    SpectrumCallback streamCallback_;                     // 连续光谱回调。
    /* 保护连续采集回调及其待分发光谱。 */
    std::mutex callbackMutex_;
    std::condition_variable callbackCondition_;
    std::deque<std::vector<double>> callbackEvents_;
    std::thread callbackThread_;
    bool callbackStopping_ = false;
    bool callbackActive_ = false; // 是否有回调正在执行。
    bool streamStopping_ = false; // 是否正在等待流停止。
    unsigned int streamStopWaiters_ = 0; // 等待停止的外部调用数量。
    size_t droppedCallbackFrames_ = 0; // 当前采集丢弃的回调帧数。
    terra_status_t streamLastError_ = TERRA_OK; // 当前采集最后的终止错误。
    std::chrono::steady_clock::time_point lastDropWarning_; // 最近一次丢帧日志时间。
    /* 每台设备独占的命令队列，所有采集和设备操作按提交顺序执行。 */
    mutable DeviceCommandExecutor commandExecutor_;
    /* 保护完整命令请求和响应事务。 */
    mutable std::recursive_mutex transactionMutex_;
};

} // namespace driver
} // namespace terra
