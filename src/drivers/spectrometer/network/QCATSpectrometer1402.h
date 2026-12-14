#pragma once

#include <atomic>
#include <cstdlib>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "../../../core/ModelProfile.h"
#include "../../../transports/network/ITcpTransport.hpp"
#include "../../execution/DeviceCommandExecutor.h"
#include "../../execution/DeviceOperationProxy.h"
#include "../../interfaces/IBufferedSpectrometer.hpp"

namespace terra
{
namespace driver
{
/* 1402探测器的QCAT网口光谱仪独立实现。 */
class QCATSpectrometer1402 : public IBufferedSpectrometer, public IDeviceOperationExecutor
{
  public:
    // 保存型号配置和专用TCP连接。
    QCATSpectrometer1402(const std::shared_ptr<core::ModelProfile> &profile, const std::shared_ptr<transport::ITcpTransport> &transport,
                          const std::string &ccdModel);
    // 关闭设备及后台任务。
    ~QCATSpectrometer1402() override;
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
    /* 返回QCAT网口光谱仪的固定设备类型。 */
    terra_device_type_t deviceType() const override
    {
        return TERRA_DEV_SPECTROMETER_NET;
    }
    /* 返回1402型号支持的触发和帧缓存能力。 */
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
    terra_status_t getBadPixels(std::vector<int> &pixels) override;
    terra_status_t setBadPixels(const std::vector<int> &pixels) override;
    // 设置或读取CCD TEC状态与目标温度。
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
    /* 清空帧缓存并读取设备返回的7字节确认应答。 */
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
    // 设置设备保存的网口 IP 地址。
    terra_status_t setNetDeviceIp(const std::string &ip) override;
    // 设置设备保存的网口端口。
    terra_status_t setNetDevicePort(int port) override;

    // 查询一次缓存就绪状态，不等待外部触发。
    terra_status_t isSpectrumReady(bool &ready) override;

  private:
    // 读取设备初始化参数；仅序列号读取失败会阻止设备打开。
    terra_status_t initializeDevice();
    /* 发送已经按QCAT协议组织的命令。 */
    terra_status_t sendCommand(const std::vector<uint8_t> &command) const;
    // 仅发送固定18字节请求；09由光谱接收路径处理，其余由控制事务收回复。
    terra_status_t sendRawCommand(const std::vector<uint8_t> &command) const;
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
     * 配置实际采集帧数、清理旧缓存并确认设备状态。
     *
     * @param count 新的实际采集帧数。
     * @return 缓存切换结果。
     */
    terra_status_t applyFrameBufferNumber(int count);
    /** 恢复已打开设备的 TCP 会话及采集配置。 */
    terra_status_t restoreControlConnection();
    /* 根据返回帧数和平均次数计算并设置设备实际采集帧数。 */
    terra_status_t configureDetectionFrameCount();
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

    std::shared_ptr<core::ModelProfile> profile_;         // 型号配置。
    std::shared_ptr<transport::ITcpTransport> transport_; // TCP传输层。
    mutable std::string ccdModel_;                        // 缓存最近一次成功读取或设置的CCD型号。
    mutable std::string ccdFrequency_;                    // 缓存最近一次成功读取或设置的CCD频率。
    mutable int ccdAdcBits_ = 14;                          // 缓存最近一次成功读取或设置的CCD ADC位数。
    std::string firmwareVersion_;                         // 缓存最近一次成功读取或设置的固件版本。
    std::string serialNumber_;                            // 设备序列号。
    std::atomic<bool> opened_;                            // 设备打开状态。
    std::mutex closeMutex_; // 串行化设备关闭和线程回收。
    std::atomic<bool> closing_{false};                    // 正在关闭设备，拒绝新的设备命令。
    int frameBufferNumber_;                               // 用户请求的缓存帧数。
    int detectFrameCount_;                                // 当前写入设备的实际采集帧数。
    bool frameBufferNeedsReady_ = false;                 // 切换配置后首次读取必须等待新缓存组就绪。
    int triggerMode_ = 0; // 最近成功下发的触发模式，0 为内触发。
    std::atomic<bool> stopRequested_{false}; // 允许停止请求中断外触发就绪等待。
    std::atomic<bool> readingSpectrum_{false}; // 标记正在接收09光谱，允许停止时关闭连接取消读取。
    int averageTimes_;                                    // 光谱平均次数。
    double integrationTimeMs_;                            // 当前积分时间。
    double detectionIntegrationTimeMs_;                   // 最近一次配置采集帧数时的积分时间。
    bool inverted_;                                       // 光谱是否反向。
    std::vector<double> wavelengthCalibrationCoefficients_; // 最近读取的波长校正系数。
    std::vector<double> nonlinearCalibrationCoefficients_;  // 最近读取的非线性校正系数。
    std::vector<int> badPixels_;                            // 最近读取的坏点位置。
    std::vector<SpectrumFrameInfo> lastFrameInfos_;         // 最近一次帧缓存读取解析出的逐帧信息。
    bool collectFrameInfo_ = false;                          // 当前帧缓存读取是否需要解析帧尾信息。
    std::atomic<bool> streamRunning_;                     // 连续采集任务状态。
    SpectrumCallback streamCallback_;                     // 连续光谱回调。
    /* 保护连续采集回调及其待分发光谱。 */
    std::mutex callbackMutex_;
    std::condition_variable callbackCondition_; // 唤醒回调分发线程。
    std::deque<std::vector<double>> callbackEvents_; // 待分发光谱队列。
    std::thread callbackThread_; // 用户回调线程。
    bool callbackStopping_ = false; // 回调线程停止标志。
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
    int cachedFrameCount_; // 设备中已经准备好的缓存组数量。
    bool profileEnabled_ = std::getenv("TERRA_QCAT_PROFILE") != nullptr; // 按环境开关启用分段统计，不在采集循环输出。
    uint64_t profileChecks_ = 0; // 状态查询总次数。
    uint64_t profileNotReady_ = 0; // 未就绪回复次数。
    uint64_t profileRecoveries_ = 0; // 光谱读取超时恢复次数。
    double profileCheckMs_ = 0; // 状态查询累计毫秒数。
    double profileReadMs_ = 0; // 光谱接收累计毫秒数。
    double profileDecodeMs_ = 0; // 光谱解码累计毫秒数。
    uint64_t profileTimeoutFrame_ = 0; // 最近超时发生在组内的帧序号。
    uint64_t profileTimeoutBytes_ = 0; // 最近超时的当前帧已收到字节数。
};

} // namespace driver
} // namespace terra
