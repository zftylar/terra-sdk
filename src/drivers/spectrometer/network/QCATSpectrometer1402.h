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
/* 1402探测器实现及QCAT系列TCP公共协议；各派生型号共享CCD TEC的18字节请求和16字节回复。 */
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
    /* 返回QCAT系列支持的CCD TEC、触发和帧缓存能力。 */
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
    /**
     * @brief
     * 通过18字节030061或030060请求开启或关闭CCD制冷。
     * @param enabled 是否开启制冷。
     * @return 控制事务状态。
     */
    terra_status_t setCcdTecEnable(const bool &enabled) override;

    /**
     * @brief
     * 通过030062加符号和绝对值设置目标温度，请求补零到18字节。
     * @param temperature 整数摄氏温度，须满足单字节绝对值及实际探测器工作范围。
     * @return 控制事务状态，超出编码范围返回参数错误。
     */
    terra_status_t setCcdTecTemperature(const int &temperature) override;

    /**
     * @brief
     * 发送18字节030063请求并返回完整16字节状态，字段位置沿用设备协议。
     * @param state 原始状态，含温度、PID、电流、到位标志、目标温度和上电状态。
     * @return 查询事务状态。
     */
    terra_status_t getCcdTecState(std::vector<uint8_t> &state) override;

    /**
     * @brief
     * 从状态前三字节解析CCD当前温度。
     * @param temperature 当前摄氏温度。
     * @return 查询或解析状态。
     */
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
    /** 重连原 TCP 端点，校验设备身份并恢复控制参数。 */
    terra_status_t reconnectTcp() override;

    /**
     * @brief
     * 立即发送一次全零心跳并校验回显。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    terra_status_t heartbeat() override;

    /**
     * @brief
     * 设置设备心跳使能并同步启动或停止 SDK 定时发送。
     * @param enabled 传 1 开启，0 关闭。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    terra_status_t setHeartbeatEnabled(int enabled) override;

    /**
     * @brief
     * 设置设备端心跳超时时间。
     * @param seconds 超时秒数，范围 5 至 65535。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    terra_status_t setHeartbeatTimeout(int seconds) override;

    /**
     * @brief
     * 读取设备当前的心跳配置。
     * @param enabled 输出使能状态，1 开启，0 关闭。
     * @param seconds 输出设备超时秒数。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    terra_status_t getHeartbeatConfig(int *enabled, int *seconds) override;

    /**
     * @brief
     * 查询 SDK 心跳状态，不发送网络请求。
     * @param status 输出定时发送状态及最近错误。
     * @return 成功返回 TERRA_OK，否则返回对应错误码。
     */
    terra_status_t getHeartbeatStatus(terra_heartbeat_status_t *status) override;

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
    /** 首次采集前读取并校验 CCD 配置。 */
    terra_status_t prepareAcquisitionConfiguration();
    /** 参数读写前确认恢复后的 TCP 会话仍对应原设备。 */
    terra_status_t reconnectParameterSession(bool manual = false, bool readingRecovery = false) const;

    // 校验心跳回显或解析配置查询，失败时停用定时任务。
    terra_status_t exchangeHeartbeat(uint8_t sub, int value, int *enabled = nullptr, int *seconds = nullptr) const;

    // 新会话探测并恢复期望配置。
    terra_status_t configureHeartbeat() const;

    // 更新本地心跳状态并调度下一次发送。
    void scheduleHeartbeat(bool running, terra_status_t error) const;

    // 在完整的设备事务之间发送到期心跳。
    terra_status_t pollHeartbeat() const;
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
    terra_status_t restoreControlConnection(bool manual = false);
    /* 根据返回帧数和平均次数计算并设置设备实际采集帧数。 */
    terra_status_t configureDetectionFrameCount();
    terra_status_t readRawFrames(int startIndex, int count, std::vector<uint8_t> &raw);
  protected:
    // 解码 QCAT 帧，允许独立型号覆盖像素排列。
    virtual terra_status_t decodeFrame(const uint8_t *raw, size_t length, std::vector<double> &spectrum) const;

  private:
    /** 根据型号静态最大强度取得默认 ADC 位深。 */
    int defaultAdcBits() const;
  protected:
    // 返回当前型号的 TCP 光谱帧长度，包含 QCAT 的 24 字节帧尾。
    virtual size_t frameBytes() const;

    // 获取型号解码使用的设备配置。
    const core::ModelProfile &decodingProfile() const
    {
        return *profile_;
    }

    // 获取当前解码位深。
    int decodingAdcBits() const
    {
        return ccdAdcBits_;
    }

    // 获取当前光谱反转状态。
    bool decodingInverted() const
    {
        return inverted_;
    }

  private:
    /* 在设备工作线程中获取当前缓存组并投递每一帧回调。 */
    terra_status_t acquireStreamingSpectra();
    /* 启动用户回调分发线程，避免回调阻塞设备工作线程。 */
    void startCallbackDispatcher();
    /* 停止用户回调分发线程并释放待回调光谱。 */
    void stopCallbackDispatcher();
    /* 在回调线程中依次执行用户提供的光谱回调。 */
    void callbackLoop();

    std::shared_ptr<core::ModelProfile> profile_;         // 型号配置。
    const double defaultIntegrationRatio_;              // 型号静态配置的积分时间换算比例。
    std::shared_ptr<transport::ITcpTransport> transport_; // TCP传输层。
    mutable std::string ccdModel_;                        // 缓存最近一次成功读取或设置的CCD型号。
    mutable std::string ccdFrequency_;                    // 缓存最近一次成功读取或设置的CCD频率。
    mutable int ccdAdcBits_ = 16;                          // 缓存最近一次成功读取或设置的CCD ADC位数。
    mutable bool acquisitionConfigurationReady_ = false; // 标记当前会话的采集配置已经从设备校验。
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
    mutable std::mutex heartbeatMutex_; // 保护本地状态快照，查询不阻塞采集。
    mutable terra_heartbeat_status_t heartbeatStatus_{0, TERRA_OK}; // 定时心跳及最近错误。
    mutable std::chrono::steady_clock::time_point nextHeartbeat_; // 下次发送时间，仅设备线程访问。
    mutable bool heartbeatConfigured_ = false; // 初次初始化完成后在新 TCP 会话恢复配置。
    mutable bool heartbeatFailed_ = false; // 心跳失败后等待显式重连。
    bool heartbeatEnabled_ = true; // 用户期望的心跳开关。
    int heartbeatSeconds_ = 0; // 打开时初始化设备端超时秒数。
    std::vector<uint8_t> lastFrameBufferResponse_; // 保存最近一次缓存状态回复，供失败时追踪协议状态。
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
