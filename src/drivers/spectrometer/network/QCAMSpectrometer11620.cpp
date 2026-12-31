#include "../../../utils/StrayLightPoints.h"
#include "QCAMSpectrometer11620.h"

#include "../../../utils/AlgorithmHelper.h"
#include "../../../utils/Logger.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <sstream>

#include "../../cmd/cmd_spectrometer.h"

namespace terra
{
namespace driver
{
#define QCAM11620_DISPATCH_TO_DEVICE(...)                                                                                 \
    if (closing_)                                                                                                          \
    {                                                                                                                      \
        return TERRA_ERR_DEVICE_CLOSED;                                                                                    \
    }                                                                                                                      \
    if (!commandExecutor_.isWorkerThread())                                                                                \
    {                                                                                                                      \
        return commandExecutor_.execute(__VA_ARGS__);                                                                      \
    }

namespace
{
// 标识当前线程执行的设备回调，避免关闭自身时死锁。
thread_local const QCAMSpectrometer11620 *callbackDevice = nullptr;
const int COMMAND_BYTES = 18;

void logInitializationWarning(const std::string &operation, terra_status_t status)
{
    logging::warn("QCAMSpectrometer11620", operation + " failed during initialization, status=" + std::to_string(status));
}
const int MAX_FRAMES_PER_READ = 10;
const int MAX_FRAME_BUFFER_COUNT = 65535;
const int FIRST_PACKET_TIMEOUT_MS = 3000;
const int PACKET_IDLE_TIMEOUT_MS = 1000;
const int TOTAL_READ_TIMEOUT_MS = 3000;
const size_t DEVICE_COMMAND_QUEUE_LIMIT = 128; // 设备普通命令队列上限。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待回调光谱队列上限。
const size_t STREAM_BATCH_MEMORY_LIMIT = 64u * 1024u * 1024u; // 单批采集临时数据上限。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志间隔。
const int CLEAR_FRAME_BUFFER_RESPONSE_BYTES = 7;
const int CLEAR_FRAME_BUFFER_DETECT_TIMEOUT_MS = 50;

// 计算采集阶段的耗时，便于将超时日志定位到具体设备操作。
int elapsedMilliseconds(const std::chrono::steady_clock::time_point &start)
{
    return static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count());
}
} // namespace

QCAMSpectrometer11620::QCAMSpectrometer11620(const std::shared_ptr<core::ModelProfile> &profile,
                                             const std::shared_ptr<transport::IUdpTransport> &transport, const std::string &ccdModel)
    : profile_(profile), transport_(transport), ccdModel_(ccdModel), opened_(false), frameBufferNumber_(1), detectFrameCount_(0), averageTimes_(1),
      integrationTimeMs_(0.0), inverted_(false), streamRunning_(false), commandExecutor_(DEVICE_COMMAND_QUEUE_LIMIT)
{
}

QCAMSpectrometer11620::~QCAMSpectrometer11620()
{
    close();
}

terra_status_t QCAMSpectrometer11620::open()
{
    if (!commandExecutor_.isWorkerThread())
    {
        closing_ = false;
        stopRequested_ = false;
        const terra_status_t startStatus = commandExecutor_.start();
        if (startStatus != TERRA_OK)
        {
            return startStatus;
        }
        return commandExecutor_.execute([this]() { return open(); });
    }

    std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
    if (opened_)
    {
        return TERRA_OK;
    }
    if (!profile_ || !transport_)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    terra_status_t status = transport_->open();
    if (status != TERRA_OK)
    {
        return status;
    }
    opened_ = true;
    integrationTimeMs_ = profile_->minIntegrationTimeMs;
    status = initializeDevice();
    if (status != TERRA_OK)
    {
        close();
        return status;
    }
    startCallbackDispatcher();
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::initializeDevice()
{
    if (profile_->factoryConnection)
    {
        return TERRA_OK;
    }
    std::string serialNumber;
    const terra_status_t serialStatus = getSerialNumber(serialNumber);
    if (serialStatus != TERRA_OK)
    {
        return serialStatus;
    }

    std::string firmwareVersion;
    terra_status_t status = getFirmwareVersion(firmwareVersion);
    if (status != TERRA_OK)
    {
        logInitializationWarning("getFirmwareVersion", status);
    }

    status = getNonlinearCalibrationCoefficient(nonlinearCalibrationCoefficients_);
    if (status != TERRA_OK)
    {
        logInitializationWarning("getNonlinearCalibrationCoefficient", status);
    }

    status = getWavelengthCalibrationCoefficient(wavelengthCalibrationCoefficients_);
    if (status != TERRA_OK)
    {
        logInitializationWarning("getWavelengthCalibrationCoefficient", status);
    }

    status = getBadPixels(badPixels_);
    if (status != TERRA_OK)
    {
        logInitializationWarning("getBadPixels", status);
    }

    status = getSpectrumInversion(inverted_);
    if (status != TERRA_OK)
    {
        logInitializationWarning("getSpectrumInversion", status);
    }

    bool motherboardControlSupported = false;
    const terra_status_t supportStatus = isSupportMotherboardControl(motherboardControlSupported);
    if (supportStatus == TERRA_OK && motherboardControlSupported)
    {
        const terra_status_t motherboardStatus = setMotherboardPower(true);
        if (motherboardStatus != TERRA_OK)
        {
            logInitializationWarning("setMotherboardPower", motherboardStatus);
        }

        bool motherboardEnabled = false;
        const terra_status_t motherboardStateStatus = getMotherboardPowerState(motherboardEnabled);
        if (motherboardStateStatus != TERRA_OK || !motherboardEnabled)
        {
            logInitializationWarning("getMotherboardPowerState",
                                     motherboardStateStatus == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : motherboardStateStatus);
        }
    }
    else if (supportStatus != TERRA_OK && supportStatus != TERRA_ERR_NOT_SUPPORTED)
    {
        logInitializationWarning("isSupportMotherboardControl", supportStatus);
    }

    status = getCCDFrequency(ccdFrequency_);
    if (status != TERRA_OK)
    {
        logInitializationWarning("getCCDFrequency", status);
    }

    status = setFrameBufferNumber(1);
    if (status != TERRA_OK)
    {
        logInitializationWarning("setFrameBufferNumber", status);
    }

    if (clearFrameBufferResponseMode_ == ClearFrameBufferResponseMode::Unknown)
    {
        status = detectClearFrameBufferResponseMode();
        if (status != TERRA_OK)
        {
            logInitializationWarning("detectClearFrameBufferResponseMode", status);
        }
    }

    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::detectClearFrameBufferResponseMode()
{
    std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
    if (!opened_ || !transport_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }

    terra_status_t status = transport_->drainReceiveBuffer();
    if (status != TERRA_OK)
    {
        return status;
    }

    status = sendCommand(SpectrometerCmd::cmd_clear_frame_buffer);
    if (status != TERRA_OK)
    {
        return status;
    }

    std::vector<uint8_t> response;
    status = transport_->receive(response, CLEAR_FRAME_BUFFER_DETECT_TIMEOUT_MS);
    if (status == TERRA_ERR_TIMEOUT)
    {
        clearFrameBufferResponseMode_ = ClearFrameBufferResponseMode::NoResponse;
        logging::info("QCAMSpectrometer11620", "0B 01 clear-frame-buffer command has no confirmation response");
        return TERRA_OK;
    }
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() == CLEAR_FRAME_BUFFER_RESPONSE_BYTES)
    {
        clearFrameBufferResponseMode_ = ClearFrameBufferResponseMode::HasResponse;
        logging::info("QCAMSpectrometer11620", "0B 01 clear-frame-buffer command returns a 7-byte confirmation response");
        return TERRA_OK;
    }

    clearFrameBufferResponseMode_ = ClearFrameBufferResponseMode::NoResponse;
    logging::warn("QCAMSpectrometer11620",
                  "Unexpected response while detecting 0B 01 clear-frame-buffer behavior, bytes="
                      + std::to_string(response.size()) + "; treated as no-confirmation firmware");
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::close()
{
    if (callbackDevice == this)
    {
        return TERRA_ERR_BUSY;
    }
    if (!commandExecutor_.isWorkerThread())
    {
        std::lock_guard<std::mutex> closeLock(closeMutex_);
        closing_ = true;
        const terra_status_t status = commandExecutor_.shutdownWithFinalizer([this]() { return close(); });
        stopCallbackDispatcher();
        return status == TERRA_ERR_DEVICE_CLOSED ? TERRA_OK : status;
    }

    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        streamRunning_ = false;
    }
    opened_ = false;
    return transport_ ? transport_->close() : TERRA_OK;
}

bool QCAMSpectrometer11620::isOpen() const
{
    return opened_ && transport_ && transport_->isOpen();
}

terra_status_t QCAMSpectrometer11620::sendCommand(const std::vector<uint8_t> &command) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &command]() { return sendCommand(command); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (command.empty() || command.size() > COMMAND_BYTES)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> packet(COMMAND_BYTES, 0);
    std::copy(command.begin(), command.end(), packet.begin());
    return transport_->send(packet);
}

terra_status_t QCAMSpectrometer11620::queryRawResponse(const std::vector<uint8_t> &command, std::vector<uint8_t> *response) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &command, response]() { return queryRawResponse(command, response); });
    if (response == nullptr)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
    terra_status_t status = transport_->drainReceiveBuffer();
    if (status != TERRA_OK)
    {
        return status;
    }
    status = sendCommand(command);
    if (status != TERRA_OK)
    {
        return status;
    }
    return transport_->receive(*response, 500);
}

terra_status_t QCAMSpectrometer11620::readAscii(const std::vector<uint8_t> &command, std::string &value) const
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(command, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    while (!response.empty() && (response.back() == 0 || response.back() == ' ' || response.back() == '\r' || response.back() == '\n'))
    {
        response.pop_back();
    }
    value.assign(response.begin(), response.end());
    return value.empty() ? TERRA_ERR_INVALID_RESPONSE : TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getSerialNumber(std::string &value)
{
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_serial_number, value);
    if (status == TERRA_OK)
    {
        serialNumber_ = value;
        if (profile_)
        {
            profile_->serialNumber = value;
        }
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::getFirmwareVersion(std::string &value)
{
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_firmware_version, value);
    if (status == TERRA_OK)
    {
        firmwareVersion_ = value;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::setIntegrationTime(double ms)
{
    // 在采集批次之间执行积分设置，避免与正在读取的帧交错。
    QCAM11620_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    ms = (std::max)(ms, profile_->minIntegrationTimeMs);
    uint32_t v = static_cast<uint32_t>(std::llround(ms * profile_->integrationRatio));
    std::vector<uint8_t> c = SpectrometerCmd::cmd_set_integration_time;
    c.push_back(v >> 24);
    c.push_back(v >> 16);
    c.push_back(v >> 8);
    c.push_back(v);
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(c, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() != 7)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    integrationTimeMs_ = ms;
    return clearFrameBuffer();
}

terra_status_t QCAMSpectrometer11620::getIntegrationTime(double &ms)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_network_integration_time, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 7 || !profile_ || profile_->integrationRatio <= 0.0)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[3]) << 24) |
                           (static_cast<uint32_t>(response[4]) << 16) |
                           (static_cast<uint32_t>(response[5]) << 8) |
                           static_cast<uint32_t>(response[6]);
    ms = static_cast<double>(ticks) / profile_->integrationRatio;
    integrationTimeMs_ = ms;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getMinMaxIntegrationTime(double &a, double &b) const
{
    a = profile_->minIntegrationTimeMs;
    b = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getIntegrationRatio(double &v) const
{
    v = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getMinReadDataTime(double &v) const
{
    v = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getMaxIntensity(double &v) const
{
    v = serialCode() > 360600 ? 65535.0 : profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getPixelCount(int &v) const
{
    v = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setAverageTimes(int v)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, v]() { return setAverageTimes(v); });
    if (v < 1)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    averageTimes_ = v;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setTriggerMode(int mode)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
    if (mode < 0 || mode > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> c = SpectrometerCmd::cmd_set_trigger_mode;
    c.push_back(static_cast<uint8_t>(mode));
    const terra_status_t status = sendCommand(c);
    if (status == TERRA_OK)
    {
        triggerMode_ = mode;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::setFrameBufferNumber(int count)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, count]() { return setFrameBufferNumber(count); });
    if (count < 1 || count > MAX_FRAME_BUFFER_COUNT)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const terra_status_t status = applyFrameBufferNumber(count);
    if (status == TERRA_OK)
    {
        frameBufferNumber_ = count;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::applyFrameBufferNumber(int count)
{
    if (count < 1 || count > MAX_FRAME_BUFFER_COUNT)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    // 配置或清缓存失败后必须重试，不能继续按旧的帧数读取设备。
    detectFrameCount_ = 0;
    frameBufferNeedsReady_ = true;
    std::vector<uint8_t> c = SpectrometerCmd::cmd_set_frame_buffer;
    c.push_back(static_cast<uint8_t>(count >> 24));
    c.push_back(static_cast<uint8_t>(count >> 16));
    c.push_back(static_cast<uint8_t>(count >> 8));
    c.push_back(static_cast<uint8_t>(count));
    std::vector<uint8_t> response;
    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    const terra_status_t status = queryRawResponse(c, &response);
    if (status != TERRA_OK)
    {
        logging::warn("QCAMSpectrometer11620", "setFrameBufferNumber failed: requested=" + std::to_string(count)
                          + ", averageTimes=" + std::to_string(averageTimes_) + ", detectFrameCount=" + std::to_string(detectFrameCount_)
                          + ", status=" + std::to_string(status) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
        return status;
    }
    if (response.size() != 7)
    {
        logging::warn("QCAMSpectrometer11620", "setFrameBufferNumber invalid response: requested=" + std::to_string(count)
                          + ", responseBytes=" + std::to_string(response.size()) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const terra_status_t clearStatus = clearFrameBuffer();
    if (clearStatus != TERRA_OK)
    {
        logging::warn("QCAMSpectrometer11620", "setFrameBufferNumber clear failed: requested=" + std::to_string(count)
                          + ", status=" + std::to_string(clearStatus) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
        return clearStatus;
    }
    bool ready = false;
    int cachedFrames = 0;
    const terra_status_t checkStatus = checkFrameBuffer(ready, cachedFrames);
    if (checkStatus != TERRA_OK)
    {
        logging::warn("QCAMSpectrometer11620", "setFrameBufferNumber status check failed: requested=" + std::to_string(count)
                          + ", status=" + std::to_string(checkStatus) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
        return checkStatus;
    }
    detectFrameCount_ = count;
    logging::info("QCAMSpectrometer11620", "setFrameBufferNumber completed: requested=" + std::to_string(count)
                      + ", averageTimes=" + std::to_string(averageTimes_) + ", cachedFramesAfterClear=" + std::to_string(cachedFrames)
                      + ", readyAfterClear=" + std::to_string(ready) + ", responseBytes=" + std::to_string(response.size())
                      + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::clearFrameBuffer()
{
    QCAM11620_DISPATCH_TO_DEVICE([this]() { return clearFrameBuffer(); });

    if (clearFrameBufferResponseMode_ == ClearFrameBufferResponseMode::Unknown)
    {
        return detectClearFrameBufferResponseMode();
    }
    if (clearFrameBufferResponseMode_ == ClearFrameBufferResponseMode::NoResponse)
    {
        return sendCommand(SpectrometerCmd::cmd_clear_frame_buffer);
    }

    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_clear_frame_buffer, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() != CLEAR_FRAME_BUFFER_RESPONSE_BYTES)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::receiveRawFrames(std::vector<uint8_t> &raw, size_t expectedBytes)
{
    raw.clear();
    raw.reserve(expectedBytes);
    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    bool firstPacket = true;
    while (raw.size() < expectedBytes)
    {
        const int elapsedMs = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count());
        if (elapsedMs >= TOTAL_READ_TIMEOUT_MS)
        {
            logging::warn("QCAMSpectrometer11620", "receiveRawFrames timeout: receivedBytes=" + std::to_string(raw.size())
                              + ", expectedBytes=" + std::to_string(expectedBytes) + ", averageTimes=" + std::to_string(averageTimes_)
                              + ", detectFrameCount=" + std::to_string(detectFrameCount_) + ", elapsedMs=" + std::to_string(elapsedMs));
            return TERRA_ERR_TIMEOUT;
        }

        const int timeoutMs = (std::min)(firstPacket ? FIRST_PACKET_TIMEOUT_MS : PACKET_IDLE_TIMEOUT_MS,
                                         TOTAL_READ_TIMEOUT_MS - elapsedMs);
        std::vector<uint8_t> packet;
        const terra_status_t status = transport_->receive(packet, timeoutMs);
        if (status != TERRA_OK)
        {
            logging::warn("QCAMSpectrometer11620", "receiveRawFrames failed: status=" + std::to_string(status)
                              + ", receivedBytes=" + std::to_string(raw.size()) + ", expectedBytes=" + std::to_string(expectedBytes)
                              + ", averageTimes=" + std::to_string(averageTimes_) + ", detectFrameCount=" + std::to_string(detectFrameCount_)
                              + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
            return status;
        }
        if (packet.size() == CLEAR_FRAME_BUFFER_RESPONSE_BYTES)
        {
            logging::warn("QCAMSpectrometer11620",
                          "Discarded a delayed 7-byte clear-frame-buffer confirmation while reading raw spectrum data");
            continue;
        }

        const size_t remainingBytes = expectedBytes - raw.size();
        if (packet.size() > remainingBytes)
        {
            logging::warn("QCAMSpectrometer11620",
                          "Raw spectrum packet exceeds requested length: packet=" + std::to_string(packet.size())
                              + ", collected=" + std::to_string(raw.size())
                              + ", expected=" + std::to_string(expectedBytes));
            return TERRA_ERR_INVALID_RESPONSE;
        }

        raw.insert(raw.end(), packet.begin(), packet.end());
        firstPacket = false;
    }

    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::isSpectrumReady(bool &ready)
{
    ready = false;
    int count = 0;
    return checkFrameBuffer(ready, count);
}

terra_status_t QCAMSpectrometer11620::checkFrameBuffer(bool &complete, int &count)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &complete, &count]() { return checkFrameBuffer(complete, count); });
    std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
    terra_status_t s = transport_->drainReceiveBuffer();
    if (s != TERRA_OK)
    {
        return s;
    }
    s = sendCommand(SpectrometerCmd::cmd_check_frame_buffer_status);
    if (s != TERRA_OK)
    {
        return s;
    }
    std::vector<uint8_t> r;
    s = transport_->receive(r, 2000);
    if (s != TERRA_OK)
    {
        return s;
    }
    // 11620固件可能只返回7字节；前5字节已包含命令标识、完成标志和已缓存帧数。
    if (r.size() < 5 || r[0] != 0x0B || r[1] != 0x03 || (r[2] != 0x00 && r[2] != 0x11))
    {
        logging::warn("QCAMSpectrometer11620", "checkFrameBuffer invalid response: bytes=" + std::to_string(r.size())
                          + ", first=" + (r.empty() ? std::string("none") : std::to_string(r[0]))
                          + ", second=" + (r.size() < 2 ? std::string("none") : std::to_string(r[1])));
        return TERRA_ERR_INVALID_RESPONSE;
    }
    complete = r[2] == 0x11;
    count = (static_cast<int>(r[3]) << 8) | r[4];
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::waitForReady()
{
    const double timeout = (std::max)((std::max)(integrationTimeMs_, 10.0) * detectFrameCount_ * 4.0, 50.0);
    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    int lastDeviceFrameCount = -1;
    for (;;)
    {
        if (closing_ || stopRequested_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        bool ready = false;
        int count = 0;
        terra_status_t s = checkFrameBuffer(ready, count);
        if (s != TERRA_OK)
        {
            logging::warn("QCAMSpectrometer11620", "waitForReady check failed: status=" + std::to_string(s)
                              + ", averageTimes=" + std::to_string(averageTimes_) + ", detectFrameCount=" + std::to_string(detectFrameCount_)
                              + ", lastDeviceFrameCount=" + std::to_string(lastDeviceFrameCount)
                              + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));

            if (s != TERRA_ERR_INVALID_RESPONSE)
            {
                return s;
            }
        }
        lastDeviceFrameCount = count;
        if (s == TERRA_OK && ready && count >= detectFrameCount_)
        {
            logging::info("QCAMSpectrometer11620", "waitForReady completed: averageTimes=" + std::to_string(averageTimes_)
                              + ", detectFrameCount=" + std::to_string(detectFrameCount_) + ", deviceFrameCount=" + std::to_string(count)
                              + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
            return TERRA_OK;
        }
        if (triggerMode_ == 0 && elapsedMilliseconds(start) >= timeout)
        {
            logging::warn("QCAMSpectrometer11620", "waitForReady timeout: averageTimes=" + std::to_string(averageTimes_)
                              + ", detectFrameCount=" + std::to_string(detectFrameCount_) + ", deviceFrameCount=" + std::to_string(count)
                              + ", timeoutMs=" + std::to_string(timeout) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(start)));
            return TERRA_ERR_TIMEOUT;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

terra_status_t QCAMSpectrometer11620::configureDetectionFrameCount()
{
    int count = frameBufferNumber_;
    if (averageTimes_ > 1)
    {
        count = frameBufferNumber_ == 1 ? averageTimes_ : (std::max)(frameBufferNumber_, averageTimes_ + 1);
    }
    if (count == detectFrameCount_)
    {
        return TERRA_OK;
    }
    logging::info("QCAMSpectrometer11620", "configureDetectionFrameCount: averageTimes=" + std::to_string(averageTimes_)
                      + ", frameBufferNumber=" + std::to_string(frameBufferNumber_) + ", previousDetectFrameCount="
                      + std::to_string(detectFrameCount_) + ", requestedDetectFrameCount=" + std::to_string(count));
    // 0B 02 会返回7字节确认包；必须同步读取，避免确认包混入后续0x09光谱数据。
    return applyFrameBufferNumber(count);
}

size_t QCAMSpectrometer11620::frameBytes() const
{
    return serialCode() > 360600 ? static_cast<size_t>(profile_->pixelCount * 2 + 24) : static_cast<size_t>(profile_->pixelCount * 4);
}

int QCAMSpectrometer11620::serialCode() const
{
    if (serialNumber_.size() < 10)
    {
        return 0;
    }
    return std::atoi(serialNumber_.substr(4, 6).c_str());
}

terra_status_t QCAMSpectrometer11620::readRawFrames(int start, int count, std::vector<uint8_t> &raw)
{
    std::vector<uint8_t> c(5);
    c[0] = 0x09;
    c[1] = start >> 8;
    c[2] = start;
    c[3] = count >> 8;
    c[4] = count;
    const size_t expectedBytes = frameBytes() * static_cast<size_t>(count);
    const std::chrono::steady_clock::time_point readStart = std::chrono::steady_clock::now();
    logging::spectrumReadDebug("QCAMSpectrometer11620", serialNumber_, start, count);
    terra_status_t status = transport_->send(c);
    if (status != TERRA_OK)
    {
        logging::warn("QCAMSpectrometer11620", "readRawFrames command failed: startFrame=" + std::to_string(start)
                          + ", frameCount=" + std::to_string(count) + ", averageTimes=" + std::to_string(averageTimes_)
                          + ", detectFrameCount=" + std::to_string(detectFrameCount_) + ", receivedBytes=0"
                          + ", expectedBytes=" + std::to_string(expectedBytes)
                          + ", status=" + std::to_string(status) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(readStart)));
        return status;
    }
    status = receiveRawFrames(raw, expectedBytes);
    if (status == TERRA_OK)
    {
        logging::info("QCAMSpectrometer11620", "readRawFrames completed: startFrame=" + std::to_string(start)
                          + ", frameCount=" + std::to_string(count) + ", averageTimes=" + std::to_string(averageTimes_)
                          + ", detectFrameCount=" + std::to_string(detectFrameCount_) + ", receivedBytes=" + std::to_string(raw.size())
                          + ", expectedBytes=" + std::to_string(expectedBytes) + ", elapsedMs=" + std::to_string(elapsedMilliseconds(readStart)));
    }
    else
    {
        logging::warn("QCAMSpectrometer11620", "readRawFrames failed: startFrame=" + std::to_string(start)
                          + ", frameCount=" + std::to_string(count) + ", averageTimes=" + std::to_string(averageTimes_)
                          + ", detectFrameCount=" + std::to_string(detectFrameCount_) + ", receivedBytes=" + std::to_string(raw.size())
                          + ", expectedBytes=" + std::to_string(expectedBytes) + ", status=" + std::to_string(status)
                          + ", elapsedMs=" + std::to_string(elapsedMilliseconds(readStart)));
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::decodeFrame(const uint8_t *r, size_t length, std::vector<double> &out) const
{
    if (!r || length < frameBytes())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    out.assign(profile_->pixelCount, 0);
    size_t t = 0;
    if (serialCode() > 360600)
    {
        for (size_t j = 0; j + 7 < length - 24 && t + 3 < out.size(); j += 8)
        {
            const int d1 = r[j] | (r[j + 1] << 8), d2 = r[j + 2] | (r[j + 3] << 8), d3 = r[j + 4] | (r[j + 5] << 8), d4 = r[j + 6] | (r[j + 7] << 8);
            out[t++] = d4;
            out[t++] = d3;
            out[t++] = d2;
            out[t++] = d1;
        }
    }
    else
    {
        for (size_t j = 0; j + 7 < length && t + 1 < out.size(); j += 8)
        {
            const int a = ((r[j + 2] & 15) << 16) | (r[j + 1] << 8) | r[j];
            const int c = ((r[j + 6] & 15) << 16) | (r[j + 5] << 8) | r[j + 4];
            out[t++] = c;
            out[t++] = a;
        }
    }
    if (inverted_)
    {
        std::reverse(out.begin(), out.end());
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
{

    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (streamRunning_)
        {
            return TERRA_ERR_STREAM_ACTIVE;
        }
        return commandExecutor_.execute([this, &spectra, autoCheck]()
        {
            return getSpectraFromFrameBuffer(spectra, autoCheck);
        });
    }

    // C API 已在设备线程中执行时也会经过这里；仅新单次事务复位旧停止标记。
    if (!streamRunning_)
    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        if (closing_ || streamStopWaiters_ != 0)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        stopRequested_ = false;
    }
    terra_status_t s = configureDetectionFrameCount();
    if (s != TERRA_OK)
    {
        return s;
    }
    s = transport_->drainReceiveBuffer();
    if (s != TERRA_OK)
    {
        return s;
    }
    if (autoCheck || frameBufferNeedsReady_)
    {
        s = waitForReady();
        if (s != TERRA_OK)
        {
            if (frameBufferNeedsReady_)
            {
                detectFrameCount_ = 0;
            }
            return s;
        }
        frameBufferNeedsReady_ = false;
    }
    std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
    s = transport_->drainReceiveBuffer();
    if (s != TERRA_OK)
    {
        return s;
    }
    spectra.clear();
    if (collectFrameInfo_)
    {
        lastFrameInfos_.clear();
        lastFrameInfos_.reserve(static_cast<size_t>(detectFrameCount_));
    }
    for (int start = 0; start < detectFrameCount_;)
    {
        int count = (std::min)(MAX_FRAMES_PER_READ, detectFrameCount_ - start);
        std::vector<uint8_t> raw;
        s = readRawFrames(start, count, raw);
        if (s != TERRA_OK)
        {
            return s;
        }
        for (int i = 0; i < count; ++i)
        {
            const uint8_t *rawFrame = raw.data() + static_cast<size_t>(i) * frameBytes();
            std::vector<double> frame;
            s = decodeFrame(rawFrame, frameBytes(), frame);
            if (s != TERRA_OK)
            {
                return s;
            }
            spectra.push_back(frame);

            if (collectFrameInfo_)
            {
                uint32_t integrationTicks = 0;
                uint32_t frameIndex = 0;
                if (!utils::AlgorithmHelper::parseBufferedFrameTail(rawFrame, frameBytes(), integrationTicks, frameIndex)
                    || profile_->integrationRatio <= 0.0)
                {
                    return TERRA_ERR_INVALID_RESPONSE;
                }

                SpectrumFrameInfo frameInfo;
                frameInfo.integrationTimeMs = static_cast<double>(integrationTicks) / profile_->integrationRatio;
                frameInfo.frameIndex = frameIndex;
                lastFrameInfos_.push_back(frameInfo);
            }
        }
        start += count;
    }
    s = clearFrameBuffer();
    if (s != TERRA_OK)
    {
        return s;
    }
    if (averageTimes_ > 1)
    {
        std::vector<std::vector<double>> averaged(frameBufferNumber_, std::vector<double>(profile_->pixelCount, 0.0));
        for (int frame = 0; frame < frameBufferNumber_; ++frame)
        {
            for (int average = 0; average < averageTimes_; ++average)
            {
                const std::vector<double> &source = spectra[(frame + average) % spectra.size()];
                for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
                {
                    averaged[frame][pixel] += source[pixel];
                }
            }
            // 平均次数大于1时，仅保留平均强度的整数部分。
            for (int pixel = 0; pixel < profile_->pixelCount; ++pixel)
            {
                averaged[frame][pixel] = std::trunc(averaged[frame][pixel] / averageTimes_);
            }
        }
        spectra.swap(averaged);

        if (collectFrameInfo_)
        {
            std::vector<SpectrumFrameInfo> averagedFrameInfos;
            averagedFrameInfos.reserve(static_cast<size_t>(frameBufferNumber_));
            for (int frame = 0; frame < frameBufferNumber_; ++frame)
            {
                averagedFrameInfos.push_back(lastFrameInfos_[static_cast<size_t>(frame)]);
            }
            lastFrameInfos_.swap(averagedFrameInfos);
        }
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck)
{
    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (streamRunning_)
        {
            return TERRA_ERR_STREAM_ACTIVE;
        }
        return commandExecutor_.execute(
            [this, &frames, autoCheck]() { return getSpectraInfoFromFrameBuffer(frames, autoCheck); });
    }

    std::vector<std::vector<double>> spectra;
    lastFrameInfos_.clear();
    collectFrameInfo_ = true;
    const terra_status_t status = getSpectraFromFrameBuffer(spectra, autoCheck);
    collectFrameInfo_ = false;
    if (status != TERRA_OK)
    {
        return status;
    }
    if (spectra.size() != lastFrameInfos_.size())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    frames.clear();
    frames.reserve(spectra.size());
    for (size_t index = 0; index < spectra.size(); ++index)
    {
        SpectrumFrameInfo frame = lastFrameInfos_[index];
        frame.spectrum.swap(spectra[index]);
        frames.push_back(frame);
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getSpectrum(std::vector<double> &spectrum)
{

    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (streamRunning_)
        {
            return TERRA_ERR_STREAM_ACTIVE;
        }
        return commandExecutor_.execute([this, &spectrum]()
        {
            return getSpectrum(spectrum);
        });
    }

    frameBufferNumber_ = 1;
    std::vector<std::vector<double>> frames;
    const terra_status_t s = getSpectraFromFrameBuffer(frames, true);
    if (s == TERRA_OK && !frames.empty())
    {
        spectrum = frames[0];
    }
    return s;
}

terra_status_t QCAMSpectrometer11620::startSpectrumStreaming(const SpectrumCallback &cb)
{

    QCAM11620_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (streamRunning_ || !cb)
    {
        return TERRA_ERR_STREAM_ACTIVE;
    }
    std::lock_guard<std::mutex> lock(callbackMutex_);
    if (streamStopping_ || streamStopWaiters_ != 0)
    {
        return TERRA_ERR_BUSY;
    }
    const terra_status_t status = commandExecutor_.postAcquisition([this]() { return acquireStreamingSpectra(); });
    if (status != TERRA_OK)
    {
        return status;
    }
    streamCallback_ = cb;
    droppedCallbackFrames_ = 0;
    stopRequested_ = false;
    streamLastError_ = TERRA_OK;
    lastDropWarning_ = std::chrono::steady_clock::time_point();
    streamRunning_ = true;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::stopSpectrumStreaming()
{
    if (!commandExecutor_.isWorkerThread())
    {
        if (closing_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        const bool fromCallback = callbackDevice == this;
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            stopRequested_ = true;
            if (!fromCallback)
            {
                ++streamStopWaiters_;
            }
        }
        const terra_status_t status = commandExecutor_.executeStop([this]() { return stopSpectrumStreaming(); });
        if (!fromCallback)
        {
            std::unique_lock<std::mutex> lock(callbackMutex_);
            if (status == TERRA_OK)
            {
                callbackCondition_.wait(lock, [this]() { return !callbackActive_; });
            }
            --streamStopWaiters_;
            if (!callbackActive_ && streamStopWaiters_ == 0)
            {
                streamStopping_ = false;
            }
        }
        return status;
    }

    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        stopRequested_ = true;
        streamRunning_ = false;
        streamStopping_ = callbackActive_ || streamStopWaiters_ != 0;
        streamCallback_ = SpectrumCallback();
        callbackEvents_.clear();
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
{
    std::lock_guard<std::mutex> lock(callbackMutex_);
    if (closing_ || !opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    status.running = streamRunning_ ? 1 : 0;
    status.last_error = streamLastError_;
    status.dropped_frames = static_cast<uint64_t>(droppedCallbackFrames_);
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::acquireStreamingSpectra()
{
    if (!streamRunning_ || !opened_)
    {
        return TERRA_OK;
    }

    const size_t requestedFrames = static_cast<size_t>(frameBufferNumber_);
    const size_t averageFrames = static_cast<size_t>(averageTimes_);
    const size_t frames = averageTimes_ <= 1 ? requestedFrames : (frameBufferNumber_ == 1
        ? averageFrames : (std::max)(requestedFrames, averageFrames + 1));
    const size_t perFrame = frameBytes() + static_cast<size_t>(profile_->pixelCount) * sizeof(double) * 2
        + sizeof(std::vector<double>);
    if (perFrame == 0 || frames > STREAM_BATCH_MEMORY_LIMIT / perFrame)
    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        streamRunning_ = false;
        streamLastError_ = TERRA_ERR_INVALID_PARAM;
        streamStopping_ = callbackActive_;
        streamCallback_ = SpectrumCallback();
        callbackEvents_.clear();
        logging::warn("QCAMSpectrometer11620", "Streaming batch exceeds temporary memory limit");
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<std::vector<double>> spectra;
    const terra_status_t status = getSpectraFromFrameBuffer(spectra, true);
    if (closing_ || stopRequested_)
    {
        return TERRA_OK;
    }
    if (status != TERRA_OK)
    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        streamRunning_ = false;
        streamLastError_ = status;
        streamStopping_ = callbackActive_;
        streamCallback_ = SpectrumCallback();
        callbackEvents_.clear();
        logging::warn("QCAMSpectrometer11620", "Streaming acquisition failed, status=" + std::to_string(status));
        return status;
    }
    if (status == TERRA_OK)
    {
        bool warnDropped = false;
        size_t dropped = 0;
        std::lock_guard<std::mutex> lock(callbackMutex_);
        if (streamCallback_)
        {
            for (size_t index = 0; index < spectra.size(); ++index)
            {
                if (callbackEvents_.size() == CALLBACK_QUEUE_LIMIT)
                {
                    callbackEvents_.pop_front();
                    ++droppedCallbackFrames_;
                    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
                    if (lastDropWarning_ == std::chrono::steady_clock::time_point()
                        || now - lastDropWarning_ >= std::chrono::seconds(DROP_WARNING_INTERVAL_SECONDS))
                    {
                        lastDropWarning_ = now;
                        warnDropped = true;
                        dropped = droppedCallbackFrames_;
                    }
                }
                callbackEvents_.push_back(std::move(spectra[index]));
            }
            callbackCondition_.notify_one();
        }
        if (warnDropped)
        {
            logging::warn("QCAMSpectrometer11620", "Streaming callback queue full; dropped frames=" + std::to_string(dropped));
        }
    }
    if (streamRunning_ && opened_)
    {
        const terra_status_t postStatus = commandExecutor_.postAcquisition([this]() { return acquireStreamingSpectra(); });
        if (postStatus != TERRA_OK)
        {
            std::lock_guard<std::mutex> lock(callbackMutex_);
            streamRunning_ = false;
            streamLastError_ = postStatus;
            streamStopping_ = callbackActive_;
            streamCallback_ = SpectrumCallback();
            callbackEvents_.clear();
            logging::warn("QCAMSpectrometer11620", "Unable to schedule streaming acquisition, status=" + std::to_string(postStatus));
            return postStatus;
        }
    }
    return status;
}

void QCAMSpectrometer11620::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(callbackMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&QCAMSpectrometer11620::callbackLoop, this);
}

void QCAMSpectrometer11620::stopCallbackDispatcher()
{
    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        callbackStopping_ = true;
        callbackEvents_.clear();
        streamCallback_ = SpectrumCallback();
    }
    callbackCondition_.notify_all();
    if (callbackThread_.joinable())
    {
        callbackThread_.join();
    }
}

void QCAMSpectrometer11620::callbackLoop()
{
    for (;;)
    {
        SpectrumCallback callback;
        std::vector<double> spectrum;
        {
            std::unique_lock<std::mutex> lock(callbackMutex_);
            callbackCondition_.wait(lock, [this]() { return callbackStopping_ || !callbackEvents_.empty(); });
            if (callbackStopping_)
            {
                return;
            }
            spectrum = std::move(callbackEvents_.front());
            callbackEvents_.pop_front();
            callback = streamCallback_;
            callbackActive_ = static_cast<bool>(callback);
        }
        if (callback)
        {
            const QCAMSpectrometer11620 *previousCallbackDevice = callbackDevice;
            callbackDevice = this;
            try
            {
                callback(spectrum);
            }
            catch (...)
            {
            }
            callbackDevice = previousCallbackDevice;
            {
                std::lock_guard<std::mutex> lock(callbackMutex_);
                callbackActive_ = false;
                if (streamStopWaiters_ == 0)
                {
                    streamStopping_ = false;
                }
            }
            callbackCondition_.notify_all();
        }
    }
}

terra_status_t QCAMSpectrometer11620::getSpectrumInversion(bool &v)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_spectrum_inversion_status, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 2)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    v =  response[1] == 0x11;
    inverted_ = v;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setSpectrumInversion(bool v)
{
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_spectrum_inversion_status;
    command.push_back(0xA0);
    command.push_back(v ? 0x11 : 0x00);
    const terra_status_t status = sendCommand(command);
    if (status == TERRA_OK)
    {
        inverted_ = v;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::getCCDModel(std::string &model) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &model]() { return getCCDModel(model); });
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_ccd_model, model);
    if (status == TERRA_OK)
    {
        ccdModel_ = model;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::setCCDModel(const std::string &model) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &model]() { return setCCDModel(model); });
    if (model.empty() || model.size() > COMMAND_BYTES - 2)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_ccd_model;
    command.insert(command.end(), model.begin(), model.end());
    const terra_status_t status = sendCommand(command);
    if (status == TERRA_OK)
    {
        ccdModel_ = model;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::getCCDFrequency(std::string &frequency) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &frequency]() { return getCCDFrequency(frequency); });
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_ccd_frequency, frequency);
    if (status == TERRA_OK)
    {
        ccdFrequency_ = frequency;
        double integrationRatio = 0.0;
        if (utils::AlgorithmHelper::parseCcdFrequency(frequency, integrationRatio))
        {
            profile_->integrationRatio = integrationRatio;
        }
        else
        {
            logging::warn("QCAMSpectrometer11620", "Invalid CCD frequency response: " + frequency);
        }
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::setCCDFrequency(const std::string &frequency) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &frequency]() { return setCCDFrequency(frequency); });
    if (frequency.empty() || frequency.size() > COMMAND_BYTES - 2)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_ccd_frequency;
    command.insert(command.end(), frequency.begin(), frequency.end());
    const terra_status_t status = sendCommand(command);
    if (status == TERRA_OK)
    {
        ccdFrequency_ = frequency;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::getCCDAdcBits(int &adcBits) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &adcBits]() { return getCCDAdcBits(adcBits); });
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_ccd_adc_bits, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.empty())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    adcBits = static_cast<int>(response[0]);
    ccdAdcBits_ = adcBits;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setCCDAdcBits(const int &adcBits) const
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &adcBits]() { return setCCDAdcBits(adcBits); });
    if (adcBits < 0 || adcBits > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_ccd_adc_bits;
    command.push_back(static_cast<uint8_t>(adcBits));
    const terra_status_t status = sendCommand(command);
    if (status == TERRA_OK)
    {
        ccdAdcBits_ = adcBits;
    }
    return status;
}

std::string QCAMSpectrometer11620::remoteIp() const
{
    return transport_->remoteIp();
}
int QCAMSpectrometer11620::remotePort() const
{
    return transport_->remotePort();
}
std::string QCAMSpectrometer11620::localIp() const
{
    return transport_->localIp();
}
} // namespace driver
} // namespace terra
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <sstream>

#include "../../../utils/utils.h"
#include "../../cmd/cmd_spectrometer.h"

namespace terra
{
namespace driver
{
namespace
{
const size_t UNIVERSAL_DATA_BYTES = 512;
const size_t UNIVERSAL_CHUNK_BYTES = 16;
const double DEVICE_CLOCK_TICKS_PER_MICROSECOND = 48.0;

std::string trimResponse(const std::vector<uint8_t> &response)
{
    std::vector<uint8_t> value = response;
    while (!value.empty() && (value.back() == 0 || value.back() == ' ' || value.back() == '\r' || value.back() == '\n'))
    {
        value.pop_back();
    }
    return std::string(value.begin(), value.end());
}

terra_status_t parseDouble(const std::string &text, double &value)
{
    char *end = nullptr;
    value = std::strtod(text.c_str(), &end);
    if (end == text.c_str() || *end != '\0')
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t appendTicks(const std::vector<uint8_t> &prefix, double microseconds, std::vector<uint8_t> &command)
{
    if (microseconds < 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const double ticksValue = std::round(microseconds * DEVICE_CLOCK_TICKS_PER_MICROSECOND);
    if (ticksValue > static_cast<double>((std::numeric_limits<uint32_t>::max)()))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint32_t ticks = static_cast<uint32_t>(ticksValue);
    command = prefix;
    command.push_back(static_cast<uint8_t>(ticks >> 24));
    command.push_back(static_cast<uint8_t>(ticks >> 16));
    command.push_back(static_cast<uint8_t>(ticks >> 8));
    command.push_back(static_cast<uint8_t>(ticks));
    return TERRA_OK;
}

} // namespace

terra_status_t QCAMSpectrometer11620::queryAscii(const std::vector<uint8_t> &command, std::string &value) const
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(command, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    value = trimResponse(response);
    return value.empty() ? TERRA_ERR_INVALID_RESPONSE : TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::sendAscii(const std::vector<uint8_t> &command, const std::string &value) const
{
    if (command.empty() || command.size() >= static_cast<size_t>(COMMAND_BYTES) || value.empty()
        || value.size() > static_cast<size_t>(COMMAND_BYTES) - command.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> request = command;
    request.insert(request.end(), value.begin(), value.end());
    request.resize(static_cast<size_t>(COMMAND_BYTES), 0);
    return sendCommand(request);
}

terra_status_t QCAMSpectrometer11620::queryDoubleCoefficients(const std::vector<std::vector<uint8_t>> &commands, std::vector<double> &coeffs) const
{
    coeffs.clear();
    coeffs.reserve(commands.size());
    for (size_t index = 0; index < commands.size(); ++index)
    {
        std::string text;
        terra_status_t status = queryAscii(commands[index], text);
        if (status != TERRA_OK)
        {
            return status;
        }
        double value = 0.0;
        status = parseDouble(text, value);
        if (status != TERRA_OK)
        {
            return status;
        }
        coeffs.push_back(value);
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::sendDoubleCoefficients(
    const std::vector<std::vector<uint8_t>> &commands, const std::vector<double> &coeffs) const
{
    if (coeffs.size() != commands.size())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::vector<std::string> payloads;
    payloads.reserve(coeffs.size());
    for (size_t index = 0; index < commands.size(); ++index)
    {
        if (commands[index].empty() || commands[index].size() >= static_cast<size_t>(COMMAND_BYTES))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::string payload;
        const terra_status_t status = utils::AlgorithmHelper::formatCoefficientPayload(
            coeffs[index], static_cast<size_t>(COMMAND_BYTES) - commands[index].size(), payload);
        if (status != TERRA_OK)
        {
            return status;
        }
        payloads.push_back(payload);
    }

    for (size_t index = 0; index < commands.size(); ++index)
    {
        const terra_status_t status = sendAscii(commands[index], payloads[index]);
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setSerialNumber(const std::string &serialNumber)
{
    const terra_status_t status = sendAscii(SpectrometerCmd::cmd_set_serial_number, serialNumber);
    if (status == TERRA_OK)
    {
        serialNumber_ = serialNumber;
        if (profile_)
        {
            profile_->serialNumber = serialNumber;
        }
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::setFirmwareVersion(const std::string &version)
{
    const terra_status_t status = sendAscii(SpectrometerCmd::cmd_set_firmware_version, version);
    if (status == TERRA_OK)
    {
        firmwareVersion_ = version;
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::getFpgaVersion(std::string &version)
{
    return getZynqFirmwareVersion(version);
}

terra_status_t QCAMSpectrometer11620::getRamanShiftGap(int &gap)
{
    std::string text;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_raman_shift_gap, text);
    if (status != TERRA_OK)
    {
        return status;
    }

    char *parseEnd = nullptr;
    const long value = std::strtol(text.c_str(), &parseEnd, 10);
    if (parseEnd == text.c_str() || *parseEnd != '\0' || value < (std::numeric_limits<int>::min)() ||
        value > (std::numeric_limits<int>::max)())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }

    gap = static_cast<int>(value);
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setRamanShiftGap(int gap)
{
    std::ostringstream stream;
    stream << gap;
    return sendAscii(SpectrometerCmd::cmd_set_raman_shift_gap, stream.str());
}

terra_status_t QCAMSpectrometer11620::getZynqFirmwareVersion(std::string &version)
{
    return queryAscii(SpectrometerCmd::cmd_get_firmware_version_zynq, version);
}

terra_status_t QCAMSpectrometer11620::getNetDeviceIp(std::string &ip)
{
    return queryAscii(SpectrometerCmd::cmd_get_ip, ip);
}

terra_status_t QCAMSpectrometer11620::getNetDevicePort(int &port)
{
    std::string text;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_port, text);
    if (status != TERRA_OK)
    {
        return status;
    }
    char *parseEnd = nullptr;
    const long value = std::strtol(text.c_str(), &parseEnd, 10);
    if (parseEnd == text.c_str() || *parseEnd != '\0' || value <= 0 || value > 65535)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    port = static_cast<int>(value);
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setNetDeviceIp(const std::string &ip)
{
    return sendAscii(SpectrometerCmd::cmd_set_ip, ip);
}

terra_status_t QCAMSpectrometer11620::setNetDevicePort(int port)
{
    if (port <= 0 || port > 65535)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::ostringstream stream;
    stream << port;
    return sendAscii(SpectrometerCmd::cmd_set_port, stream.str());
}

terra_status_t QCAMSpectrometer11620::getExcitedWaveLength(std::string &value)
{
    return queryAscii(SpectrometerCmd::cmd_get_excitation_wavelength, value);
}

terra_status_t QCAMSpectrometer11620::setExcitedWaveLength(const std::string &value)
{
    if (value.empty() || value.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_excitation_wavelength;
    command.insert(command.end(), value.begin(), value.end());
    return sendCommand(SpectrometerCmd::cmd_wrapper(command, 18));
}

terra_status_t QCAMSpectrometer11620::getSlit(std::string &slit)
{
    return queryAscii(SpectrometerCmd::cmd_get_slit, slit);
}

terra_status_t QCAMSpectrometer11620::setSlit(const std::string &slit)
{
    return sendAscii(SpectrometerCmd::cmd_set_slit, slit);
}

terra_status_t QCAMSpectrometer11620::isSupportMotherboardControl(bool &value)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_motherboard_control_support, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 2)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    value = response[0] == 0xA0 && response[1] == 0x11;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setSupportMotherboardControl(bool value)
{
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_supports_motherboard_control;
    command.push_back(0xA0);
    command.push_back(value ? 0x11 : 0x00);
    return sendCommand(command);
}

terra_status_t QCAMSpectrometer11620::setTriggerDelayEnable(bool enable)
{
    return sendCommand(enable ? SpectrometerCmd::cmd_set_trigger_delay_on : SpectrometerCmd::cmd_set_trigger_delay_off);
}

terra_status_t QCAMSpectrometer11620::setTriggerDelayTime(double delayTime)
{
    if (delayTime <= 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_trigger_delay_time, delayTime, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCAMSpectrometer11620::getTriggerDelayTime(double &delayTime)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_trigger_delay_time, response);
    return status == TERRA_OK ? parseDouble(response, delayTime) : status;
}

terra_status_t QCAMSpectrometer11620::setLampEnable(bool enable)
{
    return sendCommand(enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off);
}

terra_status_t QCAMSpectrometer11620::setLampDelayTime(double delayTime)
{
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_lamp_delay_time, delayTime, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCAMSpectrometer11620::getLampDelayTime(double &delayTime)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_lamp_delay_time, response);
    return status == TERRA_OK ? parseDouble(response, delayTime) : status;
}

terra_status_t QCAMSpectrometer11620::setLampInterval(double interval)
{
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_lamp_delay_interval, interval, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCAMSpectrometer11620::getLampInterval(double &interval)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_lamp_delay_interval, response);
    return status == TERRA_OK ? parseDouble(response, interval) : status;
}

terra_status_t QCAMSpectrometer11620::setLampWidth(double width)
{
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_lamp_delay_width, width, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCAMSpectrometer11620::getLampWidth(double &width)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_lamp_delay_width, response);
    return status == TERRA_OK ? parseDouble(response, width) : status;
}

terra_status_t QCAMSpectrometer11620::getWavelengths(std::vector<double> &wavelengths)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::vector<double> coeffs;
    terra_status_t status = getWavelengthCalicoeffByGroup(activeWavelengthGroup_, coeffs);
    if (status != TERRA_OK)
    {
        return status;
    }
    int pixelCount = 0;
    status = getPixelCount(pixelCount);
    if (status != TERRA_OK || pixelCount <= 0)
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    wavelengths.resize(static_cast<size_t>(pixelCount));
    for (int pixel = 0; pixel < pixelCount; ++pixel)
    {
        const double wavelength = Terra::getWavelengthFromCoeffs(static_cast<double>(pixel), coeffs);
        wavelengths[static_cast<size_t>(pixel)] = std::round(wavelength * 10000.0) / 10000.0;
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getWavenumbers(std::vector<double> &wavenumbers)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    std::vector<double> wavelengths;
    terra_status_t status = getWavelengths(wavelengths);
    if (status != TERRA_OK)
    {
        return status;
    }
    int excitation = 0;
    status = IDevice::getExcitedWaveLength(excitation);
    if (status != TERRA_OK)
    {
        return status;
    }
    wavenumbers.resize(wavelengths.size());
    for (size_t index = 0; index < wavelengths.size(); ++index)
    {
        if (wavelengths[index] <= 0.0)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        wavenumbers[index] = 1.0e7 / excitation - 1.0e7 / wavelengths[index];
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setMotherboardPower(bool enabled)
{
    return sendCommand(enabled ? SpectrometerCmd::cmd_set_motherboard_power_on : SpectrometerCmd::cmd_set_motherboard_power_off);
}

terra_status_t QCAMSpectrometer11620::getMotherboardPowerState(bool &enabled)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_check_motherboard_status, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    enabled = response[4] == 0xAA;
    return TERRA_OK;
}

// 切组只更新运行期状态，不覆盖任何一组设备系数。
terra_status_t QCAMSpectrometer11620::setActiveWavelengthCalicoeff(int groupId)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<double> coefficients;
    const terra_status_t status = getWavelengthCalicoeffByGroup(groupId, coefficients);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (!WavelengthGroups::validValues(coefficients))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    activeWavelengthGroup_ = groupId;
    wavelengthCalibrationCoefficients_ = coefficients;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t QCAMSpectrometer11620::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<double> values;
    const terra_status_t status = queryDoubleCoefficients(WavelengthGroups::commands(groupId, false), values);
    if (status == TERRA_OK)
    {
        if (!WavelengthGroups::validValues(values))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        coeffs = values;
        if (groupId == activeWavelengthGroup_)
        {
            wavelengthCalibrationCoefficients_ = values;
        }
    }
    return status;
}

terra_status_t QCAMSpectrometer11620::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t QCAMSpectrometer11620::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId) || !WavelengthGroups::validValues(coeffs))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    return sendDoubleCoefficients(WavelengthGroups::commands(groupId, true), coeffs);
}

terra_status_t QCAMSpectrometer11620::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
{
    std::vector<double> values;
    const terra_status_t status = queryDoubleCoefficients(SpectrometerCmd::cmd_get_nonlinear_calibration_coefficient, values);
    applyNonlinearCoefficients("QCAMSpectrometer11620", status, values, coeffs);
    nonlinearCalibrationCoefficients_ = coeffs;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return sendDoubleCoefficients(SpectrometerCmd::cmd_set_nonlinear_calibration_coefficient, coeffs);
}

terra_status_t QCAMSpectrometer11620::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
{
    return queryDoubleCoefficients(SpectrometerCmd::cmd_get_raman_shift_calibration_coefficient, coeffs);
}

terra_status_t QCAMSpectrometer11620::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return sendDoubleCoefficients(SpectrometerCmd::cmd_set_raman_shift_calibration_coefficient, coeffs);
}

terra_status_t QCAMSpectrometer11620::getNonlinearCalibrationOrder(int &order)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_nonlinear_calibration_order, response);
    if (status != TERRA_OK)
    {
        return status;
    }
    char *end = nullptr;
    const long value = std::strtol(response.c_str(), &end, 10);
    if (end == response.c_str() || *end != '\0' || value < 0 || value > 255)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    order = static_cast<int>(value);
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setNonlinearCalibrationOrder(int order)
{
    if (order < 0 || order > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    return sendAscii(SpectrometerCmd::cmd_set_nonlinear_calibration_order, std::to_string(order));
}

terra_status_t QCAMSpectrometer11620::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_laser_power_calibration_coefficient, response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() != 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    coeffs.clear();
    for (size_t offset = 0; offset < response.size(); offset += 4)
    {
        const std::string item = response.substr(offset, 4);
        char *end = nullptr;
        const long value = std::strtol(item.c_str(), &end, 10);
        if (end == item.c_str() || *end != '\0')
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        coeffs.push_back(static_cast<int>(value));
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
{
    if (coeffs.size() != 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::ostringstream data;
    for (size_t index = 0; index < coeffs.size(); ++index)
    {
        if (coeffs[index] < 0 || coeffs[index] > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        data << std::setw(4) << std::setfill('0') << coeffs[index];
    }
    return sendAscii(SpectrometerCmd::cmd_set_laser_power_calibration_coefficient, data.str());
}

terra_status_t QCAMSpectrometer11620::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
{
    return queryDoubleCoefficients(SpectrometerCmd::cmd_get_y_axis_calibration_coefficient, coeffs);
}

terra_status_t QCAMSpectrometer11620::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return sendDoubleCoefficients(SpectrometerCmd::cmd_set_y_axis_calibration_coefficient, coeffs);
}


terra_status_t QCAMSpectrometer11620::getStrayLightPoints(std::vector<int> &points)
{
    std::string response;
    const terra_status_t status = queryAscii(std::vector<uint8_t>{0x05, 0x31}, response);
    return status == TERRA_OK ? utils::decodeStrayLightPoints(response, points) : status;
}

terra_status_t QCAMSpectrometer11620::setStrayLightPoints(const std::vector<int> &points)
{
    std::string text;
    const terra_status_t status = utils::encodeStrayLightPoints(points, text);
    if (status != TERRA_OK)
    {
        return status;
    }
    return sendAscii(std::vector<uint8_t>{0x06, 0x31}, text);
}

terra_status_t QCAMSpectrometer11620::getBadPixels(std::vector<int> &pixels)
{
    std::string response;
    const terra_status_t status = queryAscii(SpectrometerCmd::cmd_get_bad_pixel, response);
    if (status != TERRA_OK)
    {
        return status;
    }
    std::string digits;
    for (size_t index = 0; index < response.size(); ++index)
    {
        if (response[index] >= '0' && response[index] <= '9')
        {
            digits.push_back(response[index]);
        }
    }
    if (digits.empty() || digits.size() % 4 != 0)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    std::vector<int> values;
    for (size_t offset = 0; offset < digits.size(); offset += 4)
    {
        values.push_back(std::atoi(digits.substr(offset, 4).c_str()));
    }
    pixels = values;
    badPixels_ = values;
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::setBadPixels(const std::vector<int> &pixels)
{
    if (pixels.empty() || pixels.size() > 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::ostringstream data;
    for (size_t index = 0; index < pixels.size(); ++index)
    {
        if (pixels[index] < 0 || pixels[index] > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        data << std::setw(4) << std::setfill('0') << pixels[index];
    }
    return sendAscii(SpectrometerCmd::cmd_set_bad_pixel, data.str());
}

terra_status_t QCAMSpectrometer11620::setCcdTecEnable(const bool &enabled)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, enabled]() { return setCcdTecEnable(enabled); });
    return sendCommand(enabled ? SpectrometerCmd::cmd_set_spectrometer_ccd_tec_on : SpectrometerCmd::cmd_set_spectrometer_ccd_tec_off);
}

terra_status_t QCAMSpectrometer11620::setCcdTecTemperature(const int &temperature)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, temperature]() { return setCcdTecTemperature(temperature); });
    if (temperature < -30 || temperature > 60)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_spectrometer_ccd_tec_temperature;
    command.push_back(temperature < 0 ? 1 : 0);
    command.push_back(static_cast<uint8_t>(std::abs(temperature)));
    return sendCommand(command);
}

terra_status_t QCAMSpectrometer11620::getCcdTecState(std::vector<uint8_t> &state)
{
    QCAM11620_DISPATCH_TO_DEVICE([this, &state]() { return getCcdTecState(state); });
    return queryRawResponse(SpectrometerCmd::cmd_get_ccd_tec_status, &state);
}

terra_status_t QCAMSpectrometer11620::getCcdTecTemperature(float &temperature)
{
    std::vector<uint8_t> state;
    const terra_status_t status = getCcdTecState(state);
    if (status != TERRA_OK)
    {
        return status;
    }
    return decodeCcdTecTemperature(state, temperature);
}

terra_status_t QCAMSpectrometer11620::universalWrite(const std::vector<uint8_t> &data)
{
    if (data.size() != UNIVERSAL_DATA_BYTES)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    for (size_t offset = 0; offset < data.size(); offset += UNIVERSAL_CHUNK_BYTES)
    {
        std::vector<uint8_t> command(2);
        command[0] = 0x06;
        command[1] = static_cast<uint8_t>(0xE0 + offset / UNIVERSAL_CHUNK_BYTES);
        command.insert(command.end(), data.begin() + offset, data.begin() + offset + UNIVERSAL_CHUNK_BYTES);
        const terra_status_t status = sendCommand(command);
        if (status != TERRA_OK)
        {
            return status;
        }
    }
    return TERRA_OK;
}

terra_status_t QCAMSpectrometer11620::universalRead(std::vector<uint8_t> &data)
{
    data.clear();
    data.reserve(UNIVERSAL_DATA_BYTES);
    for (size_t chunk = 0; chunk < UNIVERSAL_DATA_BYTES / UNIVERSAL_CHUNK_BYTES; ++chunk)
    {
        const std::vector<uint8_t> command = {0x05, static_cast<uint8_t>(0xE0 + chunk)};
        std::vector<uint8_t> response;
        const terra_status_t status = queryRawResponse(command, &response);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (response.size() < UNIVERSAL_CHUNK_BYTES)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        data.insert(data.end(), response.begin(), response.begin() + UNIVERSAL_CHUNK_BYTES);
    }
    return TERRA_OK;
}

} // namespace driver
} // namespace terra
