#include "QCATSpectrometer1402.h"

#include "../../../utils/AlgorithmHelper.h"
#include "../../../utils/Logger.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <sstream>
#include <iostream>

#include "../../cmd/cmd_spectrometer.h"

namespace terra
{
namespace driver
{
#define QCAT1402_DISPATCH_TO_DEVICE(...)                                                                                 \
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
thread_local const QCATSpectrometer1402 *callbackDevice = nullptr;
const int COMMAND_BYTES = 18;

const int MAX_FRAME_BUFFER_COUNT = 5000;
const int MAX_READY_CACHE_GROUPS = 8;
const size_t DEVICE_COMMAND_QUEUE_LIMIT = 128; // 设备普通命令队列上限。
const size_t CALLBACK_QUEUE_LIMIT = 32; // 待回调光谱队列上限。
const size_t STREAM_BATCH_MEMORY_LIMIT = 64u * 1024u * 1024u; // 单批采集临时数据上限。
const int DROP_WARNING_INTERVAL_SECONDS = 5; // 丢帧日志间隔。
} // namespace

QCATSpectrometer1402::QCATSpectrometer1402(const std::shared_ptr<core::ModelProfile> &profile,
                                             const std::shared_ptr<transport::ITcpTransport> &transport, const std::string &ccdModel)
    : profile_(profile), transport_(transport), ccdModel_(ccdModel), opened_(false), frameBufferNumber_(1), detectFrameCount_(0), averageTimes_(1),
      integrationTimeMs_(0.0), detectionIntegrationTimeMs_(-1.0), inverted_(false), streamRunning_(false), commandExecutor_(DEVICE_COMMAND_QUEUE_LIMIT), cachedFrameCount_(0)
{
}

QCATSpectrometer1402::~QCATSpectrometer1402()
{
    close();
}

terra_status_t QCATSpectrometer1402::open()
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

terra_status_t QCATSpectrometer1402::initializeDevice()
{
    std::string serial;
    terra_status_t status = getSerialNumber(serial);
    if (status != TERRA_OK || serial.compare(0, 4, "QCAT") != 0)
    {
        return status == TERRA_OK ? TERRA_ERR_NOT_SUPPORTED : status;
    }
    int bits = 0;
    status = getCCDAdcBits(bits);
    if (status != TERRA_OK || bits != 14)
    {
        return status == TERRA_OK ? TERRA_ERR_NOT_SUPPORTED : status;
    }
    status = getSpectrumInversion(inverted_);
    if (status != TERRA_OK)
    {
        return status;
    }
    status = getIntegrationTime(integrationTimeMs_);
    if (status != TERRA_OK)
    {
        return status;
    }
    return setFrameBufferNumber(1);
}

terra_status_t QCATSpectrometer1402::close()
{
    if (callbackDevice == this)
    {
        return TERRA_ERR_BUSY;
    }
    if (!commandExecutor_.isWorkerThread())
    {
        std::lock_guard<std::mutex> closeLock(closeMutex_);
        closing_ = true;
        transport_->close();
        const terra_status_t status = commandExecutor_.shutdownWithFinalizer([this]() { return close(); });
        stopCallbackDispatcher();
        return status == TERRA_ERR_DEVICE_CLOSED ? TERRA_OK : status;
    }

    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        streamRunning_ = false;
    }
    opened_ = false;
    if (profileEnabled_)
    {
        std::cout << "QCAT_PROFILE checks=" << profileChecks_ << " not_ready=" << profileNotReady_
                  << " recoveries=" << profileRecoveries_ << " check_ms=" << profileCheckMs_
                  << " receive_ms=" << profileReadMs_ << " decode_ms=" << profileDecodeMs_
                  << " timeout_frame=" << profileTimeoutFrame_ << " timeout_bytes=" << profileTimeoutBytes_ << std::endl;
    }
    return transport_ ? transport_->close() : TERRA_OK;
}

bool QCATSpectrometer1402::isOpen() const
{
    return opened_ && transport_ && transport_->isOpen();
}

terra_status_t QCATSpectrometer1402::sendRawCommand(const std::vector<uint8_t> &command) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &command]() { return sendRawCommand(command); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (command.empty() || command.size() > COMMAND_BYTES)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const uint8_t main = command[0];
    const uint8_t sub = command.size() > 1 ? command[1] : 0;
    const bool parameter = sub <= 0x0E || (sub >= 0x10 && sub <= 0x12) || (sub >= 0x22 && sub <= 0x27);
    const bool supported = main == 2 || main == 9 || main == 0x0A
        || ((main == 5 || main == 6) && parameter)
        || (main == 3 && command.size() >= 3 && sub == 0 && command[2] >= 0x60 && command[2] <= 0x63)
        || (main == 7 && (sub <= 4 || (sub >= 0x52 && sub <= 0x54)))
        || (main == 8 && (sub <= 2 || sub == 0x52)) || (main == 0x0B && sub >= 1 && sub <= 3)
        || (main == 0x0C && command.size() >= 3 && sub == 2 && command[2] == 2);
    if (!supported)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    std::vector<uint8_t> packet(COMMAND_BYTES, 0);
    std::copy(command.begin(), command.end(), packet.begin());
    return transport_->send(packet);
}

// Flash 写入命令不回复，其他有回复的控制命令收满 16 字节。
terra_status_t QCATSpectrometer1402::sendCommand(const std::vector<uint8_t> &command) const
{
    if (!command.empty() && command[0] == 0x06)
    {
        return sendRawCommand(command);
    }
    std::vector<uint8_t> response;
    return queryRawResponse(command, &response);
}

terra_status_t QCATSpectrometer1402::queryRawResponse(const std::vector<uint8_t> &command, std::vector<uint8_t> *response) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &command, response]() { return queryRawResponse(command, response); });
    if (!response || command.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
    response->clear();
    if (command[0] == 9)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const size_t expected = 16;
    const uint8_t sub = command.size() > 1 ? command[1] : 0;
    terra_status_t status = sendRawCommand(command);
    if (status != TERRA_OK)
    {
        return status;
    }
    const auto start = std::chrono::steady_clock::now();
    status = transport_->receiveExact(*response, 5, 2000, 2000, 2000);
    if (status != TERRA_OK || response->size() != 5)
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    const bool error = (*response)[0] == 0xFF && (*response)[1] == 0xFF;
    const size_t length = error ? 16 : expected;
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    if (elapsed >= 2000)
    {
        transport_->close();
        return TERRA_ERR_TIMEOUT;
    }
    const int remaining = 2000 - static_cast<int>(elapsed);
    std::vector<uint8_t> tail;
    status = transport_->receiveExact(tail, length - 5, remaining, remaining, remaining);
    if (status != TERRA_OK || tail.size() != length - 5)
    {
        return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
    }
    response->insert(response->end(), tail.begin(), tail.end());
    if (error)
    {
        if ((*response)[2] != command[0] || (*response)[3] != sub)
        {
            transport_->close();
            return TERRA_ERR_INVALID_RESPONSE;
        }
        if (std::all_of(response->begin() + 4, response->end(), [](uint8_t value) { return value == 0xFF; }))
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        switch ((*response)[4])
        {
        case 1:
            return TERRA_ERR_NOT_SUPPORTED;
        case 2:
            return TERRA_ERR_INVALID_PARAM;
        case 3:
            return TERRA_ERR_BUSY;
        case 4:
            return TERRA_ERR_DEVICE_IO;
        case 5:
            return TERRA_ERR_BUSY;
        default:
            return TERRA_ERR_INVALID_RESPONSE;
        }
    }
    if (expected != 16 && ((*response)[0] != command[0] || (*response)[1] != sub))
    {
        transport_->close();
        return TERRA_ERR_INVALID_RESPONSE;
    }
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::readAscii(const std::vector<uint8_t> &command, std::string &value) const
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

terra_status_t QCATSpectrometer1402::getSerialNumber(std::string &value)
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

terra_status_t QCATSpectrometer1402::getFirmwareVersion(std::string &value)
{
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_firmware_version, value);
    if (status == TERRA_OK)
    {
        firmwareVersion_ = value;
    }
    return status;
}

terra_status_t QCATSpectrometer1402::setIntegrationTime(double ms)
{
    if (streamRunning_)
    {
        return TERRA_ERR_STREAM_ACTIVE;
    }
    QCAT1402_DISPATCH_TO_DEVICE([this, ms]() { return setIntegrationTime(ms); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (!std::isfinite(ms) || ms < profile_->minIntegrationTimeMs || ms > profile_->maxIntegrationTimeMs
        || std::round(ms * profile_->integrationRatio) > static_cast<double>((std::numeric_limits<uint32_t>::max)()))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    uint32_t v = static_cast<uint32_t>(std::llround(ms * profile_->integrationRatio));
    std::vector<uint8_t> c = SpectrometerCmd::cmd_set_integration_time;
    c.push_back(static_cast<uint8_t>(v >> 24));
    c.push_back(static_cast<uint8_t>(v >> 16));
    c.push_back(static_cast<uint8_t>(v >> 8));
    c.push_back(static_cast<uint8_t>(v));
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(c, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() != 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    integrationTimeMs_ = ms;
    // 设置积分时间已由设备自动清缓存；下一次读取重新等待就绪。
    frameBufferNeedsReady_ = true;
    detectionIntegrationTimeMs_ = ms;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getIntegrationTime(double &ms)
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

terra_status_t QCATSpectrometer1402::getMinMaxIntegrationTime(double &a, double &b) const
{
    a = profile_->minIntegrationTimeMs;
    b = profile_->maxIntegrationTimeMs;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getIntegrationRatio(double &v) const
{
    v = profile_->integrationRatio;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getMinReadDataTime(double &v) const
{
    v = profile_->minReadDataTime;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getMaxIntensity(double &v) const
{
    v = profile_->maxIntensity;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getPixelCount(int &v) const
{
    v = profile_->pixelCount;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setAverageTimes(int v)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, v]() { return setAverageTimes(v); });
    if (v < 1)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    averageTimes_ = v;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setTriggerMode(int mode)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, mode]() { return setTriggerMode(mode); });
    if (mode < 0 || mode > 65535)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command;
    command.push_back(0x0A);
    command.push_back(static_cast<uint8_t>(mode >> 8));
    command.push_back(static_cast<uint8_t>(mode));
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(command, &response);
    if (status == TERRA_OK)
    {
        triggerMode_ = mode;
        frameBufferNeedsReady_ = true;
        cachedFrameCount_ = 0;
    }
    return status;
}

terra_status_t QCATSpectrometer1402::setFrameBufferNumber(int count)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, count]() { return setFrameBufferNumber(count); });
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

terra_status_t QCATSpectrometer1402::applyFrameBufferNumber(int count)
{
    if (count < 1 || count > MAX_FRAME_BUFFER_COUNT)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    // 配置或清缓存失败后，下次取谱必须重试新配置。
    detectFrameCount_ = 0;
    frameBufferNeedsReady_ = true;
    std::vector<uint8_t> c = SpectrometerCmd::cmd_set_frame_buffer;
    c.push_back(static_cast<uint8_t>(count >> 24));
    c.push_back(static_cast<uint8_t>(count >> 16));
    c.push_back(static_cast<uint8_t>(count >> 8));
    c.push_back(static_cast<uint8_t>(count));
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(c, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() != 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    // 设置帧数已由设备自动清缓存，无需再发送0B01。
    bool ready = false;
    int cachedGroups = 0;
    const terra_status_t checkStatus = checkFrameBuffer(ready, cachedGroups);
    if (checkStatus != TERRA_OK)
    {
        return checkStatus;
    }
    // 状态包中的数量是已就绪缓存组数，不是每组的采集帧数。
    if (cachedGroups < 0 || cachedGroups > MAX_READY_CACHE_GROUPS)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    detectFrameCount_ = count;
    detectionIntegrationTimeMs_ = integrationTimeMs_;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::clearFrameBuffer()
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_clear_frame_buffer, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() != 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    cachedFrameCount_ = 1;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::isSpectrumReady(bool &ready)
{
    ready = false;
    int count = 0;
    return checkFrameBuffer(ready, count);
}

terra_status_t QCATSpectrometer1402::checkFrameBuffer(bool &complete, int &count)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &complete, &count]() { return checkFrameBuffer(complete, count); });
    complete = false;
    count = 0;
    std::vector<uint8_t> response;
    const auto checkStart = std::chrono::steady_clock::now();
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_check_frame_buffer_status, &response);
    if (profileEnabled_)
    {
        ++profileChecks_;
        profileCheckMs_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - checkStart).count();
        if (status == TERRA_OK && response[2] == 0)
        {
            ++profileNotReady_;
        }
    }
    // 每次查询均打印实际收到的字节，包含错误回复或超时前已收到的部分。
    /*std::ostringstream hexResponse;
    hexResponse << "QCAT RX [0B 03]:" << std::uppercase << std::hex << std::setfill('0');
    for (size_t index = 0; index < response.size(); ++index)
    {
        hexResponse << ' ' << std::setw(2) << static_cast<unsigned int>(response[index]);
    }
    hexResponse << " status=" << std::dec << status;
    std::cout << hexResponse.str() << std::endl;*/
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response[2] != 0 && response[2] != 0x11)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    complete = response[2] == 0x11;
    count = complete ? 1 : 0;
    cachedFrameCount_ = count;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::waitForReady()
{
    const double timeout = (std::max)((std::max)(integrationTimeMs_, 10.0) * detectFrameCount_ * 4.0, 50.0);
    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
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
            return s;
        }
        // 此型号返回的是已就绪缓存组数，不能与每组采集帧数比较。
        if (s == TERRA_OK && ready && count >= 1 && count <= MAX_READY_CACHE_GROUPS)
        {
            return TERRA_OK;
        }
        if (triggerMode_ == 0 && std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count() > timeout)
        {
            return TERRA_ERR_TIMEOUT;
        }
        // 内触发短积分时由同步查询往返自然限速，避免1ms睡眠超过一组的采集周期。
        // 外触发可能长时间无数据，仍保留睡眠以限制空闲轮询负载。
        if (triggerMode_ != 0)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
}

size_t QCATSpectrometer1402::frameBytes() const
{
    return static_cast<size_t>(profile_->pixelCount * 2 + 24);
}

terra_status_t QCATSpectrometer1402::readRawFrames(int, int count, std::vector<uint8_t> &raw)
{
    raw.clear();
    readingSpectrum_ = true;
    // 作用域结束时清除接收标志，包括错误与异常退出。
    struct ReadGuard
    {
        std::atomic<bool> &flag; // 当前光谱接收状态。
        ~ReadGuard()
        {
            flag = false;
        }
    } guard{readingSpectrum_};
    if (stopRequested_ || closing_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    std::vector<uint8_t> command(1, 0x09);
    terra_status_t status = sendRawCommand(command);
    if (status != TERRA_OK)
    {
        return status;
    }
    const size_t bytes = frameBytes() * static_cast<size_t>(count);
    const int totalMs = (std::max)(5000, 3000 + static_cast<int>((bytes * 1000 + 1048575) / 1048576));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(totalMs);
    raw.reserve(bytes);
    for (int frame = 0; frame < count; ++frame)
    {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
        if (left <= 0 || stopRequested_ || closing_)
        {
            transport_->close();
            return left <= 0 ? TERRA_ERR_TIMEOUT : TERRA_ERR_DEVICE_CLOSED;
        }
        std::vector<uint8_t> received;
        status = transport_->receiveExact(received, frameBytes(), frame == 0 ? 3000 : 2000, 2000, static_cast<int>(left));
        uint32_t ticks = 0;
        uint32_t index = 0;
        if (status != TERRA_OK || received.size() != frameBytes()
            || !utils::AlgorithmHelper::parseBufferedFrameTail(received.data(), received.size(), ticks, index))
        {
            std::cerr << "QCAT spectrum receive failed: status=" << status << " frame=" << frame << '/' << count
                      << " frame_bytes=" << received.size() << '/' << frameBytes() << std::endl;
            if (status == TERRA_ERR_TIMEOUT && profileEnabled_)
            {
                profileTimeoutFrame_ = static_cast<uint64_t>(frame);
                profileTimeoutBytes_ = received.size();
            }
            transport_->close();
            return status == TERRA_OK ? TERRA_ERR_INVALID_RESPONSE : status;
        }
        raw.insert(raw.end(), received.begin(), received.end());
    }
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::decodeFrame(const uint8_t *r, size_t length, std::vector<double> &out) const
{
    if (!r || length < frameBytes())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    uint32_t ticks = 0;
    uint32_t index = 0;
    if (!utils::AlgorithmHelper::parseBufferedFrameTail(r, length, ticks, index))
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    out.assign(profile_->pixelCount, 0);
    for (int pixel = 0; pixel < profile_->pixelCount; pixel += 4)
    {
        const size_t source = static_cast<size_t>(pixel) * 2;
        const double d1 = static_cast<double>(((r[source + 1] & 0x3F) << 8) | r[source]);
        const double d2 = static_cast<double>(((r[source + 3] & 0x3F) << 8) | r[source + 2]);
        const double d3 = static_cast<double>(((r[source + 5] & 0x3F) << 8) | r[source + 4]);
        const double d4 = static_cast<double>(((r[source + 7] & 0x3F) << 8) | r[source + 6]);
        if (inverted_)
        {
            out[static_cast<size_t>(pixel)] = d4;
            out[static_cast<size_t>(pixel + 1)] = d3;
            out[static_cast<size_t>(pixel + 2)] = d2;
            out[static_cast<size_t>(pixel + 3)] = d1;
        }
        else
        {
            const size_t target = static_cast<size_t>(profile_->pixelCount - pixel - 4);
            out[target] = d1;
            out[target + 1] = d2;
            out[target + 2] = d3;
            out[target + 3] = d4;
        }
    }
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getSpectraFromFrameBuffer(std::vector<std::vector<double>> &spectra, bool autoCheck)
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

    // 单次采集即使由 C API 事务在设备线程内调用，也必须复位已完成停止的标记。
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
    do
    {
        std::lock_guard<std::recursive_mutex> lock(transactionMutex_);
        // BB仅供调试，每组读取前必须查询AA。
        {
            s = waitForReady();
            if (s == TERRA_OK)
            {
                frameBufferNeedsReady_ = false;
            }
        }
        std::vector<uint8_t> raw;
        if (s == TERRA_OK)
        {
            const auto receiveStart = std::chrono::steady_clock::now();
            s = readRawFrames(0, detectFrameCount_, raw);
            if (profileEnabled_)
            {
                profileReadMs_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - receiveStart).count();
            }
            if (s == TERRA_ERR_TIMEOUT && !stopRequested_ && !closing_)
            {
                ++profileRecoveries_;
                // TCP超时可能残留半组；先重连隔离旧流，再清缓存、等待并仅重试一次。
                transport_->close();
                s = transport_->open();
                if (s == TERRA_OK)
                {
                    const uint32_t ticks = static_cast<uint32_t>(std::llround(integrationTimeMs_ * profile_->integrationRatio));
                    const std::vector<uint8_t> request = {2, static_cast<uint8_t>(ticks >> 24), static_cast<uint8_t>(ticks >> 16),
                        static_cast<uint8_t>(ticks >> 8), static_cast<uint8_t>(ticks)};
                    std::vector<uint8_t> response;
                    s = queryRawResponse(request, &response);
                }
                if (s == TERRA_OK)
                {
                    s = setTriggerMode(triggerMode_);
                }
                if (s == TERRA_OK)
                {
                    s = applyFrameBufferNumber(detectFrameCount_);
                }
                if (s == TERRA_OK)
                {
                    s = clearFrameBuffer();
                }
                if (s == TERRA_OK)
                {
                    s = waitForReady();
                }
                if (s == TERRA_OK)
                {
                    s = readRawFrames(0, detectFrameCount_, raw);
                }
            }
        }
        if (s == TERRA_OK)
        {
            if (cachedFrameCount_ > 0)
            {
                --cachedFrameCount_;
            }
            spectra.clear();
            spectra.reserve(static_cast<size_t>(detectFrameCount_));
            if (collectFrameInfo_)
            {
                lastFrameInfos_.clear();
                lastFrameInfos_.reserve(static_cast<size_t>(detectFrameCount_));
            }
            const auto decodeStart = std::chrono::steady_clock::now();
            for (int i = 0; i < detectFrameCount_; ++i)
            {
                const uint8_t *rawFrame = raw.data() + static_cast<size_t>(i) * frameBytes();
                std::vector<double> frame;
                s = decodeFrame(rawFrame, frameBytes(), frame);
                if (s != TERRA_OK)
                {
                    break;
                }
                spectra.push_back(std::move(frame));

                if (collectFrameInfo_)
                {
                    uint32_t integrationTicks = 0;
                    uint32_t frameIndex = 0;
                    if (!utils::AlgorithmHelper::parseBufferedFrameTail(rawFrame, frameBytes(), integrationTicks, frameIndex)
                        || profile_->integrationRatio <= 0.0)
                    {
                        s = TERRA_ERR_INVALID_RESPONSE;
                        break;
                    }

                    SpectrumFrameInfo frameInfo;
                    frameInfo.integrationTimeMs = static_cast<double>(integrationTicks) / profile_->integrationRatio;
                    frameInfo.frameIndex = frameIndex;
                    lastFrameInfos_.push_back(frameInfo);
                }
            }
            if (profileEnabled_)
            {
                profileDecodeMs_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - decodeStart).count();
            }
        }
    } while (false);
    if (s != TERRA_OK)
    {
        if (frameBufferNeedsReady_)
        {
            detectFrameCount_ = 0;
        }
        spectra.clear();
        lastFrameInfos_.clear();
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

terra_status_t QCATSpectrometer1402::getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck)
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

terra_status_t QCATSpectrometer1402::getSpectrum(std::vector<double> &spectrum)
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

    // 单次采集即使由 C API 事务在设备线程内调用，也必须复位已完成停止的标记。
    if (!streamRunning_)
    {
        std::lock_guard<std::mutex> lock(callbackMutex_);
        if (closing_ || streamStopWaiters_ != 0)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        stopRequested_ = false;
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

terra_status_t QCATSpectrometer1402::restoreControlConnection()
{
    if (!opened_ || closing_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (transport_->isOpen())
    {
        return TERRA_OK;
    }
    logging::warn("QCATSpectrometer1402", "Restoring TCP control connection");
    terra_status_t status = transport_->open();
    if (status == TERRA_OK)
    {
        status = setIntegrationTime(integrationTimeMs_);
    }
    if (status == TERRA_OK)
    {
        status = setTriggerMode(triggerMode_);
    }
    if (status == TERRA_OK)
    {
        status = applyFrameBufferNumber(detectFrameCount_ > 0 ? detectFrameCount_ : frameBufferNumber_);
    }
    if (status == TERRA_OK)
    {
        status = clearFrameBuffer();
    }
    if (status != TERRA_OK)
    {
        transport_->close();
        logging::warn("QCATSpectrometer1402", "TCP control connection restore failed, status=" + std::to_string(status));
    }
    return status;
}

terra_status_t QCATSpectrometer1402::startSpectrumStreaming(const SpectrumCallback &cb)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, cb]() { return startSpectrumStreaming(cb); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (streamRunning_ || !cb)
    {
        return TERRA_ERR_STREAM_ACTIVE;
    }
    // 停止半组读取会关闭TCP；恢复必须在启动返回前完成，避免假成功后无回调。
    const terra_status_t connectionStatus = restoreControlConnection();
    if (connectionStatus != TERRA_OK)
    {
        return connectionStatus;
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

terra_status_t QCATSpectrometer1402::stopSpectrumStreaming()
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
        if (readingSpectrum_)
        {
            // 未完成的TCP组不能留给下一次命令，关闭连接取消接收。
            transport_->close();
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

terra_status_t QCATSpectrometer1402::getSpectrumStreamStatus(terra_spectrum_stream_status_t &status)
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

terra_status_t QCATSpectrometer1402::acquireStreamingSpectra()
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
        logging::warn("QCATSpectrometer1402", "Streaming batch exceeds temporary memory limit");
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
        logging::warn("QCATSpectrometer1402", "Streaming acquisition failed, status=" + std::to_string(status));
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
            logging::warn("QCATSpectrometer1402", "Streaming callback queue full; dropped frames=" + std::to_string(dropped));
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
            logging::warn("QCATSpectrometer1402", "Unable to schedule streaming acquisition, status=" + std::to_string(postStatus));
            return postStatus;
        }
    }
    return status;
}

void QCATSpectrometer1402::startCallbackDispatcher()
{
    std::lock_guard<std::mutex> lock(callbackMutex_);
    if (callbackThread_.joinable())
    {
        return;
    }
    callbackStopping_ = false;
    callbackThread_ = std::thread(&QCATSpectrometer1402::callbackLoop, this);
}

void QCATSpectrometer1402::stopCallbackDispatcher()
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

void QCATSpectrometer1402::callbackLoop()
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
            const QCATSpectrometer1402 *previousCallbackDevice = callbackDevice;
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

terra_status_t QCATSpectrometer1402::getSpectrumInversion(bool &v)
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

terra_status_t QCATSpectrometer1402::configureDetectionFrameCount()
{
    int count = frameBufferNumber_;
    if (averageTimes_ > 1)
    {
        count = frameBufferNumber_ == 1 ? averageTimes_ : (std::max)(frameBufferNumber_, averageTimes_ + 1);
    }
    if (count == detectFrameCount_ && detectionIntegrationTimeMs_ == integrationTimeMs_)
    {
        return TERRA_OK;
    }
    // 0B 02 会返回7字节确认包；必须同步读取，避免确认包混入后续0x09光谱数据。
    return applyFrameBufferNumber(count);
}

terra_status_t QCATSpectrometer1402::setSpectrumInversion(bool v)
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

terra_status_t QCATSpectrometer1402::getCCDModel(std::string &model) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &model]() { return getCCDModel(model); });
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_ccd_model, model);
    if (status == TERRA_OK)
    {
        ccdModel_ = model;
    }
    return status;
}

terra_status_t QCATSpectrometer1402::setCCDModel(const std::string &model) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &model]() { return setCCDModel(model); });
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

terra_status_t QCATSpectrometer1402::getCCDFrequency(std::string &frequency) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &frequency]() { return getCCDFrequency(frequency); });
    const terra_status_t status = readAscii(SpectrometerCmd::cmd_get_ccd_frequency, frequency);
    if (status == TERRA_OK)
    {
        ccdFrequency_ = frequency;

    }
    return status;
}

terra_status_t QCATSpectrometer1402::setCCDFrequency(const std::string &frequency) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &frequency]() { return setCCDFrequency(frequency); });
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

terra_status_t QCATSpectrometer1402::getCCDAdcBits(int &adcBits) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &adcBits]() { return getCCDAdcBits(adcBits); });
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
    if (adcBits != 14)
    {
        return TERRA_ERR_NOT_SUPPORTED;
    }
    ccdAdcBits_ = adcBits;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setCCDAdcBits(const int &adcBits) const
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &adcBits]() { return setCCDAdcBits(adcBits); });
    if (adcBits != 14)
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







terra_status_t QCATSpectrometer1402::setCcdTecEnable(const bool &enabled)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, enabled]() { return setCcdTecEnable(enabled); });
    return sendCommand(enabled ? SpectrometerCmd::cmd_set_spectrometer_ccd_tec_on
                               : SpectrometerCmd::cmd_set_spectrometer_ccd_tec_off);
}

terra_status_t QCATSpectrometer1402::setCcdTecTemperature(const int &temperature)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, temperature]() { return setCcdTecTemperature(temperature); });
    if (temperature < -255 || temperature > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_spectrometer_ccd_tec_temperature;
    command.push_back(temperature < 0 ? 1 : 0);
    command.push_back(static_cast<uint8_t>(std::abs(temperature)));
    return sendCommand(command);
}

terra_status_t QCATSpectrometer1402::getCcdTecState(std::vector<uint8_t> &state)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &state]() { return getCcdTecState(state); });
    return queryRawResponse(SpectrometerCmd::cmd_get_ccd_tec_status, &state);
}

terra_status_t QCATSpectrometer1402::getCcdTecTemperature(float &temperature)
{
    std::vector<uint8_t> state;
    const terra_status_t status = getCcdTecState(state);
    if (status != TERRA_OK)
    {
        return status;
    }
    return decodeCcdTecTemperature(state, temperature);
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
    if (!std::isfinite(microseconds) || microseconds < 0.0)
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

terra_status_t QCATSpectrometer1402::queryAscii(const std::vector<uint8_t> &command, std::string &value) const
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

terra_status_t QCATSpectrometer1402::sendAscii(const std::vector<uint8_t> &command, const std::string &value) const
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

terra_status_t QCATSpectrometer1402::queryDoubleCoefficients(const std::vector<std::vector<uint8_t>> &commands, std::vector<double> &coeffs) const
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

terra_status_t QCATSpectrometer1402::sendDoubleCoefficients(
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

terra_status_t QCATSpectrometer1402::setSerialNumber(const std::string &serialNumber)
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

terra_status_t QCATSpectrometer1402::setFirmwareVersion(const std::string &version)
{
    const terra_status_t status = sendAscii(SpectrometerCmd::cmd_set_firmware_version, version);
    if (status == TERRA_OK)
    {
        firmwareVersion_ = version;
    }
    return status;
}

terra_status_t QCATSpectrometer1402::getFpgaVersion(std::string &version)
{
    return getZynqFirmwareVersion(version);
}

terra_status_t QCATSpectrometer1402::getRamanShiftGap(int &gap)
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

terra_status_t QCATSpectrometer1402::setRamanShiftGap(int gap)
{
    std::ostringstream stream;
    stream << gap;
    return sendAscii(SpectrometerCmd::cmd_set_raman_shift_gap, stream.str());
}

terra_status_t QCATSpectrometer1402::getZynqFirmwareVersion(std::string &version)
{
    return queryAscii(SpectrometerCmd::cmd_get_firmware_version_zynq, version);
}

terra_status_t QCATSpectrometer1402::getNetDeviceIp(std::string &ip)
{
    return queryAscii(SpectrometerCmd::cmd_get_ip, ip);
}

terra_status_t QCATSpectrometer1402::getNetDevicePort(int &port)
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

terra_status_t QCATSpectrometer1402::setNetDeviceIp(const std::string &ip)
{
    return sendAscii(SpectrometerCmd::cmd_set_ip, ip);
}

terra_status_t QCATSpectrometer1402::setNetDevicePort(int port)
{
    if (port <= 0 || port > 65535)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::ostringstream stream;
    stream << port;
    return sendAscii(SpectrometerCmd::cmd_set_port, stream.str());
}

terra_status_t QCATSpectrometer1402::getExcitedWaveLength(std::string &value)
{
    return queryAscii(SpectrometerCmd::cmd_get_excitation_wavelength, value);
}

terra_status_t QCATSpectrometer1402::setExcitedWaveLength(const std::string &value)
{
    if (value.empty() || value.size() > 16)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_excitation_wavelength;
    command.insert(command.end(), value.begin(), value.end());
    return sendCommand(SpectrometerCmd::cmd_wrapper(command, 18));
}

terra_status_t QCATSpectrometer1402::getSlit(std::string &slit)
{
    return queryAscii(SpectrometerCmd::cmd_get_slit, slit);
}

terra_status_t QCATSpectrometer1402::setSlit(const std::string &slit)
{
    return sendAscii(SpectrometerCmd::cmd_set_slit, slit);
}

terra_status_t QCATSpectrometer1402::isSupportMotherboardControl(bool &value)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &value]() { return isSupportMotherboardControl(value); });
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    // QCAT-1402 不支持主板控制，直接返回设备能力。
    value = false;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setSupportMotherboardControl(bool value)
{
    std::vector<uint8_t> command = SpectrometerCmd::cmd_set_supports_motherboard_control;
    command.push_back(0xA0);
    command.push_back(value ? 0x11 : 0x00);
    return sendCommand(command);
}

terra_status_t QCATSpectrometer1402::setTriggerDelayEnable(bool enable)
{
    return sendCommand(enable ? SpectrometerCmd::cmd_set_trigger_delay_on : SpectrometerCmd::cmd_set_trigger_delay_off);
}

terra_status_t QCATSpectrometer1402::setTriggerDelayTime(double delayTime)
{
    if (delayTime <= 0.0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_trigger_delay_time, delayTime, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCATSpectrometer1402::getTriggerDelayTime(double &delayTime)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_trigger_delay_time, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
        | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    delayTime = ticks / DEVICE_CLOCK_TICKS_PER_MICROSECOND;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setLampEnable(bool enable)
{
    return sendCommand(enable ? SpectrometerCmd::cmd_set_lamp_on : SpectrometerCmd::cmd_set_lamp_off);
}

terra_status_t QCATSpectrometer1402::setLampDelayTime(double delayTime)
{
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_lamp_delay_time, delayTime, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCATSpectrometer1402::getLampDelayTime(double &delayTime)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_lamp_delay_time, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
        | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    delayTime = ticks / DEVICE_CLOCK_TICKS_PER_MICROSECOND;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setLampInterval(double interval)
{
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_lamp_delay_interval, interval, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCATSpectrometer1402::getLampInterval(double &interval)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_lamp_delay_interval, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
        | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    interval = ticks / DEVICE_CLOCK_TICKS_PER_MICROSECOND;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::setLampWidth(double width)
{
    std::vector<uint8_t> command;
    const terra_status_t status = appendTicks(SpectrometerCmd::cmd_set_lamp_delay_width, width, command);
    return status == TERRA_OK ? sendCommand(command) : status;
}

terra_status_t QCATSpectrometer1402::getLampWidth(double &width)
{
    std::vector<uint8_t> response;
    const terra_status_t status = queryRawResponse(SpectrometerCmd::cmd_get_lamp_delay_width, &response);
    if (status != TERRA_OK)
    {
        return status;
    }
    const uint32_t ticks = (static_cast<uint32_t>(response[2]) << 24) | (static_cast<uint32_t>(response[3]) << 16)
        | (static_cast<uint32_t>(response[4]) << 8) | response[5];
    width = ticks / DEVICE_CLOCK_TICKS_PER_MICROSECOND;
    return TERRA_OK;
}

terra_status_t QCATSpectrometer1402::getWavelengths(std::vector<double> &wavelengths)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &wavelengths]() { return getWavelengths(wavelengths); });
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

terra_status_t QCATSpectrometer1402::getWavenumbers(std::vector<double> &wavenumbers)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, &wavenumbers]() { return getWavenumbers(wavenumbers); });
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

terra_status_t QCATSpectrometer1402::setMotherboardPower(bool enabled)
{
    return sendCommand(enabled ? SpectrometerCmd::cmd_set_motherboard_power_on : SpectrometerCmd::cmd_set_motherboard_power_off);
}

terra_status_t QCATSpectrometer1402::getMotherboardPowerState(bool &enabled)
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
terra_status_t QCATSpectrometer1402::setActiveWavelengthCalicoeff(int groupId)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, groupId]() { return setActiveWavelengthCalicoeff(groupId); });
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

terra_status_t QCATSpectrometer1402::getWavelengthCalibrationCoefficient(std::vector<double> &coeffs)
{
    return getWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t QCATSpectrometer1402::getWavelengthCalicoeffByGroup(int groupId, std::vector<double> &coeffs)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return getWavelengthCalicoeffByGroup(groupId, coeffs); });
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

terra_status_t QCATSpectrometer1402::setWavelengthCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return setWavelengthCalicoeffByGroup(0, coeffs);
}

// 按组选择参数地址，复用本型号的传输封装。
terra_status_t QCATSpectrometer1402::setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &coeffs)
{
    QCAT1402_DISPATCH_TO_DEVICE([this, groupId, &coeffs]() { return setWavelengthCalicoeffByGroup(groupId, coeffs); });
    std::lock_guard<std::recursive_mutex> groupLock(wavelengthGroupMutex_);
    if (!WavelengthGroups::validGroup(groupId) || !WavelengthGroups::validValues(coeffs))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const terra_status_t status = restoreControlConnection();
    if (status != TERRA_OK)
    {
        return status;
    }
    return sendDoubleCoefficients(WavelengthGroups::commands(groupId, true), coeffs);
}

terra_status_t QCATSpectrometer1402::getNonlinearCalibrationCoefficient(std::vector<double> &coeffs)
{
    std::vector<double> values;
    const terra_status_t status = queryDoubleCoefficients(SpectrometerCmd::cmd_get_nonlinear_calibration_coefficient, values);
    if (status == TERRA_OK)
    {
        coeffs = values;
        nonlinearCalibrationCoefficients_ = values;
    }
    return status;
}

terra_status_t QCATSpectrometer1402::setNonlinearCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return sendDoubleCoefficients(SpectrometerCmd::cmd_set_nonlinear_calibration_coefficient, coeffs);
}

terra_status_t QCATSpectrometer1402::getRamanShiftCalibrationCoefficient(std::vector<double> &coeffs)
{
    return queryDoubleCoefficients(SpectrometerCmd::cmd_get_raman_shift_calibration_coefficient, coeffs);
}

terra_status_t QCATSpectrometer1402::setRamanShiftCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return sendDoubleCoefficients(SpectrometerCmd::cmd_set_raman_shift_calibration_coefficient, coeffs);
}

terra_status_t QCATSpectrometer1402::getNonlinearCalibrationOrder(int &order)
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

terra_status_t QCATSpectrometer1402::setNonlinearCalibrationOrder(int order)
{
    if (order < 0 || order > 255)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    return sendAscii(SpectrometerCmd::cmd_set_nonlinear_calibration_order, std::to_string(order));
}

terra_status_t QCATSpectrometer1402::getLaserPowerCalibrationCoefficient(std::vector<int> &coeffs)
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

terra_status_t QCATSpectrometer1402::setLaserPowerCalibrationCoefficient(const std::vector<int> &coeffs)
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

terra_status_t QCATSpectrometer1402::getYAxisCalibrationCoefficient(std::vector<double> &coeffs)
{
    return queryDoubleCoefficients(SpectrometerCmd::cmd_get_y_axis_calibration_coefficient, coeffs);
}

terra_status_t QCATSpectrometer1402::setYAxisCalibrationCoefficient(const std::vector<double> &coeffs)
{
    return sendDoubleCoefficients(SpectrometerCmd::cmd_set_y_axis_calibration_coefficient, coeffs);
}

terra_status_t QCATSpectrometer1402::getBadPixels(std::vector<int> &pixels)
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

terra_status_t QCATSpectrometer1402::setBadPixels(const std::vector<int> &pixels)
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

terra_status_t QCATSpectrometer1402::universalWrite(const std::vector<uint8_t> &data)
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

terra_status_t QCATSpectrometer1402::universalRead(std::vector<uint8_t> &data)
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
