#include "../src/drivers/spectrometer/network/QCATSpectrometer1402.h"
#include "../src/drivers/spectrometer/network/QCATSpectrometer7031.h"
#include "../src/drivers/spectrometer/network/QCATSpectrometer1201.h"
#include "../src/drivers/spectrometer/network/QCATSpectrometer17112.h"
#include "../src/drivers/spectrometer/network/QCATSpectrometer12601.h"
#include "../src/drivers/spectrometer/network/QCATSpectrometer13496.h"
#include "../src/drivers/spectrometer/network/QCATSpectrometer11620.h"
#include "../src/utils/BadPixelCorrection.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <future>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <map>
#include <limits>

// 模拟完整TCP字节流，验证命令长度及回复消费。
class QcatTcp : public terra::transport::ITcpTransport
{
  public:
    std::atomic<bool> opened{false}; // 模拟连接状态。
    uint8_t heartbeatEnable = 0; // 模拟设备的使能字节。
    int heartbeatTimeout = 10; // 模拟设备超时秒数。
    bool unsupportedHeartbeat = false; // 模拟旧固件。
    bool noHeartbeatReply = false; // 模拟心跳配置无响应。
    bool pendingTimeout = false; // 下一次接收模拟超时。
    bool badHeartbeatReply = false; // 模拟错误回显。
    std::atomic<bool> failPing{false}; // 模拟自动心跳超时。
    std::atomic<int> pings{0}; // 统计全零心跳请求。
    std::atomic<bool> blockSpectrum{false}; // 控制光谱读取阻塞。
    std::atomic<bool> readWaiting{false}; // 标记已经进入阻塞接收。
    std::mutex waitMutex; // 保护阻塞等待。
    std::condition_variable waitCondition; // 关闭时唤醒接收。
    int notReadyChecks = 0; // 模拟连续多次缓存未就绪。
    int frames = 1; // 每组帧数。
    bool inverted = false; // 模拟设备保存的光谱反转设置。
    bool badTail = false; // 注入错误帧尾。
    int reads = 0; // 09发送次数。
    std::vector<uint8_t> reply; // 待消费回复。
    std::vector<uint8_t> tecStatus{1, 10, 25, 0x12, 0x34, 5, 6, 0, 1, 0x23, 1, 1, 10, 4, 0x56, 1}; // 完整TEC状态。
    std::vector<uint8_t> lastTecCommand; // 保留最近一条TEC请求以逐字节校验。
    int tecCommands = 0; // 统计有效TEC发送次数，验证非法温度不发送。
    std::string strayLightPoints = "0000000000000000"; // 模拟设备保存的16字节杂散光点位。
    std::vector<uint8_t> universalData; // 模拟设备持久化的通用数据。
    std::string ccdModel = "GLR1402BSI-M"; // 模拟 Flash 中的 CCD 型号，空字符串表示尚未配置。
    uint8_t adcBits = 14; // 模拟 Flash 中的 ADC 位数。
    int pixelCount = 2112; // 模拟设备每帧的像素数。
    uint8_t motherboardControl = 0xFF; // 模拟主板控制设置，FF 表示未配置。
    std::map<uint8_t, std::string> parameters{{0, "QCAT360801"}, {0x11, "3.0.0"}, {0x1F, "2"},
        {0x22, "192.168.1.10"}, {0x23, "5001"}, {0x25, "30000K"}}; // 模拟可读写的 Flash 字符串参数。
    uint32_t integrationTicks = 0; // 上一次积分时间设置指令的计数。
    size_t offset = 0; // 回复读取位置。
    /** 打开模拟连接。 */
    terra_status_t open() override
    {
        opened = true;
        pendingTimeout = false;
        heartbeatEnable = 0;
        heartbeatTimeout = 10;
        reply.clear();
        offset = 0;
        return TERRA_OK;
    }

    /** 关闭模拟连接。 */
    terra_status_t close() override
    {
        {
            std::lock_guard<std::mutex> lock(waitMutex);
            opened = false;
        }
        waitCondition.notify_all();
        return TERRA_OK;
    }

    /** 获取连接状态。 */
    bool isOpen() const override
    {
        return opened;
    }

    /** 校验请求，生成协议回复和光谱帧。 */
    terra_status_t send(const std::vector<uint8_t> &c, int) override
    {
        if (!opened || c.size() < 2 || offset != reply.size())
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        const bool universalWrite = c[0] == 0x06 && c[1] == 0xE0;
        const bool ccdTec = c.size() >= 3 && c[0] == 0x03 && c[1] == 0 && c[2] >= 0x60 && c[2] <= 0x63;
        if (c.size() != (universalWrite ? 514u : 18u))
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        reply.clear();
        offset = 0;
        if (ccdTec)
        {
            const size_t payload = c[2] == 0x62 ? 5 : 3;
            if (!std::all_of(c.begin() + payload, c.end(), [](uint8_t value) { return value == 0; }))
            {
                return TERRA_ERR_INVALID_PARAM;
            }
            lastTecCommand = c;
            ++tecCommands;
            if (c[2] == 0x63)
            {
                reply = tecStatus;
            }
            else
            {
                reply.assign(c.begin(), c.begin() + 16);
            }
            return TERRA_OK;
        }
        if (c[0] == 0x0D)
        {
            const int payload = c[1] == 2 ? 2 : (c[1] == 1 ? 1 : 0);
            if (c[1] > 3 || !std::all_of(c.begin() + 2 + payload, c.end(), [](uint8_t b) { return b == 0; }))
            {
                return TERRA_ERR_INVALID_PARAM;
            }
            reply.assign(c.begin() + 2, c.end());
            if (unsupportedHeartbeat)
            {
                reply.assign(16, 0xFF);
                reply[2] = 0x0D;
                reply[3] = c[1];
            }
            else if (c[1] == 0)
            {
                ++pings;
                pendingTimeout = failPing;
            }
            else if (c[1] == 1)
            {
                heartbeatEnable = c[2];
                if (badHeartbeatReply)
                {
                    reply[0] ^= 1;
                }
            }
            else if (c[1] == 2)
            {
                heartbeatTimeout = (c[2] << 8) | c[3];
            }
            else
            {
                pendingTimeout = noHeartbeatReply;
                reply[0] = heartbeatEnable;
                reply[1] = static_cast<uint8_t>(heartbeatTimeout >> 8);
                reply[2] = static_cast<uint8_t>(heartbeatTimeout);
            }
            return TERRA_OK;
        }
        if (universalWrite)
        {
            universalData.assign(c.begin() + 2, c.end());
            return TERRA_OK;
        }
        if (c[0] == 5)
        {
            if (c[1] == 0xE0)
            {
                reply = universalData;
                return TERRA_OK;
            }
            reply.assign(16, 0);
            if (parameters.count(c[1]) == 0 && (c[1] == 0x02 || c[1] == 0x0E || c[1] == 0x0F || (c[1] >= 0x15 && c[1] <= 0x1E)))
            {
                reply.assign(16, 0xFF);
            }
            else if (c[1] == 0x14)
            {
                if (motherboardControl == 0xFF)
                {
                    reply.assign(16, 0xFF);
                }
                else
                {
                    reply[0] = 0xA0;
                    reply[1] = motherboardControl;
                }
            }
            else if (c[1] == 0x21)
            {
                const std::string version = "1.0.0-1.0.0";
                std::copy(version.begin(), version.end(), reply.begin());
            }
            else if (c[1] == 0x24)
            {
                if (ccdModel.empty())
                {
                    reply.assign(16, 0xFF);
                }
                else
                {
                    std::copy(ccdModel.begin(), ccdModel.end(), reply.begin());
                }
            }
            else if (c[1] == 0x26)
            {
                if (adcBits == 0xFF)
                {
                    reply.assign(16, 0xFF);
                }
                else
                {
                    reply[0] = adcBits;
                }
            }
            else if (c[1] == 0x31)
            {
                std::copy(strayLightPoints.begin(), strayLightPoints.end(), reply.begin());
            }
            else if (c[1] == 0x27)
            {
                reply[0] = 0xA0;
                reply[1] = inverted ? 0x11 : 0;
            }
            else
            {
                const auto parameter = parameters.find(c[1]);
                const std::string text = parameter == parameters.end() ? "1" : parameter->second;
                std::copy(text.begin(), text.end(), reply.begin());
            }
        }
        else if (c[0] == 0x06 && c[1] == 0x14)
        {
            motherboardControl = c[3];
        }
        else if (c[0] == 0x06 && c[1] == 0x24)
        {
            ccdModel.assign(c.begin() + 2, std::find(c.begin() + 2, c.end(), 0));
        }
        else if (c[0] == 0x06 && c[1] == 0x31)
        {
            strayLightPoints.assign(c.begin() + 2, c.end());
        }
        else if (c[0] == 0x06 && c[1] == 0x27)
        {
            inverted = c[3] == 0x11;
        }
        else if (c[0] == 0x06 && c[1] == 0x26)
        {
            adcBits = c[2];
        }
        else if (c[0] == 0x06 && (parameters.count(c[1]) != 0 || c[1] == 0x0F || c[1] == 0x12 || (c[1] >= 0x15 && c[1] <= 0x1E)))
        {
            parameters[c[1]].assign(c.begin() + 2, std::find(c.begin() + 2, c.end(), 0));
        }
        else if (c[0] == 0x03)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        else if (c[0] == 2 || c[0] == 0x0A || c[0] == 0x0B || c[0] == 0x0C)
        {
            reply.assign(16, 0);
            reply[0] = c[0];
            reply[1] = c[1];
            if (c[0] == 2)
            {
                integrationTicks = (static_cast<uint32_t>(c[1]) << 24) | (static_cast<uint32_t>(c[2]) << 16)
                    | (static_cast<uint32_t>(c[3]) << 8) | c[4];
            }
            if (c[0] == 0x0C)
            {
                reply[2] = 2;
                reply[4] = 4;
                reply[5] = 0x93;
                reply[6] = 0xE0;
            }
            if (c[0] == 0x0C)
            {
                reply[2] = 2;
                reply[4] = 4;
                reply[5] = 0x93;
                reply[6] = 0xE0;
            }
            if (c[0] == 0x0B && c[1] == 2)
            {
                frames = (c[2] << 24) | (c[3] << 16) | (c[4] << 8) | c[5];
            }
            if (c[0] == 0x0B && c[1] == 3)
            {
                reply[2] = notReadyChecks > 0 ? 0 : 0x11;
                if (notReadyChecks > 0)
                {
                    --notReadyChecks;
                }
                reply[4] = 255; // BB不可信，SDK应忽略。
            }
        }
        else if (c[0] == 9)
        {
            ++reads;
            const int effectiveBits = adcBits == 0xFF && ccdModel == "7031" ? 18 : adcBits;
            const size_t bytesPerPixel = effectiveBits > 16 && effectiveBits <= 32 ? 4 : 2;
            const size_t pixelBytes = static_cast<size_t>(pixelCount) * bytesPerPixel;
            const size_t frameBytes = pixelBytes + 24;
            reply.assign(static_cast<size_t>(frames) * frameBytes, 0);
            for (int f = 0; f < frames; ++f)
            {
                const size_t base = static_cast<size_t>(f) * frameBytes;
                for (int p = 0; p < pixelCount; ++p)
                {
                    const size_t offset = base + static_cast<size_t>(p) * bytesPerPixel;
                    reply[offset] = static_cast<uint8_t>(p);
                    reply[offset + 1] = static_cast<uint8_t>((p >> 8) | 0xC0);
                    if (bytesPerPixel == 4)
                    {
                        reply[offset + 2] = 0xFD;
                        reply[offset + 3] = 0xFF;
                    }
                }
                std::vector<uint8_t> tail = {'L','Q','O','P','T','I','C','S','2','0',0,0,0,0,0,0,0,0,'2','6','Q','C','A','M'};
                tail[11] = 4;
                tail[12] = 0x93;
                tail[13] = 0xE0;
                tail[17] = static_cast<uint8_t>(f);
                for (size_t b = 0; b < 24; ++b)
                {
                    reply[base + pixelBytes + b] = badTail ? 0 : tail[(b / 8) * 8 + 7 - b % 8];
                }
            }
        }
        if (c[0] != 9 && c[0] != 0x06 && reply.empty())
        {
            reply.assign(16, 0);
        }
        return TERRA_OK;
    }

    /** 按长度消费回复，检测是否误读或残留确认包。 */
    terra_status_t receiveExact(std::vector<uint8_t> &data, size_t count, int, int, int timeout) override
    {
        if (pendingTimeout)
        {
            return timeout == 1000 ? TERRA_ERR_TIMEOUT : TERRA_ERR_INVALID_PARAM;
        }
        if (blockSpectrum && count == 4248)
        {
            std::unique_lock<std::mutex> lock(waitMutex);
            readWaiting = true;
            waitCondition.wait(lock, [this]() { return !opened.load() || !blockSpectrum.load(); });
            if (!opened)
            {
                return TERRA_ERR_DEVICE_CLOSED;
            }
        }
        if (!opened || offset + count > reply.size())
        {
            return TERRA_ERR_DEVICE_IO;
        }
        data.assign(reply.begin() + offset, reply.begin() + offset + count);
        offset += count;
        return TERRA_OK;
    }
};

// 暴露型号解码入口，在无实机条件下验证原始字节的排列和位深掩码。
template <typename Driver>
class DecodingDevice : public Driver
{
  public:
    // 以指定型号配置创建仅用于解码的设备。
    explicit DecodingDevice(const std::shared_ptr<terra::core::ModelProfile> &profile)
        : Driver(profile, std::make_shared<QcatTcp>(), profile->modelName)
    {
    }

    using Driver::decodeFrame;
};

// 校验型号默认位深下的首尾像素，覆盖批次差异和排列方向。
template <typename Driver>
bool verifyModelDecoding(const std::string &model, const std::string &serial, int bytesPerPixel, double first, double last)
{
    auto profile = std::make_shared<terra::core::ModelProfile>();
    if (!terra::core::getQcatModelProfile(serial, model, *profile))
    {
        return false;
    }
    DecodingDevice<Driver> device(profile);
    std::vector<uint8_t> raw(static_cast<size_t>(profile->pixelCount) * bytesPerPixel + 24, 0);
    for (int pixel = 0; pixel < profile->pixelCount; ++pixel)
    {
        const size_t offset = static_cast<size_t>(pixel) * bytesPerPixel;
        raw[offset] = static_cast<uint8_t>(pixel);
        raw[offset + 1] = static_cast<uint8_t>(pixel >> 8);
    }
    std::vector<double> spectrum;
    return device.decodeFrame(raw.data(), raw.size(), spectrum) == TERRA_OK
        && spectrum.size() == static_cast<size_t>(profile->pixelCount) && spectrum.front() == first && spectrum.back() == last;
}

// 逐个实例化QCAT设备类，验证继承的CCD TEC能力以及18字节发送、16字节接收。
template <typename Driver>
bool verifyQcatTecCommands(const std::string &model)
{
    auto profile = std::make_shared<terra::core::ModelProfile>();
    if (!terra::core::getQcatModelProfile("QCAT360801", model, *profile))
    {
        return false;
    }
    auto tcp = std::make_shared<QcatTcp>();
    tcp->ccdModel = model;
    Driver device(profile, tcp, model);
    if (device.open() != TERRA_OK)
    {
        return false;
    }
    std::vector<uint8_t> state;
    float temperature = 0;
    const bool valid = (device.capabilities() & TERRA_CAP_CCD_TEC) != 0
        && device.setCcdTecEnable(true) == TERRA_OK
        && tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x61, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0})
        && device.setCcdTecEnable(false) == TERRA_OK
        && tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x60, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0})
        && device.setCcdTecTemperature(-10) == TERRA_OK
        && tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x62, 1, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0})
        && device.getCcdTecState(state) == TERRA_OK && state.size() == 16 && state == tcp->tecStatus
        && tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x63, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0})
        && device.getCcdTecTemperature(temperature) == TERRA_OK && std::abs(temperature + 10.25F) < 0.001F;
    const bool closed = device.close() == TERRA_OK;
    return valid && closed;
}

// 验证初始化、触发确认、参数边界、N帧解码及无回复后查询。
int main()
{
    const auto check = [](bool ok, int line)
    {
        if (!ok)
        {
            std::cerr << "QCAT assertion failed at line " << line << std::endl;
            throw std::runtime_error("QCAT driver assertion failed");
        }
    };
#define check(condition) check((condition), __LINE__)
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer1402>("1402"));
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer11620>("11620"));
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer17112>("17112"));
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer1201>("1201"));
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer12601>("12601"));
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer13496>("13496"));
    check(verifyQcatTecCommands<terra::driver::QCATSpectrometer7031>("7031"));
    check(verifyModelDecoding<terra::driver::QCATSpectrometer17112>("17112", "QCAT360801", 2, 1148, 3));
    check(verifyModelDecoding<terra::driver::QCATSpectrometer13496>("13496", "QCAT360801", 2, 3, 4092));
    check(verifyModelDecoding<terra::driver::QCATSpectrometer12601>("12601", "QCAT360801", 4, 1042, 1));
    check(verifyModelDecoding<terra::driver::QCATSpectrometer11620>("11620", "QCAT360801", 2, 3, 508));
    check(verifyModelDecoding<terra::driver::QCATSpectrometer11620>("11620", "QCAT360500", 4, 1, 510));
    std::vector<int> correctionPoints{5, 2, 1, 2, 0, -1, 99};
    terra::utils::normalizeBadPixels(correctionPoints);
    std::vector<double> corrected{0, 100, 200, 30, 40, 500};
    terra::utils::correctBadPixels(corrected, correctionPoints, false);
    check(corrected == std::vector<double>({0, 10, 20, 30, 40, 40}));
    std::vector<double> reversed{500, 40, 30, 200, 100, 0};
    terra::utils::correctBadPixels(reversed, correctionPoints, true);
    check(reversed[0] == 40 && reversed[1] == 40 && reversed[2] == 30 && reversed[5] == 0);
    check(std::abs(reversed[3] - 20) < 1e-12 && std::abs(reversed[4] - 10) < 1e-12);
    auto tcp = std::make_shared<QcatTcp>();
    tcp->ccdModel.clear();
    tcp->adcBits = 0xFF;
    tcp->parameters[0x25] = "24000.75K";
    auto profile = std::make_shared<terra::core::ModelProfile>();
    check(terra::core::getQcatModelProfile("QCAT360801", "1402", *profile));
    terra::driver::QCATSpectrometer1402 device(profile, tcp, "GLR1402BSI-M");
    terra_heartbeat_status_t heartbeatStatus{};
    tcp->noHeartbeatReply = true;
    check(device.open() == TERRA_ERR_TIMEOUT && !tcp->isOpen());
    tcp->noHeartbeatReply = false;
    tcp->badHeartbeatReply = true;
    check(device.open() == TERRA_ERR_INVALID_RESPONSE && !tcp->isOpen());
    tcp->badHeartbeatReply = false;
    tcp->unsupportedHeartbeat = true;
    check(device.open() == TERRA_OK);
    check(device.getHeartbeatStatus(&heartbeatStatus) == TERRA_OK && !heartbeatStatus.running && heartbeatStatus.last_error == TERRA_ERR_NOT_SUPPORTED);
    check(device.close() == TERRA_OK);
    tcp->unsupportedHeartbeat = false;
    check(device.open() == TERRA_OK);
    check(tcp->heartbeatEnable == 0x11 && tcp->heartbeatTimeout == 10);
    check(device.heartbeat() == TERRA_OK && tcp->pings == 1);
    std::vector<int> strayPoints;
    check(device.setStrayLightPoints({1, 501, 2112}) == TERRA_OK);
    check(tcp->strayLightPoints == "0001050121120000");
    check(device.getStrayLightPoints(strayPoints) == TERRA_OK && strayPoints == std::vector<int>({1, 501, 2112}));
    check(device.setStrayLightPoints({}) == TERRA_OK);
    check(device.getStrayLightPoints(strayPoints) == TERRA_OK && strayPoints.empty());
    check(device.setHeartbeatTimeout(4) == TERRA_ERR_INVALID_PARAM && device.setHeartbeatTimeout(65536) == TERRA_ERR_INVALID_PARAM);
    check(device.setHeartbeatTimeout(5) == TERRA_OK && tcp->heartbeatTimeout == 5);
    check(device.setHeartbeatTimeout(65535) == TERRA_OK && tcp->heartbeatTimeout == 65535);
    check(device.setHeartbeatTimeout(513) == TERRA_OK && tcp->heartbeatTimeout == 513);
    check(device.setHeartbeatEnabled(0) == TERRA_OK && tcp->heartbeatEnable == 0);
    int enabled = 1;
    int seconds = 0;
    check(device.getHeartbeatConfig(&enabled, &seconds) == TERRA_OK && enabled == 0 && seconds == 513);
    check(device.setHeartbeatEnabled(1) == TERRA_OK);
    tcp->failPing = true;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    do
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        check(device.getHeartbeatStatus(&heartbeatStatus) == TERRA_OK);
    } while (heartbeatStatus.running && std::chrono::steady_clock::now() < deadline);
    check(!heartbeatStatus.running && heartbeatStatus.last_error == TERRA_ERR_TIMEOUT && tcp->pings == 2);
    tcp->failPing = false;
    check(device.reconnectTcp() == TERRA_OK && tcp->heartbeatEnable == 0x11 && tcp->heartbeatTimeout == 513);
    check(device.getHeartbeatStatus(&heartbeatStatus) == TERRA_OK && heartbeatStatus.running && heartbeatStatus.last_error == TERRA_OK);
    double integrationRatio = 0;
    check(device.getIntegrationRatio(integrationRatio) == TERRA_OK && integrationRatio == 24000);
    check(device.setIntegrationTime(10) == TERRA_OK && tcp->integrationTicks == 240000);
    tcp->parameters[0x25] = std::string(16, static_cast<char>(0xFF));
    check(device.close() == TERRA_OK);
    check(device.open() == TERRA_OK);
    check(device.getIntegrationRatio(integrationRatio) == TERRA_OK && integrationRatio == 30000);
    check(device.setIntegrationTime(10) == TERRA_OK && tcp->integrationTicks == 300000);
    tcp->parameters[0] = "QCAT360802";
    tcp->integrationTicks = 0;
    check(device.reconnectTcp() == TERRA_ERR_INVALID_RESPONSE && !tcp->isOpen());
    check(tcp->integrationTicks == 0);
    tcp->parameters[0] = "QCAT360801";
    check(device.reconnectTcp() == TERRA_OK && tcp->integrationTicks == 300000);
    std::vector<double> coefficients;
    check(device.getWavelengthCalibrationCoefficient(coefficients) == TERRA_OK);
    check(coefficients == std::vector<double>({1.0, 0.0, 1.0, 1.0}));
    check(device.getRamanShiftCalibrationCoefficient(coefficients) == TERRA_OK && coefficients == std::vector<double>(4, 0.0));
    check(device.getYAxisCalibrationCoefficient(coefficients) == TERRA_OK && coefficients == std::vector<double>(6, 0.0));
    std::vector<int> laserCoefficients;
    check(device.getLaserPowerCalibrationCoefficient(laserCoefficients) == TERRA_OK && laserCoefficients == std::vector<int>(4, 0));
    const std::vector<double> ramanCoefficients{1, 1, 0, 0};
    check(device.setRamanShiftCalibrationCoefficient(ramanCoefficients) == TERRA_OK);
    check(device.getRamanShiftCalibrationCoefficient(coefficients) == TERRA_OK && coefficients == ramanCoefficients);
    const std::vector<double> yCoefficients{1, 2, 3, 4, 5, 6};
    check(device.setYAxisCalibrationCoefficient(yCoefficients) == TERRA_OK);
    check(device.getYAxisCalibrationCoefficient(coefficients) == TERRA_OK && coefficients == yCoefficients);
    check(device.setWavelengthCalicoeffByGroup(1, ramanCoefficients) == TERRA_OK);
    check(device.setWavelengthCalicoeffByGroup(2, ramanCoefficients) == TERRA_OK);
    const std::vector<int> laserValues{1, 12, 123, 1234};
    check(device.setLaserPowerCalibrationCoefficient(laserValues) == TERRA_OK);
    check(device.getLaserPowerCalibrationCoefficient(laserCoefficients) == TERRA_OK && laserCoefficients == laserValues);
    const std::vector<int> badPixels{501, 1002};
    std::vector<int> badPixelReadback;
    check(device.setBadPixels(badPixels) == TERRA_OK);
    check(device.getBadPixels(badPixelReadback) == TERRA_OK && badPixelReadback == badPixels);
    int nonlinearOrder = -1;
    check(device.getNonlinearCalibrationOrder(nonlinearOrder) == TERRA_OK && nonlinearOrder == 0);
    bool motherboardPowered = true;
    check(device.getMotherboardPowerState(motherboardPowered) == TERRA_OK && !motherboardPowered);
    std::string zynqVersion;
    check(device.getZynqFirmwareVersion(zynqVersion) == TERRA_OK && zynqVersion == "1.0.0-1.0.0");
    std::string version;
    check(device.setFirmwareVersion("3.1.0") == TERRA_OK);
    check(device.getFirmwareVersion(version) == TERRA_OK && version == "3.1.0");
    check(device.setSerialNumber("QCAT360801") == TERRA_OK);
    int gap = 0;
    check(device.setRamanShiftGap(3) == TERRA_OK);
    check(device.getRamanShiftGap(gap) == TERRA_OK && gap == 3);
    std::string ip;
    int port = 0;
    check(device.setNetDeviceIp("192.168.1.10") == TERRA_OK);
    check(device.getNetDeviceIp(ip) == TERRA_OK && ip == "192.168.1.10");
    check(device.setNetDevicePort(5001) == TERRA_OK);
    check(device.getNetDevicePort(port) == TERRA_OK && port == 5001);
    std::vector<uint8_t> tecState;
    float tecTemperature = 0.0F;
    check((device.capabilities() & TERRA_CAP_CCD_TEC) != 0);
    check(device.setCcdTecEnable(true) == TERRA_OK);
    check(tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x61, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}));
    check(device.setCcdTecEnable(false) == TERRA_OK);
    check(tcp->lastTecCommand[2] == 0x60 && tcp->lastTecCommand.size() == 18);
    check(device.setCcdTecTemperature(-10) == TERRA_OK);
    check(tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x62, 1, 10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}));
    check(device.setCcdTecTemperature(20) == TERRA_OK && tcp->lastTecCommand[3] == 0 && tcp->lastTecCommand[4] == 20);
    check(device.setCcdTecTemperature(0) == TERRA_OK && tcp->lastTecCommand[3] == 0 && tcp->lastTecCommand[4] == 0);
    const int tecSent = tcp->tecCommands;
    check(device.setCcdTecTemperature(256) == TERRA_ERR_INVALID_PARAM);
    check(device.setCcdTecTemperature((std::numeric_limits<int>::min)()) == TERRA_ERR_INVALID_PARAM);
    check(tcp->tecCommands == tecSent);
    check(device.getCcdTecState(tecState) == TERRA_OK && tecState == tcp->tecStatus && tecState.size() == 16);
    check(tcp->lastTecCommand == std::vector<uint8_t>({3, 0, 0x63, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}));
    check(device.getCcdTecTemperature(tecTemperature) == TERRA_OK && std::abs(tecTemperature + 10.25F) < 0.001F);
    tcp->tecStatus[0] = 0;
    check(device.getCcdTecTemperature(tecTemperature) == TERRA_OK && std::abs(tecTemperature - 10.25F) < 0.001F);
    tcp->tecStatus[0] = 2;
    check(device.getCcdTecTemperature(tecTemperature) == TERRA_ERR_INVALID_RESPONSE);
    tcp->tecStatus[0] = 1;
    std::vector<double> unconfiguredSpectrum;
    check(device.getSpectrum(unconfiguredSpectrum) == TERRA_ERR_NOT_SUPPORTED && device.isOpen());
    check(device.setCCDModel("GLR1402BSI-M") == TERRA_OK);
    std::string configuredModel;
    check(device.getCCDModel(configuredModel) == TERRA_OK && configuredModel == "GLR1402BSI-M");
    int configuredAdcBits = 0;
    check(device.getCCDAdcBits(configuredAdcBits) == TERRA_ERR_NOT_SUPPORTED && device.isOpen());
    double maximum = 0;
    check(device.getMaxIntensity(maximum) == TERRA_OK && maximum == 65535);
    std::vector<double> adcSpectrum;
    check(device.getSpectrum(adcSpectrum) == TERRA_OK && adcSpectrum.front() == 0xC003);
    check(device.setCCDAdcBits(16) == TERRA_OK);
    check(device.getSpectrum(adcSpectrum) == TERRA_OK && adcSpectrum.back() == 0xC83C);
    check(device.setCCDAdcBits(18) == TERRA_OK);
    check(device.getMaxIntensity(maximum) == TERRA_OK && maximum == 262143);
    check(device.getSpectrum(adcSpectrum) == TERRA_OK && adcSpectrum.front() == 0x1C83E && adcSpectrum.back() == 0x1C001);
    check(device.setCCDAdcBits(33) == TERRA_ERR_INVALID_PARAM);
    check(device.setCCDAdcBits(14) == TERRA_OK);
    check(device.getCCDAdcBits(configuredAdcBits) == TERRA_OK && configuredAdcBits == 14);
    check(device.getMaxIntensity(maximum) == TERRA_OK && maximum == 16383);
    std::vector<uint8_t> universalData(512);
    for (size_t index = 0; index < universalData.size(); ++index)
    {
        universalData[index] = static_cast<uint8_t>((index + 255) / 2);
    }
    universalData[0] = 0xFF;
    universalData[1] = 0xFF;
    std::vector<uint8_t> universalReadback;
    check(device.universalWrite(std::vector<uint8_t>(511)) == TERRA_ERR_INVALID_PARAM);
    check(device.universalWrite(universalData) == TERRA_OK);
    check(device.universalRead(universalReadback) == TERRA_OK && universalReadback == universalData);
    bool motherboardControlSupported = true;
    check(device.isSupportMotherboardControl(motherboardControlSupported) == TERRA_OK && !motherboardControlSupported);
    check(device.setSupportMotherboardControl(false) == TERRA_OK);
    check(device.isSupportMotherboardControl(motherboardControlSupported) == TERRA_OK && !motherboardControlSupported);
    check(device.setSupportMotherboardControl(true) == TERRA_OK);
    check(device.isSupportMotherboardControl(motherboardControlSupported) == TERRA_OK && motherboardControlSupported);
    check(device.setTriggerMode(256) == TERRA_OK);
    check(device.setTriggerMode(65536) == TERRA_ERR_INVALID_PARAM);
    check(device.setIntegrationTime(10) == TERRA_OK);
    check(device.setIntegrationTime(12000000) == TERRA_ERR_INVALID_PARAM);
    check(device.setFrameBufferNumber(5001) == TERRA_ERR_INVALID_PARAM);
    check(device.setCcdTecEnable(true) == TERRA_OK);
    check(device.setWavelengthCalibrationCoefficient({1.0, 2.0, 3.0, 4.0}) == TERRA_OK);
    std::string serial;
    check(device.getSerialNumber(serial) == TERRA_OK && serial == "QCAT360801");
    for (int n = 1; n <= 2; ++n)
    {
        check(device.setFrameBufferNumber(n) == TERRA_OK);
        std::vector<std::vector<double>> spectra;
        check(device.getSpectraFromFrameBuffer(spectra, true) == TERRA_OK);
        check(spectra.size() == static_cast<size_t>(n) && spectra[0].size() == 2112);
        check(spectra[0][0] == 3 && spectra[0][2111] == 2108);
    }
    check(device.setFrameBufferNumber(1000) == TERRA_OK);
    std::vector<std::vector<double>> largeGroup;
    check(device.getSpectraFromFrameBuffer(largeGroup, true) == TERRA_OK && largeGroup.size() == 1000);
    check(device.setFrameBufferNumber(1) == TERRA_OK);
    std::vector<terra::driver::SpectrumFrameInfo> infos;
    check(device.setFrameBufferNumber(2) == TERRA_OK);
    check(device.getSpectraInfoFromFrameBuffer(infos, true) == TERRA_OK && infos.size() == 2);
    check(infos[0].integrationTimeMs == 10 && infos[1].frameIndex == 1 && infos[0].spectrum.size() == 2112);
    check(device.setAverageTimes(2) == TERRA_OK);
    std::vector<double> single;
    check(device.getSpectrum(single) == TERRA_OK && single[0] == 3);
    check(device.setAverageTimes(1) == TERRA_OK);
    std::promise<void> callback;
    std::atomic<bool> delivered(false);
    check(device.startSpectrumStreaming([&](const std::vector<double> &values)
    {
        if (values.size() == 2112 && !delivered.exchange(true))
        {
            callback.set_value();
        }
    }) == TERRA_OK);
    check(callback.get_future().wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    check(device.stopSpectrumStreaming() == TERRA_OK);
    terra_spectrum_stream_status_t stream = {};
    check(device.getSpectrumStreamStatus(stream) == TERRA_OK && stream.running == 0);
    // 正常停止后继续复用同一连接，真实坏帧仍应使连接失效。
    check(device.isOpen() && device.heartbeat() == TERRA_OK);
    tcp->badTail = true;
    const int before = tcp->reads;
    std::vector<std::vector<double>> spectra;
    check(device.getSpectraFromFrameBuffer(spectra, true) == TERRA_ERR_INVALID_RESPONSE);
    check(spectra.empty() && !device.isOpen());
    check(tcp->reads == before + 1);
    check(device.close() == TERRA_OK);
    auto blocked = std::make_shared<QcatTcp>();
    terra::driver::QCATSpectrometer1402 cancellable(profile, blocked, "GLR1402BSI-M");
    check(cancellable.open() == TERRA_OK);
    check(cancellable.setFrameBufferNumber(20) == TERRA_OK);
    blocked->blockSpectrum = true;
    std::atomic<int> callbacks{0};
    check(cancellable.startSpectrumStreaming([&](const std::vector<double> &) { ++callbacks; }) == TERRA_OK);
    const auto waitingDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!blocked->readWaiting && std::chrono::steady_clock::now() < waitingDeadline)
    {
        std::this_thread::yield();
    }
    check(blocked->readWaiting);
    // 在首帧接收中请求停止，等待余下 19 帧，禁止关闭连接或继续回调。
    auto stopping = std::async(std::launch::async, [&]() { return cancellable.stopSpectrumStreaming(); });
    check(stopping.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout);
    {
        std::lock_guard<std::mutex> lock(blocked->waitMutex);
        blocked->blockSpectrum = false;
    }
    blocked->waitCondition.notify_all();
    check(stopping.wait_for(std::chrono::seconds(2)) == std::future_status::ready && stopping.get() == TERRA_OK);
    check(cancellable.isOpen() && blocked->reads == 1 && callbacks == 0);
    check(cancellable.heartbeat() == TERRA_OK && cancellable.setIntegrationTime(10) == TERRA_OK);
    check(cancellable.getSpectrum(single) == TERRA_OK && single.size() == 2112);
    std::promise<void> restarted;
    std::atomic<bool> firstRestartCallback{true};
    check(cancellable.startSpectrumStreaming([&](const std::vector<double> &)
    {
        if (firstRestartCallback.exchange(false))
        {
            restarted.set_value();
        }
    }) == TERRA_OK);
    check(restarted.get_future().wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    check(cancellable.stopSpectrumStreaming() == TERRA_OK);
    check(cancellable.close() == TERRA_OK);
    auto tcp1201 = std::make_shared<QcatTcp>();
    tcp1201->ccdModel = "1201";
    tcp1201->pixelCount = 1080;
    tcp1201->adcBits = 0xFF;
    auto profile1201 = std::make_shared<terra::core::ModelProfile>();
    check(terra::core::getQcatModelProfile("QCAT360801", "1201", *profile1201));
    check(profile1201->maxIntegrationTimeMs == 143165.0);
    terra::driver::QCATSpectrometer1201 device1201(profile1201, tcp1201, "1201");
    check(device1201.open() == TERRA_OK);
    check(device1201.getSpectrum(single) == TERRA_OK && single.size() == 1080);
    check(tcp1201->reply.size() == 2184 && single.front() == 3 && single.back() == 1076);
    check(device1201.setCCDAdcBits(16) == TERRA_OK);
    check(device1201.setFrameBufferNumber(2) == TERRA_OK);
    check(device1201.getSpectraInfoFromFrameBuffer(infos, true) == TERRA_OK && infos.size() == 2);
    check(tcp1201->reply.size() == 4368 && infos[1].frameIndex == 1 && infos[1].spectrum.front() == 0xC003);
    check(device1201.setIntegrationTime(0.7) == TERRA_OK);
    tcp1201->notReadyChecks = 80;
    check(device1201.getSpectrum(single) == TERRA_OK && single.size() == 1080);
    tcp1201->notReadyChecks = 100000;
    const int readsBeforeTimeout = tcp1201->reads;
    check(device1201.getSpectrum(single) == TERRA_ERR_TIMEOUT && tcp1201->reads == readsBeforeTimeout && device1201.isOpen());
    tcp1201->notReadyChecks = 0;
    check(device1201.getSpectrum(single) == TERRA_OK && single.size() == 1080);
    check(device1201.close() == TERRA_OK);
    auto tcp7031 = std::make_shared<QcatTcp>();
    tcp7031->ccdModel = "7031";
    tcp7031->pixelCount = 1044;
    tcp7031->parameters[0x25] = "300K";
    tcp7031->adcBits = 0xFF;
    auto profile7031 = std::make_shared<terra::core::ModelProfile>();
    check(terra::core::getQcatModelProfile("QCAT360801", "7031", *profile7031));
    terra::driver::QCATSpectrometer7031 device7031(profile7031, tcp7031, "7031");
    check(device7031.open() == TERRA_OK);
    check(device7031.setIntegrationTime(10) == TERRA_OK && tcp7031->integrationTicks == 3000);
    // Flash 位深未配置时使用型号默认的 18 位，核对每两个像素交换及高位掩码。
    check(device7031.getSpectrum(single) == TERRA_OK && single.size() == 1044);
    check(tcp7031->reply.size() == 4200 && single.front() == 0x1C001 && single.back() == 0x1C412);
    check(device7031.setSpectrumInversion(true) == TERRA_OK);
    check(device7031.getSpectrum(single) == TERRA_OK && single.front() == 0x1C412 && single.back() == 0x1C001);
    check(device7031.setCCDAdcBits(16) == TERRA_OK);
    check(device7031.getSpectrum(single) == TERRA_OK);
    check(single.front() == 0xC003 && single.back() == 0xC410);
    check(tcp7031->reply.size() == 2112);
    check(device7031.setSpectrumInversion(false) == TERRA_OK);
    check(device7031.getSpectrum(single) == TERRA_OK && single.front() == 0xC410 && single.back() == 0xC003);
    check(device7031.setCCDAdcBits(18) == TERRA_OK);
    check(device7031.setFrameBufferNumber(2) == TERRA_OK);
    check(device7031.getSpectraInfoFromFrameBuffer(infos, true) == TERRA_OK && infos.size() == 2);
    check(tcp7031->reply.size() == 8400 && infos[1].frameIndex == 1 && infos[1].spectrum.size() == 1044);
    check(device7031.close() == TERRA_OK);
    std::cout << "QCAT driver tests passed\n";
}
