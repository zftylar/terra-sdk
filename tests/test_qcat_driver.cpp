#include "../src/drivers/spectrometer/network/QCATSpectrometer1402.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <future>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>

// 模拟完整TCP字节流，验证命令长度及回复消费。
class QcatTcp : public terra::transport::ITcpTransport
{
  public:
    std::atomic<bool> opened{false}; // 模拟连接状态。
    std::atomic<bool> blockSpectrum{false}; // 控制光谱读取阻塞。
    std::atomic<bool> readWaiting{false}; // 标记已经进入阻塞接收。
    std::mutex waitMutex; // 保护阻塞等待。
    std::condition_variable waitCondition; // 关闭时唤醒接收。
    int frames = 1; // 每组帧数。
    bool badTail = false; // 注入错误帧尾。
    int reads = 0; // 09发送次数。
    std::vector<uint8_t> reply; // 待消费回复。
    size_t offset = 0; // 回复读取位置。
    /** 打开模拟连接。 */
    terra_status_t open() override
    {
        opened = true;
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
        if (!opened || c.size() != 18 || offset != reply.size())
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        reply.clear();
        offset = 0;
        if (c[0] == 5)
        {
            reply.assign(16, 0);
            if (c[1] == 0x26)
            {
                reply[0] = 14;
            }
            else if (c[1] == 0x27)
            {
                reply[0] = 0xA0;
            }
            else
            {
                const std::string text = c[1] == 0 ? "QCAT360801" : "1";
                std::copy(text.begin(), text.end(), reply.begin());
            }
        }
        else if (c[0] == 2 || c[0] == 0x0A || c[0] == 0x0B || c[0] == 0x0C)
        {
            reply.assign(16, 0);
            reply[0] = c[0];
            reply[1] = c[1];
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
                reply[2] = 0x11;
                reply[4] = 255; // BB不可信，SDK应忽略。
            }
        }
        else if (c[0] == 9)
        {
            ++reads;
            reply.assign(static_cast<size_t>(frames) * 4248, 0);
            for (int f = 0; f < frames; ++f)
            {
                const size_t base = static_cast<size_t>(f) * 4248;
                for (int p = 0; p < 2112; ++p)
                {
                    reply[base + p * 2] = static_cast<uint8_t>(p);
                    reply[base + p * 2 + 1] = static_cast<uint8_t>((p >> 8) | 0xC0);
                }
                std::vector<uint8_t> tail = {'L','Q','O','P','T','I','C','S','2','0',0,0,0,0,0,0,0,0,'2','6','Q','C','A','M'};
                tail[11] = 4;
                tail[12] = 0x93;
                tail[13] = 0xE0;
                tail[17] = static_cast<uint8_t>(f);
                for (size_t b = 0; b < 24; ++b)
                {
                    reply[base + 4224 + b] = badTail ? 0 : tail[(b / 8) * 8 + 7 - b % 8];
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
    terra_status_t receiveExact(std::vector<uint8_t> &data, size_t count, int, int, int) override
    {
        if (blockSpectrum && count == 4248)
        {
            std::unique_lock<std::mutex> lock(waitMutex);
            readWaiting = true;
            waitCondition.wait(lock, [this]() { return !opened.load(); });
            return TERRA_ERR_DEVICE_CLOSED;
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
    auto tcp = std::make_shared<QcatTcp>();
    auto profile = std::make_shared<terra::core::ModelProfile>();
    check(terra::core::getQcatModelProfile("QCAT360801", "1402", *profile));
    terra::driver::QCATSpectrometer1402 device(profile, tcp, "GLR1402BSI-M");
    check(device.open() == TERRA_OK);
    bool motherboardControlSupported = true;
    check(device.isSupportMotherboardControl(motherboardControlSupported) == TERRA_OK && !motherboardControlSupported);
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
        check(spectra[0][0] == 2108 && spectra[0][2111] == 3);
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
    check(device.getSpectrum(single) == TERRA_OK && single[0] == 2108);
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
    // 停止可能取消正在接收的半组并关闭TCP，后续用新会话验证坏帧。
    check(device.close() == TERRA_OK);
    check(device.open() == TERRA_OK);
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
    blocked->blockSpectrum = true;
    check(cancellable.startSpectrumStreaming([](const std::vector<double> &) {}) == TERRA_OK);
    const auto waitingDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!blocked->readWaiting && std::chrono::steady_clock::now() < waitingDeadline)
    {
        std::this_thread::yield();
    }
    check(blocked->readWaiting);
    const auto stopStart = std::chrono::steady_clock::now();
    check(cancellable.stopSpectrumStreaming() == TERRA_OK);
    check(std::chrono::steady_clock::now() - stopStart < std::chrono::seconds(1));
    check(!cancellable.isOpen());
    check(cancellable.setWavelengthCalibrationCoefficient({1.0, 2.0, 3.0, 4.0}) == TERRA_OK);
    check(cancellable.isOpen());
    blocked->blockSpectrum = false;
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
    std::cout << "QCAT driver tests passed\n";
}
