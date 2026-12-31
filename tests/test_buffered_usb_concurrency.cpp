#include "drivers/spectrometer/usb/UnknownSpectrometer.h"
/** @file test_buffered_usb_concurrency.cpp
 * @brief 使用可控 USB 传输验证多缓存光谱仪的队列和关闭行为。
 */
#include "drivers/spectrometer/usb/GODPSpectrometer.h"
#include "drivers/spectrometer/usb/QMHSSpectrometer.h"
#include "drivers/spectrometer/usb/TREHSpectrometer.h"
#include "drivers/spectrometer/usb/RAPISpectrometer.h"
#include "drivers/spectrometer/usb/GODZSpectrometer.h"
#include "drivers/spectrometer/usb/TRESSpectrometer.h"
#include "drivers/raman/B7BPRaman.h"
#include <terra/terra.h>
#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <memory>
#include <thread>

namespace
{
// 用于验证驱动调度，不依赖实际 USB 硬件。
class FakeUsb : public terra::transport::IUsbTransport
{
  public:
    std::string serial_ = "TEST1234"; // 可配置业务序列号，供通用驱动匹配型号。
    terra_status_t open() override
    {
        opened_ = true;
        return TERRA_OK;
    }
    terra_status_t close() override
    {
        opened_ = false;
        return TERRA_OK;
    }
    bool isOpen() const override
    {
        return opened_;
    }
    terra_status_t write(const std::vector<uint8_t> &data, int) override
    {
        command_ = data;
        if (data.size() >= 3 && data[0] == 0x03 && data[1] == 0x00 && data[2] == 0x00)
        {
            ++laserOffCount_;
            if (failLaserOff_)
            {
                return TERRA_ERR_DEVICE_IO;
            }
        }
        if (data.size() >= 3 && data[0] == 0x03 && data[1] == 0x00 && data[2] == 0x10)
        {
            ++powerOffCount_;
            if (failPowerOff_)
            {
                return TERRA_ERR_DEVICE_IO;
            }
        }
        return opened_ ? TERRA_OK : TERRA_ERR_DEVICE_CLOSED;
    }
    terra_status_t writeNoVerify(const std::vector<uint8_t> &data, int delay) override
    {
        return write(data, delay);
    }
    terra_status_t read(std::vector<uint8_t> &data, int expected, int &actual, int) override
    {
        actual = 0;
        if (failRead_)
        {
            return TERRA_ERR_TIMEOUT;
        }
        data.assign(static_cast<size_t>(expected), 0);
        if (!command_.empty() && command_[0] != 0x09)
        {
            std::copy(command_.begin(), command_.begin() + (std::min)(command_.size(), data.size()), data.begin());
        }
        if (command_.size() >= 2 && command_[0] == 0x0B && expected >= 2)
        {
            data[0] = command_[0];
            data[1] = command_[1];
        }
        if (command_.size() >= 2 && command_[0] == 0x0B && command_[1] == 0x03 && expected >= 5)
        {
            if (invalidReadyResponses_ > 0)
            {
                --invalidReadyResponses_;
                actual = 1;
                data.resize(1);
                return TERRA_OK;
            }
            data[2] = ready_ ? 0x11 : 0;
            data[4] = 1;
        }
        actual = expected;
        return TERRA_OK;
    }
    terra_status_t bulkRead(uint8_t, std::vector<uint8_t> &data, int expected, int &actual, int timeout) override
    {
        return read(data, expected, actual, timeout);
    }
    terra_status_t controlTransfer(uint8_t request, std::vector<uint8_t> &response, int) override
    {
        response.assign(16, 0);
        response[4] = 0xAA;
        if (request == 0xDD)
        {
            if (invalidReadyResponses_ > 0)
            {
                --invalidReadyResponses_;
                response.clear();
                return TERRA_ERR_INVALID_RESPONSE;
            }
            response[0] = ready_ ? 0x11 : 0;
        }
        if (request == 0xD3)
        {
            // 前四字节为 1000 tick，尾部填入不同数据以验证解析位置。
            response[2] = 0x03;
            response[3] = 0xE8;
            response[12] = 0x12;
            response[13] = 0x34;
            response[14] = 0x56;
            response[15] = 0x78;
        }
        return TERRA_OK;
    }
    terra_status_t transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response, int length, int) override
    {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        response.assign(static_cast<size_t>(length), 0);
        if (request.size() >= 2 && request[0] == 0x05 && request[1] == 0x00)
        {
            const std::string serial(serial_);
            std::copy(serial.begin(), serial.end(), response.begin());
        }
        else if (request.size() >= 2 && request[0] == 0x05 && request[1] == 0x14)
        {
            response[0] = 0xA0;
            response[1] = motherboardSupported_ ? 0x11 : 0;
        }
        else if (request.size() >= 2 && request[0] == 0x0B && request[1] == 0x03)
        {
            if (invalidReadyResponses_ > 0)
            {
                --invalidReadyResponses_;
                response.resize(1);
                return TERRA_OK;
            }
            response[2] = ready_ ? 0x11 : 0;
            response[4] = 1;
        }
        else if (request.size() >= 2 && request[0] == 0x05)
        {
            response[0] = '1';
        }
        return TERRA_OK;
    }
    void getSerialNumber(std::string &serial) override
    {
        serial = "TEST1234";
    }
    std::atomic<bool> ready_{true}; // 模拟外部触发是否已经到达。
    std::atomic<int> invalidReadyResponses_{0}; // 模拟短状态响应后恢复。
    std::atomic<bool> failRead_{true};  // 是否模拟读取超时。
    bool motherboardSupported_ = false; // 是否模拟支持主板电源控制。
    std::atomic<int> powerOffCount_{0}; // 已收到的主板关闭命令次数。
    bool failPowerOff_ = false; // 是否模拟主板断电命令失败。
    bool failLaserOff_ = false; // 是否模拟关闭激光失败。
    std::atomic<int> laserOffCount_{0}; // 已发送的关激光命令数。
  private:
    std::atomic<bool> opened_{false}; // 模拟连接状态。
    std::vector<uint8_t> command_;    // 设备线程最近发送的命令。
};

// 分别验证队列容量、关闭优先和设备状态。
template <typename Driver> bool testDriver(bool verifyPowerOff = false)
{
    std::shared_ptr<terra::core::ModelProfile> profile(new terra::core::ModelProfile());
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    std::shared_ptr<FakeUsb> usb(new FakeUsb());
    usb->motherboardSupported_ = verifyPowerOff;
    Driver driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    terra_spectrum_stream_status_t state{};
    const bool initial = driver.getSpectrumStreamStatus(state) == TERRA_OK && state.running == 0 && state.dropped_frames == 0;
    std::atomic<int> callbacks(0);
    const terra_status_t streamStart = driver.startSpectrumStreaming(
        [&](const std::vector<double> &)
        {
            ++callbacks;
        });
    const std::chrono::steady_clock::time_point streamDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < streamDeadline)
    {
        if (driver.getSpectrumStreamStatus(state) == TERRA_OK && !state.running && state.last_error != TERRA_OK)
        {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const bool streamFailed = streamStart == TERRA_OK && state.running == 0 && state.last_error == TERRA_ERR_TIMEOUT && callbacks == 0;
    const terra_status_t stopStatus = driver.stopSpectrumStreaming();
    usb->failRead_ = false;
    std::promise<terra_status_t> stoppedInsideCallback;
    std::future<terra_status_t> selfStop = stoppedInsideCallback.get_future();
    const terra_status_t restartStatus = driver.startSpectrumStreaming(
        [&](const std::vector<double> &)
        {
            if (++callbacks == 1)
            {
                stoppedInsideCallback.set_value(driver.stopSpectrumStreaming());
            }
        });
    const bool callbackStopped = selfStop.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    const terra_status_t selfStatus = callbackStopped ? selfStop.get() : TERRA_ERR_TIMEOUT;
    const terra_status_t waitStatus = driver.stopSpectrumStreaming();
    std::promise<void> callbackRelease;
    const std::shared_future<void> callbackSignal = callbackRelease.get_future().share();
    std::atomic<bool> callbackEntered(false);
    const terra_status_t slowStart = driver.startSpectrumStreaming(
        [&](const std::vector<double> &)
        {
            callbackEntered = true;
            callbackSignal.wait();
        });
    const std::chrono::steady_clock::time_point dropDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < dropDeadline)
    {
        if (driver.getSpectrumStreamStatus(state) == TERRA_OK && state.dropped_frames > 0)
        {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const bool dropped = slowStart == TERRA_OK && callbackEntered && state.running && state.dropped_frames > 0;
    std::future<terra_status_t> slowStop = std::async(std::launch::async,
                                                      [&]()
                                                      {
                                                          return driver.stopSpectrumStreaming();
                                                      });
    const bool waited = slowStop.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout;
    callbackRelease.set_value();
    const terra_status_t slowStopStatus = slowStop.get();
    terra::driver::DeviceCommandExecutor &executor = driver.deviceOperationExecutor();
    std::promise<void> entered;
    std::promise<void> release;
    std::shared_future<void> signal = release.get_future().share();
    executor.post(
        [&]()
        {
            entered.set_value();
            signal.wait();
            return TERRA_OK;
        });
    entered.get_future().wait();
    std::atomic<int> ran(0);
    bool filled = true;
    for (int index = 0; index < 128; ++index)
    {
        filled = filled && executor.post(
                               [&]()
                               {
                                   ++ran;
                                   return TERRA_OK;
                               }) == TERRA_OK;
    }
    const terra_status_t overflow = executor.post(
        []()
        {
            return TERRA_OK;
        });
    std::future<terra_status_t> closing = std::async(std::launch::async,
                                                     [&]()
                                                     {
                                                         return driver.close();
                                                     });
    terra_status_t rejected = TERRA_ERR_BUSY;
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (rejected != TERRA_ERR_DEVICE_CLOSED && std::chrono::steady_clock::now() < deadline)
    {
        rejected = executor.post(
            []()
            {
                return TERRA_OK;
            });
        std::this_thread::yield();
    }
    release.set_value();
    const terra_status_t closeStatus = closing.get();
    std::cerr << "checks " << initial << streamFailed << " stop=" << stopStatus << " restart=" << restartStatus
              << " callback=" << callbackStopped << " self=" << selfStatus << " wait=" << waitStatus << " callbacks=" << callbacks
              << " dropped=" << dropped << " waited=" << waited << " slow=" << slowStopStatus << " filled=" << filled
              << " overflow=" << overflow << " rejected=" << rejected << " close=" << closeStatus << " ran=" << ran << std::endl;
    return initial && streamFailed && stopStatus == TERRA_OK && restartStatus == TERRA_OK && callbackStopped && selfStatus == TERRA_OK &&
           waitStatus == TERRA_OK && callbacks == 1 && dropped && waited && slowStopStatus == TERRA_OK && filled && overflow == TERRA_ERR_BUSY &&
           rejected == TERRA_ERR_DEVICE_CLOSED && closeStatus == TERRA_OK && ran == 0 && !usb->isOpen() &&
           (!verifyPowerOff || usb->powerOffCount_ == 1);
}

// 验证 GODP 断电命令失败时报告错误，同时释放 USB 连接。
bool testPowerOffFailure()
{
    std::shared_ptr<terra::core::ModelProfile> profile(new terra::core::ModelProfile());
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    std::shared_ptr<FakeUsb> usb(new FakeUsb());
    usb->motherboardSupported_ = true;
    terra::driver::GODPSpectrometer driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    usb->failPowerOff_ = true;
    return driver.close() == TERRA_ERR_DEVICE_IO && usb->powerOffCount_ == 1 && !usb->isOpen();
}

// 验证 B7BP 关激光失败时保留错误且仍释放 USB 连接。
bool testRamanCloseFailure()
{
    std::shared_ptr<terra::core::ModelProfile> profile(new terra::core::ModelProfile());
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    std::shared_ptr<FakeUsb> usb(new FakeUsb());
    terra::driver::B7BPRaman driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    usb->failLaserOff_ = true;
    return driver.close() == TERRA_ERR_DEVICE_IO && usb->laserOffCount_ == 1 && !usb->isOpen();
}

// 验证 B7BP 从 D3 响应前四字节解析积分时间。
bool testRamanIntegrationResponse()
{
    std::shared_ptr<terra::core::ModelProfile> profile(new terra::core::ModelProfile());
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    std::shared_ptr<FakeUsb> usb(new FakeUsb());
    terra::driver::B7BPRaman driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    double value = 0;
    const terra_status_t status = driver.getIntegrationTime(value);
    return status == TERRA_OK && value == 1.0 && driver.close() == TERRA_OK;
}

// 验证执行中的回调、并发停止和并发关闭能够协调完成。
template <typename Driver> bool testStopCloseRace()
{
    std::shared_ptr<terra::core::ModelProfile> profile(new terra::core::ModelProfile());
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    std::shared_ptr<FakeUsb> usb(new FakeUsb());
    usb->failRead_ = false;
    Driver driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    std::promise<void> entered;
    std::promise<void> release;
    std::shared_future<void> signal = release.get_future().share();
    std::atomic<int> count(0);
    const terra_status_t start = driver.startSpectrumStreaming([&](const std::vector<double> &)
    {
        if (++count == 1)
        {
            entered.set_value();
            signal.wait();
        }
    });
    if (start != TERRA_OK || entered.get_future().wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
        release.set_value();
        driver.close();
        return false;
    }
    std::future<terra_status_t> stopA = std::async(std::launch::async, [&]() { return driver.stopSpectrumStreaming(); });
    std::future<terra_status_t> stopB = std::async(std::launch::async, [&]() { return driver.stopSpectrumStreaming(); });
    std::future<terra_status_t> closeA = std::async(std::launch::async, [&]() { return driver.close(); });
    std::future<terra_status_t> closeB = std::async(std::launch::async, [&]() { return driver.close(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    release.set_value();
    const terra_status_t first = stopA.get();
    const terra_status_t second = stopB.get();
    const terra_status_t closeFirst = closeA.get();
    const terra_status_t closeSecond = closeB.get();
    const int afterClose = count;
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    return (first == TERRA_OK || first == TERRA_ERR_DEVICE_CLOSED)
        && (second == TERRA_OK || second == TERRA_ERR_DEVICE_CLOSED)
        && closeFirst == TERRA_OK && closeSecond == TERRA_OK && count == afterClose && !usb->isOpen();
}
// 验证外触发延迟、无效响应重试、内触发超时和无触发时的停止、关闭。
template <typename Driver> bool testBufferedExternalTrigger()
{
    auto profile = std::make_shared<terra::core::ModelProfile>();
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    auto usb = std::make_shared<FakeUsb>();
    Driver driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    usb->failRead_ = false;
    if (driver.setIntegrationTime(1) != TERRA_OK || driver.setTriggerMode(1) != TERRA_OK)
    {
        return false;
    }
    usb->ready_ = false;
    auto pending = std::async(std::launch::async, [&driver]()
    {
        std::vector<double> spectrum;
        return driver.getSpectrum(spectrum);
    });
    const bool waited = pending.wait_for(std::chrono::milliseconds(1200)) == std::future_status::timeout;
    usb->invalidReadyResponses_ = 2;
    usb->ready_ = true;
    const bool triggered = pending.get() == TERRA_OK;
    driver.setTriggerMode(0);
    // RAPI 的短积分就绪等待没有总超时；用长积分验证超时分支，避免测试永久等待。
    if (driver.setIntegrationTime(20) != TERRA_OK)
    {
        return false;
    }
    usb->ready_ = false;
    std::vector<double> spectrum;
    const bool timedOut = driver.getSpectrum(spectrum) == TERRA_ERR_TIMEOUT;
    driver.setTriggerMode(1);
    driver.startSpectrumStreaming([](const std::vector<double> &) {});
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    const bool stopped = driver.stopSpectrumStreaming() == TERRA_OK;
    terra_spectrum_stream_status_t state{};
    const bool clean = driver.getSpectrumStreamStatus(state) == TERRA_OK && !state.running && state.last_error == TERRA_OK;
    driver.startSpectrumStreaming([](const std::vector<double> &) {});
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    const bool closed = driver.close() == TERRA_OK;
    return waited && triggered && timedOut && stopped && clean && closed;
}
// 验证停止后经设备事务执行的单帧、帧缓存读取不会误报 DEVICE_CLOSED。
template <typename Driver> bool testFreshAfterStop()
{
    auto profile = std::make_shared<terra::core::ModelProfile>();
    profile->modelName = "RAPI";
    profile->pixelCount = 512;
    profile->integrationRatio = 1000;
    profile->minIntegrationTimeMs = 1;
    profile->maxIntegrationTimeMs = 10000;
    auto usb = std::make_shared<FakeUsb>();
    usb->serial_ = "RAPI210503";
    Driver driver(profile, usb);
    if (driver.open() != TERRA_OK)
    {
        return false;
    }
    usb->failRead_ = false;
    driver.stopSpectrumStreaming();
    std::vector<double> spectrum;
    const auto single = driver.deviceOperationExecutor().execute([&]()
    {
        const auto clear = driver.clearFrameBuffer();
        return clear == TERRA_OK ? driver.getSpectrum(spectrum) : clear;
    });
    driver.stopSpectrumStreaming();
    std::vector<std::vector<double>> spectra;
    const auto buffered = driver.deviceOperationExecutor().execute([&]() { return driver.getSpectraFromFrameBuffer(spectra, true); });
    std::cout << "fresh_after_stop single=" << single << " buffered=" << buffered << std::endl;
    const auto close = driver.close();
    const auto afterClose = driver.getSpectrum(spectrum);
    return single == TERRA_OK && buffered == TERRA_OK && close == TERRA_OK && afterClose == TERRA_ERR_DEVICE_CLOSED;
}
} // namespace

int main()
{
    bool fresh = true;
    std::cout << "UnknownSpectrometer ";
    fresh = testFreshAfterStop<terra::driver::UnknownSpectrometer>() && fresh;
    std::cout << "GODPSpectrometer ";
    fresh = testFreshAfterStop<terra::driver::GODPSpectrometer>() && fresh;
    std::cout << "QMHSSpectrometer ";
    fresh = testFreshAfterStop<terra::driver::QMHSSpectrometer>() && fresh;
    std::cout << "TREHSpectrometer ";
    fresh = testFreshAfterStop<terra::driver::TREHSpectrometer>() && fresh;
    std::cout << "RAPISpectrometer ";
    fresh = testFreshAfterStop<terra::driver::RAPISpectrometer>() && fresh;
    std::cout << "GODZSpectrometer ";
    fresh = testFreshAfterStop<terra::driver::GODZSpectrometer>() && fresh;
    std::cout << "TRESSpectrometer ";
    fresh = testFreshAfterStop<terra::driver::TRESSpectrometer>() && fresh;
    std::cout << "B7BPRaman ";
    fresh = testFreshAfterStop<terra::driver::B7BPRaman>() && fresh;
    if (!fresh)
    {
        return 1;
    }

    if (!testBufferedExternalTrigger<terra::driver::GODPSpectrometer>()
        || !testBufferedExternalTrigger<terra::driver::QMHSSpectrometer>()
        || !testBufferedExternalTrigger<terra::driver::TREHSpectrometer>()
        || !testBufferedExternalTrigger<terra::driver::RAPISpectrometer>()
        || !testBufferedExternalTrigger<terra::driver::GODZSpectrometer>()
        || !testBufferedExternalTrigger<terra::driver::TRESSpectrometer>()
        || !testBufferedExternalTrigger<terra::driver::B7BPRaman>())
    {
        std::cerr << "Buffered external trigger test failed" << std::endl;
        return 1;
    }

    // 验证模式参数校验、无设备时切换及退出后的再次切换。
    if (terra_set_factory_mode(2) != TERRA_ERR_INVALID_PARAM || terra_set_factory_mode(1) != TERRA_OK
        || terra_shutdown() != TERRA_OK || terra_set_factory_mode(0) != TERRA_OK)
    {
        return 1;
    }
    const bool godp = testDriver<terra::driver::GODPSpectrometer>(true);
    const bool qmhs = testDriver<terra::driver::QMHSSpectrometer>();
    const bool treh = testDriver<terra::driver::TREHSpectrometer>();
    const bool rapi = testDriver<terra::driver::RAPISpectrometer>();
    const bool godz = testDriver<terra::driver::GODZSpectrometer>();
    const bool tres = testDriver<terra::driver::TRESSpectrometer>();
    const bool raman = testDriver<terra::driver::B7BPRaman>();
    const bool powerFailure = testPowerOffFailure();
    const bool ramanFailure = testRamanCloseFailure();
    const bool ramanIntegration = testRamanIntegrationResponse();
    const bool races = testStopCloseRace<terra::driver::GODPSpectrometer>()
        && testStopCloseRace<terra::driver::QMHSSpectrometer>() && testStopCloseRace<terra::driver::TREHSpectrometer>()
        && testStopCloseRace<terra::driver::RAPISpectrometer>() && testStopCloseRace<terra::driver::GODZSpectrometer>()
        && testStopCloseRace<terra::driver::TRESSpectrometer>() && testStopCloseRace<terra::driver::B7BPRaman>();
    std::cout << "GODP=" << godp << " QMHS=" << qmhs << " TREH=" << treh << " power_failure=" << powerFailure << std::endl;
    std::cout << "RAPI=" << rapi << " GODZ=" << godz << " TRES=" << tres << " B7BP=" << raman << std::endl;
    std::cout << "stop_close_races=" << races << std::endl;
    return godp && qmhs && treh && rapi && godz && tres && raman && powerFailure && ramanFailure && ramanIntegration && races ? 0 : 1;
}
