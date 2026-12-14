/** @file test_qcam_17112_simulated.cpp
 * @brief 使用可控 UDP 传输验证 QCAM 并发和异常边界，不访问真实设备。
 */
#if defined(QCAM_TEST_11620)
#include "drivers/spectrometer/network/QCAMSpectrometer11620.h"
#elif defined(QCAM_TEST_1201)
#include "drivers/spectrometer/network/QCAMSpectrometer1201.h"
#elif defined(QCAM_TEST_12601)
#include "drivers/spectrometer/network/QCAMSpectrometer12601.h"
#elif defined(QCAM_TEST_13496)
#include "drivers/spectrometer/network/QCAMSpectrometer13496.h"
#elif defined(QCAM_TEST_7031)
#include "drivers/spectrometer/network/QCAMSpectrometer7031.h"
#else
#include "drivers/spectrometer/network/QCAMSpectrometer17112.h"
#endif
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <iostream>
#include <mutex>
#include <thread>
#include <vector>

namespace
{
#if defined(QCAM_TEST_11620)
using QCAMSpectrometer17112 = terra::driver::QCAMSpectrometer11620;
#elif defined(QCAM_TEST_1201)
using QCAMSpectrometer17112 = terra::driver::QCAMSpectrometer1201;
#elif defined(QCAM_TEST_12601)
using QCAMSpectrometer17112 = terra::driver::QCAMSpectrometer12601;
#elif defined(QCAM_TEST_13496)
using QCAMSpectrometer17112 = terra::driver::QCAMSpectrometer13496;
#elif defined(QCAM_TEST_7031)
using QCAMSpectrometer17112 = terra::driver::QCAMSpectrometer7031;
#else
using terra::driver::QCAMSpectrometer17112;
#endif

// 模拟 QCAM 协议，支持受控帧序号、阻塞和读取失败。
class SimulatedUdp : public terra::transport::IUdpTransport
{
public:
  terra_status_t open() override
  {
    opened_ = true;
    return TERRA_OK;
  }
  terra_status_t close() override
  {
    opened_ = false;
    releaseRead();
    return TERRA_OK;
  }
  bool isOpen() const override
  {
    return opened_;
  }
  terra_status_t send(const std::vector<uint8_t> &data) override
  {
    if (!opened_ || disconnected_)
    {
      return TERRA_ERR_DEVICE_IO;
    }
    command_ = data;
    return TERRA_OK;
  }
  terra_status_t receive(std::vector<uint8_t> &data, int) override
  {
    if (disconnected_)
    {
      return TERRA_ERR_DEVICE_IO;
    }
    if (command_.size() >= 2 && command_[0] == 0x0B && command_[1] == 0x03)
    {
      if (invalidReadyResponses_ > 0)
      {
        --invalidReadyResponses_;
        data = {0};
        return TERRA_OK;
      }
#if defined(QCAM_TEST_11620)
      data = {0x0B, 0x03, static_cast<uint8_t>(ready_ ? 0x11 : 0), 0, 1, 0, 0};
#else
      data = {0x0B, 0x03, 0, 0, static_cast<uint8_t>(ready_ ? 1 : 0), 0, 0};
#endif
    }
    else if (!command_.empty() && command_[0] == 0x02)
    {
      data.assign(7, 0);
    }
 #if defined(QCAM_TEST_11620)
    else if (!command_.empty() && command_[0] == 0x09)
    {
      return receiveExact(data, 1152 * 2 + 24, 0, 0, 0);
    }
#endif
    else if (command_.size() >= 2 && command_[0] == 0x0B)
    {
      data = {0x0B, command_[1], 0, 0, 0, 0, 0};
    }
    else
    {
      const char *text = command_.size() >= 2 && command_[0] == 0x05 && command_[1] == 0x00 ? "QCAM360812" : "1";
      data.assign(text, text + std::char_traits<char>::length(text));
    }
    return TERRA_OK;
  }
  terra_status_t receiveExact(std::vector<uint8_t> &data, size_t bytes, int, int, int) override
  {
    ++attempts_;
    if (fault_ != TERRA_OK || disconnected_)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      return disconnected_ ? TERRA_ERR_DEVICE_IO : static_cast<terra_status_t>(fault_.load());
    }
    const int frame = ++frames_;
    if (waitFirstCallback_ && frame == 2)
    {
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait(lock,
                      [this]()
                      {
                        return firstCallbackSeen_ || released_;
                      });
    }
    if (blockAt_ > 0 && frame >= blockAt_)
    {
      std::unique_lock<std::mutex> lock(mutex_);
      blocked_ = true;
      condition_.notify_all();
      condition_.wait(lock,
                      [this]()
                      {
                        return released_;
                      });
    }
    data.assign(bytes, 0);
    for (size_t index = 0; index + 1 < bytes - 24; index += 2)
    {
      data[index] = static_cast<uint8_t>(frame & 0xFF);
      data[index + 1] = static_cast<uint8_t>((frame >> 8) & 0x0F);
    }
    return TERRA_OK;
  }
  terra_status_t drainReceiveBuffer() override
  {
    return disconnected_ ? TERRA_ERR_DEVICE_IO : TERRA_OK;
  }
  std::string remoteIp() const override
  {
    return "127.0.0.1";
  }
  int remotePort() const override
  {
    return 5001;
  }
  std::string localIp() const override
  {
    return "127.0.0.1";
  }
  // 设置第几次读取时暂停，以便检查待回调队列。
  void blockAt(int frame)
  {
    blockAt_ = frame;
  }
  // 在生成第二帧前等待首帧回调进入，确保丢帧顺序可重复。
  void waitForFirstCallback()
  {
    waitFirstCallback_ = true;
  }
  // 通知模拟传输首帧回调已经开始。
  void markFirstCallback()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    firstCallbackSeen_ = true;
    condition_.notify_all();
  }
  // 等待模拟读取进入暂停点。
  bool waitBlocked()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return condition_.wait_for(lock, std::chrono::seconds(5),
                               [this]()
                               {
                                 return blocked_;
                               });
  }
  // 允许暂停的读取继续执行。
  void releaseRead()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    released_ = true;
    condition_.notify_all();
  }
  std::atomic<int> invalidReadyResponses_{0}; // 模拟就绪查询返回无效响应后恢复。
  std::atomic<bool> ready_{true}; // 模拟外部触发到达前缓存尚未就绪。
  std::atomic<int> attempts_{0};          // 原始数据读取次数。
  std::atomic<int> fault_{TERRA_OK};      // 模拟原始数据读取错误。
  std::atomic<bool> disconnected_{false}; // 模拟设备断连。
private:
  std::atomic<bool> opened_{false};   // 模拟传输是否已打开。
  std::vector<uint8_t> command_;      // 最近发送的命令，由设备线程独占。
  std::atomic<int> frames_{0};        // 已生成的模拟帧编号。
  int blockAt_ = 0;                   // 指定需要暂停的帧编号。
  bool waitFirstCallback_ = false;    // 是否在第二帧前等待首帧回调。
  std::mutex mutex_;                  // 保护暂停读取的状态。
  std::condition_variable condition_; // 通知暂停及恢复读取。
  bool blocked_ = false;              // 读取是否到达暂停点。
  bool released_ = false;             // 是否允许读取继续。
  bool firstCallbackSeen_ = false;    // 首帧回调是否已经开始。
};

// 使用截止时间等待测试状态，避免依赖固定执行速度。
template <typename Predicate> bool waitUntil(Predicate predicate, int milliseconds = 5000)
{
  const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
  while (!predicate() && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return predicate();
}

// 创建与 17112 相同像素数的测试设备。
std::shared_ptr<QCAMSpectrometer17112> makeDevice(const std::shared_ptr<SimulatedUdp> &transport)
{
  std::shared_ptr<terra::core::ModelProfile> profile(new terra::core::ModelProfile());
  profile->pixelCount = 1152;
  profile->integrationRatio = 25000;
  profile->minIntegrationTimeMs = 0.006;
  profile->maxIntegrationTimeMs = 12000000;
  return std::shared_ptr<QCAMSpectrometer17112>(new QCAMSpectrometer17112(profile, transport, "17112"));
}

// 阻塞第一帧并暂停第100帧，验证待分发的32帧恰好是最近帧。
bool testFrameOrder()
{
  std::shared_ptr<SimulatedUdp> transport(new SimulatedUdp());
  transport->blockAt(100);
  transport->waitForFirstCallback();
  std::shared_ptr<QCAMSpectrometer17112> device = makeDevice(transport);
  if (device->open() != TERRA_OK)
  {
    return false;
  }
  std::mutex mutex;
  std::condition_variable condition;
  bool release = false;
  std::vector<int> received;
  const terra_status_t status = device->startSpectrumStreaming(
      [&](const std::vector<double> &spectrum)
      {
        std::unique_lock<std::mutex> lock(mutex);
        received.push_back(static_cast<int>(spectrum[0]));
        condition.notify_all();
        if (received.size() == 1)
        {
          transport->markFirstCallback();
          condition.wait(lock,
                         [&]()
                         {
                           return release;
                         });
        }
      });
  const bool blocked = status == TERRA_OK && transport->waitBlocked();
  terra_spectrum_stream_status_t streamStatus{};
  const terra_status_t snapshot = device->getSpectrumStreamStatus(streamStatus);
  const bool dropped = snapshot == TERRA_OK && streamStatus.running == 1 && streamStatus.last_error == TERRA_OK
      && streamStatus.dropped_frames == 66;
  {
    std::lock_guard<std::mutex> lock(mutex);
    release = true;
    condition.notify_all();
  }
  bool receivedAll = false;
  {
    std::unique_lock<std::mutex> lock(mutex);
    receivedAll = condition.wait_for(lock, std::chrono::seconds(5),
                                     [&]()
                                     {
                                       return received.size() >= 33;
                                     });
  }
  bool ordered = blocked && receivedAll;
  {
    std::lock_guard<std::mutex> lock(mutex);
    ordered = ordered && received[0] == 1;
    for (size_t index = 1; ordered && index < 33; ++index)
    {
      ordered = received[index] == static_cast<int>(index) + 67;
    }
  }
  transport->releaseRead();
  const terra_status_t stop = device->stopSpectrumStreaming();
  const terra_status_t close = device->close();
  return ordered && dropped && stop == TERRA_OK && close == TERRA_OK;
}

// 队列填满时验证设备读接口拒绝新请求，关闭可取消等待任务。
bool testSaturationClose()
{
  std::shared_ptr<SimulatedUdp> transport(new SimulatedUdp());
  std::shared_ptr<QCAMSpectrometer17112> device = makeDevice(transport);
  if (device->open() != TERRA_OK)
  {
    return false;
  }
  std::promise<void> entered;
  std::promise<void> release;
  const std::shared_future<void> signal = release.get_future().share();
  terra::driver::DeviceCommandExecutor &executor = device->deviceOperationExecutor();
  executor.post(
      [&]()
      {
        entered.set_value();
        signal.wait();
        return TERRA_OK;
      });
  entered.get_future().wait();
  std::atomic<int> ran(0);
  for (int index = 0; index < 128; ++index)
  {
    if (executor.post(
            [&]()
            {
              ++ran;
              return TERRA_OK;
            }) != TERRA_OK)
    {
      release.set_value();
      device->close();
      return false;
    }
  }
  std::string serial;
  const terra_status_t full = device->getSerialNumber(serial);
  std::future<terra_status_t> closing = std::async(std::launch::async,
                                                   [&]()
                                                   {
                                                     return device->close();
                                                   });
  const bool rejected = waitUntil(
      [&]()
      {
        return device->getSerialNumber(serial) == TERRA_ERR_DEVICE_CLOSED;
      });
  release.set_value();
  return full == TERRA_ERR_BUSY && rejected && closing.get() == TERRA_OK && ran == 0;
}

// 连续采集的回调执行期间，并发停止和关闭必须在释放回调后结束。
bool testConcurrentStopClose()
{
  std::shared_ptr<SimulatedUdp> transport(new SimulatedUdp());
  std::shared_ptr<QCAMSpectrometer17112> device = makeDevice(transport);
  if (device->open() != TERRA_OK)
  {
    return false;
  }
  std::promise<void> callbackEntered;
  std::promise<void> callbackRelease;
  const std::shared_future<void> signal = callbackRelease.get_future().share();
  std::atomic<int> count(0);
  const terra_status_t start = device->startSpectrumStreaming(
      [&](const std::vector<double> &)
      {
        if (++count == 1)
        {
          callbackEntered.set_value();
          signal.wait();
        }
      });
  if (start != TERRA_OK || callbackEntered.get_future().wait_for(std::chrono::seconds(5)) != std::future_status::ready)
  {
    callbackRelease.set_value();
    device->close();
    return false;
  }
  std::future<terra_status_t> stopA = std::async(std::launch::async,
                                                 [&]()
                                                 {
                                                   return device->stopSpectrumStreaming();
                                                 });
  std::future<terra_status_t> stopB = std::async(std::launch::async,
                                                 [&]()
                                                 {
                                                   return device->stopSpectrumStreaming();
                                                 });
  std::future<terra_status_t> closeA = std::async(std::launch::async,
                                                  [&]()
                                                  {
                                                    return device->close();
                                                  });
  std::future<terra_status_t> closeB = std::async(std::launch::async,
                                                  [&]()
                                                  {
                                                    return device->close();
                                                  });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  callbackRelease.set_value();
  const terra_status_t first = stopA.get();
  const terra_status_t second = stopB.get();
  const terra_status_t firstClose = closeA.get();
  const terra_status_t secondClose = closeB.get();
  const int afterClose = count;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  return (first == TERRA_OK || first == TERRA_ERR_DEVICE_CLOSED) && (second == TERRA_OK || second == TERRA_ERR_DEVICE_CLOSED) &&
         firstClose == TERRA_OK && secondClose == TERRA_OK && afterClose == count;
}

// 验证原始读取超时和断连不会产生虚假的成功回调，且仍可停止与关闭。
bool testFaults()
{
  std::shared_ptr<SimulatedUdp> transport(new SimulatedUdp());
  std::shared_ptr<QCAMSpectrometer17112> device = makeDevice(transport);
  if (device->open() != TERRA_OK)
  {
    return false;
  }
  std::atomic<int> callbacks(0);
  transport->fault_ = TERRA_ERR_TIMEOUT;
  std::vector<double> spectrum;
  const terra_status_t singleTimeout = device->getSpectrum(spectrum);
  const int priorAttempts = transport->attempts_;
  const terra_status_t start = device->startSpectrumStreaming(
      [&](const std::vector<double> &)
      {
        ++callbacks;
      });
  terra_spectrum_stream_status_t streamStatus{};
  const bool attempted = waitUntil(
      [&]()
      {
        return device->getSpectrumStreamStatus(streamStatus) == TERRA_OK && streamStatus.running == 0
            && streamStatus.last_error == TERRA_ERR_TIMEOUT;
      });
  const bool timeoutObserved = transport->attempts_ > priorAttempts && streamStatus.dropped_frames == 0;
  const terra_status_t stop = device->stopSpectrumStreaming();
  terra_spectrum_stream_status_t stoppedStatus{};
  const bool retained = device->getSpectrumStreamStatus(stoppedStatus) == TERRA_OK && stoppedStatus.last_error == TERRA_ERR_TIMEOUT;
  transport->fault_ = TERRA_OK;
  transport->blockAt(1);
  const terra_status_t restart = device->startSpectrumStreaming([](const std::vector<double> &) {});
  const bool restartBlocked = transport->waitBlocked();
  terra_spectrum_stream_status_t restartedStatus{};
  const bool reset = device->getSpectrumStreamStatus(restartedStatus) == TERRA_OK && restartedStatus.running == 1
      && restartedStatus.last_error == TERRA_OK && restartedStatus.dropped_frames == 0;
  transport->releaseRead();
  const terra_status_t restartStop = device->stopSpectrumStreaming();
  transport->disconnected_ = true;
  std::string serial;
  const terra_status_t disconnected = device->getSerialNumber(serial);
  const terra_status_t close = device->close();
  return singleTimeout == TERRA_ERR_TIMEOUT && start == TERRA_OK && attempted && timeoutObserved && retained && stop == TERRA_OK
      && restart == TERRA_OK && restartBlocked && reset && restartStop == TERRA_OK && callbacks == 0
      && disconnected == TERRA_ERR_DEVICE_IO && close == TERRA_OK;
}

// 验证超出临时内存上限后不会读取原始批次，流可再次启动及停止。
bool testMemoryLimit()
{
  std::shared_ptr<SimulatedUdp> transport(new SimulatedUdp());
  std::shared_ptr<QCAMSpectrometer17112> device = makeDevice(transport);
  if (device->open() != TERRA_OK || device->setFrameBufferNumber(10000) != TERRA_OK)
  {
    return false;
  }
  const terra_status_t start = device->startSpectrumStreaming(
      [](const std::vector<double> &)
      {
      });
  terra_spectrum_stream_status_t streamStatus{};
  const bool limitObserved = waitUntil([&]()
  {
    return device->getSpectrumStreamStatus(streamStatus) == TERRA_OK && streamStatus.running == 0
        && streamStatus.last_error == TERRA_ERR_INVALID_PARAM;
  });
  terra_status_t restart = TERRA_ERR_STREAM_ACTIVE;
  const bool stopped = waitUntil(
      [&]()
      {
        restart = device->startSpectrumStreaming(
            [](const std::vector<double> &)
            {
            });
        return restart == TERRA_OK;
      });
  const terra_status_t stop = device->stopSpectrumStreaming();
  const int reads = transport->attempts_;
  const terra_status_t close = device->close();
  return start == TERRA_OK && limitObserved && stopped && stop == TERRA_OK && reads == 0 && close == TERRA_OK;
}
} // namespace

// 验证外触发延迟到达、内触发超时以及无触发时的停止和关闭。
bool testExternalTriggerWait()
{
    std::shared_ptr<SimulatedUdp> transport(new SimulatedUdp());
    const auto device = makeDevice(transport);
    if (device->open() != TERRA_OK || device->setIntegrationTime(10) != TERRA_OK || device->setTriggerMode(1) != TERRA_OK)
    {
        return false;
    }
    transport->ready_ = false;
    auto pending = std::async(std::launch::async, [&]()
    {
        std::vector<double> spectrum;
        return device->getSpectrum(spectrum);
    });
    const bool waited = pending.wait_for(std::chrono::milliseconds(250)) == std::future_status::timeout;
    transport->invalidReadyResponses_ = 2;
    transport->ready_ = true;
    const bool triggered = pending.get() == TERRA_OK;
    device->setTriggerMode(0);
    transport->ready_ = false;
    std::vector<double> spectrum;
    const bool timedOut = device->getSpectrum(spectrum) == TERRA_ERR_TIMEOUT;
    device->setTriggerMode(1);
    std::atomic<int> callbacks(0);
    device->startSpectrumStreaming([&](const std::vector<double> &) { ++callbacks; });
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    terra_spectrum_stream_status_t state{};
    const bool running = device->getSpectrumStreamStatus(state) == TERRA_OK && state.running;
    const bool stopped = device->stopSpectrumStreaming() == TERRA_OK;
    const bool cleanStop = device->getSpectrumStreamStatus(state) == TERRA_OK && state.last_error == TERRA_OK && !state.running;
    // 模拟 C API 事务已进入设备线程后执行高速单帧读取，100ms积分、1秒一次触发，共10帧。
    device->setIntegrationTime(100);
    bool freshAfterStop = true;
    for (int frame = 0; frame < 10; ++frame)
    {
        transport->ready_ = false;
        auto fresh = std::async(std::launch::async, [&]()
        {
            return device->deviceOperationExecutor().execute([&]()
            {
                const terra_status_t clear = device->clearFrameBuffer();
                std::vector<double> data;
                return clear == TERRA_OK ? device->getSpectrum(data) : clear;
            });
        });
        const bool waiting = fresh.wait_for(std::chrono::seconds(1)) == std::future_status::timeout;
        transport->ready_ = true;
        const terra_status_t status = fresh.get();
        freshAfterStop = freshAfterStop && waiting && status == TERRA_OK;
        std::cerr << "fresh frame=" << frame << " waited=" << waiting << " status=" << status << "\n";
    }
    transport->ready_ = false;
    device->startSpectrumStreaming([](const std::vector<double> &) {});
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    const bool closed = device->close() == TERRA_OK;
    std::cerr << "trigger checks: waited=" << waited << " triggered=" << triggered << " timedOut=" << timedOut
              << " running=" << running << " stopped=" << stopped << " cleanStop=" << cleanStop << " closed=" << closed
              << " callbacks=" << callbacks << "\n";
    return waited && triggered && timedOut && running && stopped && cleanStop && closed && freshAfterStop && callbacks == 0;
}

// 验证经 C API 相同的设备事务路径，在停止后仍能读取单帧和帧缓存。
bool testFreshTransactionAfterStop()
{
    const auto transport = std::make_shared<SimulatedUdp>();
    const auto device = makeDevice(transport);
    if (device->open() != TERRA_OK)
    {
        return false;
    }
    device->stopSpectrumStreaming();
    transport->ready_ = true;
    const auto single = device->deviceOperationExecutor().execute([&]()
    {
        const auto clear = device->clearFrameBuffer();
        std::vector<double> spectrum;
        return clear == TERRA_OK ? device->getSpectrum(spectrum) : clear;
    });
    device->stopSpectrumStreaming();
    const auto buffered = device->deviceOperationExecutor().execute([&]()
    {
        std::vector<std::vector<double>> spectra;
        return device->getSpectraFromFrameBuffer(spectra, true);
    });
    const auto closed = device->close();
    std::vector<double> spectrum;
    const auto afterClose = device->getSpectrum(spectrum);
    std::cout << "fresh_after_stop single=" << single << " buffered=" << buffered << " after_close=" << afterClose << std::endl;
    return single == TERRA_OK && buffered == TERRA_OK && closed == TERRA_OK && afterClose == TERRA_ERR_DEVICE_CLOSED;
}

int main()
{
    if (!testFreshTransactionAfterStop()) { return 1; }
    if (!testExternalTriggerWait())
    {
        std::cerr << "External trigger wait test failed\n";
        return 1;
    }
  const bool frames = testFrameOrder();
  const bool saturation = testSaturationClose();
  const bool faults = testFaults();
  const bool memory = testMemoryLimit();
  const bool concurrent = testConcurrentStopClose();
  std::cout << "frame_order=" << frames << " saturation_close=" << saturation << " faults=" << faults << " memory_limit=" << memory
            << " concurrent_stop_close=" << concurrent << std::endl;
  return frames && saturation && faults && memory && concurrent ? 0 : 1;
}
