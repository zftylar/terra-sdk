/** @file test_serial_laser_concurrency.cpp
 * @brief 使用模拟串口验证并发关闭时命令取消和关发射顺序。
 */
#include "drivers/laser/SerialLaser.h"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>

namespace
{
// 模拟串口和可暂停的读写事务，不控制真实激光器。
class FakeSerial : public terra::transport::ISerialTransport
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
        ++closes_;
        return TERRA_OK;
    }
    bool isOpen() const override
    {
        return opened_;
    }
    terra_status_t write(const std::vector<uint8_t> &data, int) override
    {
        if (!opened_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (data.size() >= 3 && data[0] == 3 && data[1] == 0 && data[2] == 0x30)
        {
            ++laserOff_;
            if (failOff_)
            {
                return TERRA_ERR_DEVICE_IO;
            }
        }
        return TERRA_OK;
    }
    terra_status_t read(std::vector<uint8_t> &, int, int &actual, int) override
    {
        actual = 0;
        return TERRA_ERR_NOT_SUPPORTED;
    }
    terra_status_t transfer(const std::vector<uint8_t> &, std::vector<uint8_t> &response, int, int) override
    {
        if (block_)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            entered_ = true;
            condition_.notify_all();
            condition_.wait(lock,
                            [this]()
                            {
                                return released_;
                            });
        }
        const std::string text = "785";
        response.assign(text.begin(), text.end());
        return TERRA_OK;
    }
    void getSerialNumber(std::string &value) override
    {
        value = "785";
    }
    const std::string &portName() const override
    {
        return port_;
    }
    // 等待已经开始的模拟设备事务。
    bool waitEntered()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, std::chrono::seconds(3),
                                   [this]()
                                   {
                                       return entered_;
                                   });
    }
    // 允许事务返回。
    void release()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        released_ = true;
        condition_.notify_all();
    }
    std::atomic<bool> block_{false}; // 是否暂停事务。
    std::atomic<int> laserOff_{0};   // 关发射命令次数。
    std::atomic<int> closes_{0};     // 关闭串口次数。
    bool failOff_ = false; // 是否模拟关发射命令失败。
  private:
    std::atomic<bool> opened_{false};   // 串口打开状态。
    std::mutex mutex_;                  // 保护暂停状态。
    std::condition_variable condition_; // 协调测试线程。
    bool entered_ = false;              // 事务已进入。
    bool released_ = false;             // 事务允许继续。
    const std::string port_ = "mock";   // 模拟串口名称。
};
} // namespace

int main()
{
    std::shared_ptr<FakeSerial> transport(new FakeSerial());
    terra::driver::SerialLaser driver(transport);
    if (driver.open() != TERRA_OK)
    {
        std::cerr << "模拟串口初始化失败\n";
        return 1;
    }
    transport->block_ = true;
    std::future<terra_status_t> running = std::async(std::launch::async,
                                                     [&]()
                                                     {
                                                         std::string value;
                                                         return driver.getSerialNumber(value);
                                                     });
    if (!transport->waitEntered())
    {
        transport->release();
        driver.close();
        return 1;
    }
    std::future<terra_status_t> pending = std::async(std::launch::async,
                                                     [&]()
                                                     {
                                                         std::string value;
                                                         return driver.getFirmwareVersion(value);
                                                     });
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    std::future<terra_status_t> closing = std::async(std::launch::async,
                                                     [&]()
                                                     {
                                                         return driver.close();
                                                     });
    const bool pendingDone = pending.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
    transport->release();
    const terra_status_t runningStatus = running.get();
    const terra_status_t pendingStatus = pending.get();
    const terra_status_t closeStatus = closing.get();
    const bool ok = pendingDone && runningStatus == TERRA_OK && pendingStatus == TERRA_ERR_DEVICE_CLOSED && closeStatus == TERRA_OK &&
                    transport->laserOff_ == 1 && transport->closes_ == 1;
    std::cout << "running=" << runningStatus << " pending=" << pendingStatus << " close=" << closeStatus << " laser_off=" << transport->laserOff_
              << " transport_close=" << transport->closes_ << std::endl;
    std::shared_ptr<FakeSerial> failingTransport(new FakeSerial());
    terra::driver::SerialLaser failingDriver(failingTransport);
    if (failingDriver.open() != TERRA_OK)
    {
        return 1;
    }
    failingTransport->failOff_ = true;
    const terra_status_t failure = failingDriver.close();
    const bool failureReported = failure == TERRA_ERR_DEVICE_IO && failingTransport->laserOff_ == 1
        && failingTransport->closes_ == 1 && !failingTransport->isOpen();
    return ok && failureReported ? 0 : 1;
}
