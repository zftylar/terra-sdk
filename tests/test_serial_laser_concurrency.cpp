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
        if (data.size() >= 4 && data[0] == 0x04 && data[1] == 0x06)
        {
            // 记录 PWM 功率命令写入的驱动等级，用于比较不同锚点下的插值结果。
            pwmPower_ = (static_cast<int>(data[2]) << 8) | static_cast<int>(data[3]);
        }
        if (data.size() >= 3 && data[0] == 0x03 && data[2] == 0x22)
        {
            ++shutterOn_;
        }
        if (data.size() >= 3 && data[0] == 0x03 && data[2] == 0x23)
        {
            ++shutterOff_;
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
    terra_status_t transfer(const std::vector<uint8_t> &command, std::vector<uint8_t> &response, int, int) override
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
        if (command.size() >= 2 && command[1] == 0x11 && shortFirmware_)
        {
            response = firmwareReply_;
            return firmwareStatus_;
        }
        if (command.size() >= 2 && command[0] == 0x05 && command[1] == 0x0F)
        {
            // 模拟功率校正系数查询的 16 字节 ASCII 回复。
            response.assign(coefficientsReply_.begin(), coefficientsReply_.end());
            return TERRA_OK;
        }
        if (command.size() >= 2 && command[0] == 0x05 && (command[1] == 0x30 || command[1] == 0x15))
        {
            // 模拟功率标尺锚点查询：05 30 为通用命令，05 15 为 8.1.0/8.1.1 固件命令。
            ++anchorQueries_;
            lastAnchorCommand_ = command[1];
            if (anchorStatus_ != TERRA_OK)
            {
                return anchorStatus_;
            }
            response.assign(anchorsReply_.begin(), anchorsReply_.end());
            return TERRA_OK;
        }
        if (modelTest_ && command.size() >= 2 && command[1] == 0x05 && failWavelength_)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        const std::string text = !modelTest_ ? "785"
            : (command[1] == 0 ? serial_ : (command[1] == 0x05 ? wavelength_ : firmware_));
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
    bool shortFirmware_ = false; // 模拟固定长度版本查询的短回复。
    std::vector<uint8_t> firmwareReply_; // 模拟超时前实际接收的版本字节。
    terra_status_t firmwareStatus_ = TERRA_ERR_TIMEOUT; // 模拟版本查询返回状态。
    bool modelTest_ = false; // 启用型号及波长模拟回复。
    bool failWavelength_ = false; // 模拟旧固件不支持波长查询。
    std::string serial_ = "TB12260001"; // 测试型号序列号。
    std::string wavelength_ = "1270"; // 设备保存的实际激发波长。
    std::string firmware_ = "3.0.0"; // 模拟设备返回的固件版本。
    std::string coefficientsReply_ = "1200024003200420"; // 模拟系数查询的 16 字节 ASCII 回复。
    std::string anchorsReply_ = "0010003000600090"; // 模拟锚点查询的 16 字节 ASCII 回复。
    terra_status_t anchorStatus_ = TERRA_OK; // 模拟锚点查询返回状态。
    std::atomic<int> anchorQueries_{0}; // 锚点查询次数。
    uint8_t lastAnchorCommand_ = 0; // 最近一次锚点查询的子命令。
    int pwmPower_ = -1; // 最近一次 PWM 功率命令写入的驱动等级。
    std::atomic<int> shutterOn_{0}; // 开快门命令次数。
    std::atomic<int> shutterOff_{0}; // 关快门命令次数。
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
    for (int scenario = 0; scenario < 5; ++scenario)
    {
        auto transport = std::make_shared<FakeSerial>();
        transport->shortFirmware_ = true;
        transport->firmwareReply_.assign(scenario == 1 ? 14 : 15, 0);
        const std::string version = "V2.5.1";
        std::copy(version.begin(), version.end(), transport->firmwareReply_.begin());
        if (scenario == 2)
        {
            transport->firmwareReply_[3] = 0xFF;
        }
        if (scenario == 3)
        {
            transport->firmwareStatus_ = TERRA_ERR_DEVICE_IO;
        }
        if (scenario == 4)
        {
            transport->firmwareReply_.assign(15, 0);
        }
        terra::driver::SerialLaser laser(transport);
        const terra_status_t status = laser.open();
        std::cerr << "firmware scenario=" << scenario << " status=" << status << std::endl;
        if ((scenario == 0) != (status == TERRA_OK))
        {
            return 1;
        }
        if (scenario == 0)
        {
            std::string actual;
            if (laser.getFirmwareVersion(actual) != TERRA_OK || actual != version)
            {
                return 1;
            }
        }
    }

    for (const std::string &serial : {"TB12260001", "TB13260001", "TB65260001"})
    {
        auto transport = std::make_shared<FakeSerial>();
        transport->modelTest_ = true;
        transport->serial_ = serial;
        transport->wavelength_ = serial.substr(0, 4) == "TB12" ? "1270" : "1330";
        terra::driver::SerialLaser laser(transport);
        std::string wavelength;
        if (laser.open() != TERRA_OK || laser.getExcitedWaveLength(wavelength) != TERRA_OK || wavelength != transport->wavelength_)
        {
            return 1;
        }
        transport->failWavelength_ = true;
        const std::string expected = serial.substr(0, 4) == "TB12" ? "1290" : (serial.substr(0, 4) == "TB13" ? "1310" : "650");
        if (laser.getExcitedWaveLength(wavelength) != TERRA_OK || wavelength != expected)
        {
            return 1;
        }
    }

    // 锚点命令按 USB 段固件版本选择：8.1.0 与 8.1.1 使用 05 15，其他版本使用 05 30。
    for (const std::string &firmware : {"8.1.0", "8.1.1", "4.0.0-8.1.1", "8.3.0", "3.0.0"})
    {
        auto transport = std::make_shared<FakeSerial>();
        transport->modelTest_ = true;
        transport->serial_ = "TB12260001";
        transport->firmware_ = firmware;
        terra::driver::SerialLaser laser(transport);
        const bool legacy = firmware == "8.1.0" || firmware == "8.1.1" || firmware == "4.0.0-8.1.1";
        if (laser.open() != TERRA_OK || transport->anchorQueries_ != 1 || transport->lastAnchorCommand_ != (legacy ? 0x15 : 0x30))
        {
            std::cerr << "anchor version scenario failed: firmware=" << firmware
                      << " queries=" << transport->anchorQueries_
                      << " command=" << static_cast<int>(transport->lastAnchorCommand_) << std::endl;
            return 1;
        }
    }

    // 设备锚点优先：读到合法锚点与读取失败回退型号锚点时，功率插值结果应不同。
    int deviceAnchorsLevel = -1;
    int fallbackAnchorsLevel = -1;
    for (const bool useDeviceAnchors : {true, false})
    {
        auto transport = std::make_shared<FakeSerial>();
        transport->modelTest_ = true;
        transport->serial_ = "TB12260001";
        transport->anchorStatus_ = useDeviceAnchors ? TERRA_OK : TERRA_ERR_TIMEOUT;
        terra::driver::SerialLaser laser(transport);
        if (laser.open() != TERRA_OK || laser.setLaserPower(50) != TERRA_OK)
        {
            std::cerr << "anchor priority scenario failed: use_device=" << useDeviceAnchors << std::endl;
            return 1;
        }
        if (useDeviceAnchors)
        {
            deviceAnchorsLevel = transport->pwmPower_;
        }
        else
        {
            fallbackAnchorsLevel = transport->pwmPower_;
        }
    }
    if (deviceAnchorsLevel <= 0 || fallbackAnchorsLevel <= 0 || deviceAnchorsLevel == fallbackAnchorsLevel)
    {
        std::cerr << "anchor priority not applied: device=" << deviceAnchorsLevel << " fallback=" << fallbackAnchorsLevel
                  << std::endl;
        return 1;
    }

    // 锚点非法时同样回退型号锚点，且读取接口应拒绝非法写入。
    {
        auto transport = std::make_shared<FakeSerial>();
        transport->modelTest_ = true;
        transport->serial_ = "TB12260001";
        transport->anchorsReply_ = "0005010003000200"; // 非法：末两位不是递增序列。
        terra::driver::SerialLaser laser(transport);
        std::vector<int> anchors;
        if (laser.open() != TERRA_OK || laser.getLaserPowerCalibrationAnchors(anchors) != TERRA_ERR_INVALID_RESPONSE)
        {
            std::cerr << "invalid anchors reply should be rejected\n";
            return 1;
        }
        if (laser.setLaserPowerCalibrationAnchors({20, 40, 70}) != TERRA_ERR_INVALID_PARAM)
        {
            std::cerr << "anchor count check failed\n";
            return 1;
        }
        if (laser.setLaserPowerCalibrationAnchors({20, 40, 70, 70}) != TERRA_ERR_INVALID_PARAM)
        {
            std::cerr << "anchor increasing check failed\n";
            return 1;
        }
        if (laser.setLaserPowerCalibrationAnchors({0, 40, 70, 100}) != TERRA_ERR_INVALID_PARAM)
        {
            std::cerr << "anchor range check failed\n";
            return 1;
        }
    }

    // shutter 开关使用两条无返回的 03 短命令。
    {
        auto transport = std::make_shared<FakeSerial>();
        transport->modelTest_ = true;
        terra::driver::SerialLaser laser(transport);
        if (laser.open() != TERRA_OK || laser.setLaserShutterOn() != TERRA_OK || laser.setLaserShutterOff() != TERRA_OK ||
            transport->shutterOn_ != 1 || transport->shutterOff_ != 1)
        {
            std::cerr << "shutter scenario failed: on=" << transport->shutterOn_ << " off=" << transport->shutterOff_
                      << std::endl;
            return 1;
        }
    }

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
