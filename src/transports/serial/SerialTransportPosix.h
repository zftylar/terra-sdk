#pragma once

#include "ISerialTransport.hpp"

#include "../../../include/terra/terra_types.h"

#include <mutex>
#include <string>
#include <termios.h>

namespace terra::transport
{
/** Linux/POSIX 串口传输实现。 */
class SerialTransportPosix final : public ISerialTransport
{
  public:
    /**
     * @brief 使用用户提供的 Linux 串口参数创建传输对象。
     *
     * @param parameters 串口路径、波特率与超时参数。
     */
    explicit SerialTransportPosix(const terra_serial_laser_param_t &parameters);

    /** @brief 关闭底层文件描述符。 */
    ~SerialTransportPosix() override;

    /** @brief 打开、关闭并查询当前串口状态。 */
    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;

    /** @brief 发送、接收及执行单次串口请求-响应事务。 */
    terra_status_t write(const std::vector<uint8_t> &data, int sleepMs = 10) override;
    terra_status_t read(std::vector<uint8_t> &buffer, int expected, int &actual, int timeoutMs = 0) override;
    terra_status_t transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response,
                            int expectedResponseLength, int timeoutMs = 0) override;

    /** @brief 串口传输不解析设备序列号。 */
    void getSerialNumber(std::string &serialNumber) override;

    /** @brief 获取用户传入的 Linux 串口设备路径。 */
    const std::string &portName() const override;

  private:
    /** @brief 将 SDK 波特率转换为 POSIX termios 波特率常量。 */
    bool getBaudRate(speed_t &baudRate) const;

    /** @brief 清除接收缓冲中的残留数据。 */
    void purgeInput() const;

    // 用户传入的 Linux 串口设备路径，例如 /dev/ttyUSB0。
    std::string portName_;
    // 用户配置的串口波特率。
    int baudRate_;
    // 默认读取超时，单位毫秒。
    int readTimeoutMs_;
    // 默认写入超时，单位毫秒。
    int writeTimeoutMs_;
    // POSIX 串口文件描述符，-1 表示未打开。
    int fileDescriptor_;
    // 串行化同一串口上的完整读写事务。
    mutable std::recursive_mutex mutex_;
};

} // namespace terra::transport
