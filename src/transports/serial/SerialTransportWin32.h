#pragma once

#include "ISerialTransport.hpp"

#include "../../../include/terra/terra_types.h"

#include <mutex>
#include <string>

namespace terra::transport
{
/** Windows 串口传输实现。 */
class SerialTransportWin32 final : public ISerialTransport
{
  public:
    explicit SerialTransportWin32(const terra_serial_laser_param_t &parameters);
    ~SerialTransportWin32() override;

    // 打开、关闭并查询当前串口状态。
    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;

    // 发送、接收及执行单次串口请求-响应事务。
    terra_status_t write(const std::vector<uint8_t> &data, int sleepMs = 10) override;
    terra_status_t read(std::vector<uint8_t> &buffer, int expected, int &actual, int timeoutMs = 0) override;
    terra_status_t transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response,
                            int expectedResponseLength, int timeoutMs = 0) override;

    // ITransport 中的历史接口；串口传输本身不解析设备序列号。
    void getSerialNumber(std::string &serialNumber) override;

    const std::string &portName() const override;

  private:
    // 将 COM9 等端口名转换为 Windows 可打开的设备路径。
    std::string makeDevicePath() const;
    // 应用当前读写超时，返回 Windows API 调用结果。
    bool configureTimeouts(int readTimeoutMs) const;
    // 清除接收缓冲中的残留字节，避免被下一次查询错误消费。
    void purgeInput() const;

    // 用户传入的串口名称、速率和读写超时。
    std::string portName_;
    int baudRate_;
    int readTimeoutMs_;
    int writeTimeoutMs_;
    // Win32 串口句柄；使用 void* 避免在公开头文件中泄漏 Windows 类型。
    void *handle_;
    // 保护同一串口上的完整读写事务。
    mutable std::recursive_mutex mutex_;
};

} // namespace terra::transport
