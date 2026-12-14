#pragma once

#include "../../../include/terra/terra_status.h"
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace terra
{
namespace transport
{
// UDP通信抽象，便于网口设备驱动与本地模拟测试解耦。
class IUdpTransport
{
  public:
    virtual ~IUdpTransport()
    {
    }

    // 打开并绑定指定本机网卡，然后连接到远端设备。
    virtual terra_status_t open() = 0;
    // 关闭UDP套接字。
    virtual terra_status_t close() = 0;
    // 返回UDP套接字是否可用。
    virtual bool isOpen() const = 0;
    // 发送原始UDP数据报。
    virtual terra_status_t send(const std::vector<uint8_t> &data) = 0;
    // 接收一个来自目标设备的UDP数据报。
    virtual terra_status_t receive(std::vector<uint8_t> &data, int timeoutMs) = 0;
    // 拼接多个UDP数据报，直到达到指定长度。
    virtual terra_status_t receiveExact(std::vector<uint8_t> &data, size_t expectedBytes, int firstPacketTimeoutMs, int packetIdleTimeoutMs,
                                        int totalTimeoutMs) = 0;
    // 丢弃套接字中尚未处理的历史数据报。
    virtual terra_status_t drainReceiveBuffer() = 0;
    // 获取远端设备IP。
    virtual std::string remoteIp() const = 0;
    // 获取远端设备端口。
    virtual int remotePort() const = 0;
    // 获取本机绑定IP。
    virtual std::string localIp() const = 0;
};

} // namespace transport
} // namespace terra
