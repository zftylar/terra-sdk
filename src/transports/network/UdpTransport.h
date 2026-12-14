#pragma once

#include "IUdpTransport.hpp"
#include <mutex>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <netinet/in.h>
#endif

namespace terra
{
namespace transport
{
// 基于UDP的网口设备传输实现。
class UdpTransport : public IUdpTransport
{
  public:
    // 保存远端地址、本机网卡地址和默认接收超时。
    UdpTransport(const std::string &remoteIp, int remotePort, const std::string &localIp, int receiveTimeoutMs = 2000);
    ~UdpTransport() override;

    terra_status_t open() override;
    terra_status_t close() override;
    bool isOpen() const override;
    terra_status_t send(const std::vector<uint8_t> &data) override;
    terra_status_t receive(std::vector<uint8_t> &data, int timeoutMs) override;
    terra_status_t receiveExact(std::vector<uint8_t> &data, size_t expectedBytes, int firstPacketTimeoutMs, int packetIdleTimeoutMs,
                                int totalTimeoutMs) override;
    terra_status_t drainReceiveBuffer() override;
    std::string remoteIp() const override
    {
        return remoteIp_;
    }
    int remotePort() const override
    {
        return remotePort_;
    }
    std::string localIp() const override
    {
        return localIp_;
    }

  private:
    // 在不重复加锁的情况下接收一个数据报。
    terra_status_t receiveUnlocked(std::vector<uint8_t> &data, int timeoutMs);

    std::string remoteIp_; // 远端设备IP。
    int remotePort_;       // 远端设备端口。
    std::string localIp_;  // 本机绑定网卡IP。
    int receiveTimeoutMs_; // 默认接收超时，单位毫秒。
#if defined(_WIN32)
    SOCKET socket_; // Windows UDP套接字。
#else
    int socket_; // POSIX UDP套接字。
#endif
    bool opened_;              // 套接字是否已经打开。
    mutable std::mutex mutex_; // 串行化底层套接字访问。
};

} // namespace transport
} // namespace terra
