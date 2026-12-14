#pragma once

#include "ITcpTransport.hpp"
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#endif

namespace terra
{
namespace transport
{
/** 支持取消和绝对截止时间的非阻塞TCP客户端。 */
class TcpTransport : public ITcpTransport
{
  public:
    /**
     * 保存连接地址和连接超时。
     * @param remoteIp 远端IPv4地址。
     * @param remotePort 远端端口。
     * @param localIp 本机IPv4地址，空字符串表示自动选择。
     * @param connectTimeoutMs 建连总超时毫秒数。
     */
    TcpTransport(const std::string &remoteIp, int remotePort, const std::string &localIp = "", int connectTimeoutMs = 3000);
    /** 关闭并释放套接字。 */
    ~TcpTransport() override;
    /** 建立连接，重复打开已建立连接时直接成功。 */
    terra_status_t open() override;
    /** 取消操作并关闭连接。 */
    terra_status_t close() override;
    /** 返回本地连接状态。 */
    bool isOpen() const override;
    /** 在总超时内完整发送字节流。 */
    terra_status_t send(const std::vector<uint8_t> &data, int timeoutMs = 1000) override;
    /** 按长度累计接收，未请求的后续字节保留在套接字中。 */
    terra_status_t receiveExact(std::vector<uint8_t> &data, size_t expectedBytes, int firstByteTimeoutMs,
                               int idleTimeoutMs, int totalTimeoutMs) override;

  private:
    // 等待读写就绪，周期检查取消标志。
    terra_status_t waitReady(bool writing, const std::chrono::steady_clock::time_point &deadline);
    // 在操作锁保护下释放连接和平台资源。
    void releaseSocket();
    // 返回当前套接字错误是否可以稍后重试。
    static bool retryable();
    std::string remoteIp_; // 远端IPv4地址。
    int remotePort_; // 远端端口。
    std::string localIp_; // 可选本机网卡地址。
    int connectTimeoutMs_; // 建连超时毫秒数。
    std::atomic<bool> opened_; // 本地连接状态。
    std::atomic<bool> cancelled_; // 关闭请求标志。
    mutable std::mutex operationMutex_; // 保护套接字及串行收发。
#if defined(_WIN32)
    SOCKET socket_; // Windows套接字。
    bool wsaStarted_; // 本对象是否持有Winsock引用。
#else
    int socket_; // POSIX套接字。
#endif
};
}
}
