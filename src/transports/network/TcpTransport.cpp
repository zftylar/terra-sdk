#include "TcpTransport.h"
#include <algorithm>
#include <climits>
#include <iostream>
#if !defined(_WIN32)
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <netinet/tcp.h>
#endif

namespace terra
{
namespace transport
{
namespace
{
#if defined(_WIN32)
const SOCKET INVALID_TCP_SOCKET = INVALID_SOCKET;
#else
const int INVALID_TCP_SOCKET = -1;
#endif
const int CANCEL_POLL_MS = 20; // 关闭取消的最长轮询间隔。
const int RECEIVE_BUFFER_BYTES = 1024 * 1024; // 为高速光谱流提供接收窗口，降低应用调度抖动影响。
}

TcpTransport::TcpTransport(const std::string &remoteIp, int remotePort, const std::string &localIp, int connectTimeoutMs)
    : remoteIp_(remoteIp), remotePort_(remotePort), localIp_(localIp), connectTimeoutMs_(connectTimeoutMs),
      opened_(false), cancelled_(false), socket_(INVALID_TCP_SOCKET)
#if defined(_WIN32)
      , wsaStarted_(false)
#endif
{
}

TcpTransport::~TcpTransport()
{
    close();
}

bool TcpTransport::retryable()
{
#if defined(_WIN32)
    const int error = WSAGetLastError();
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS || error == WSAEINTR;
#else
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS || errno == EINTR;
#endif
}

void TcpTransport::releaseSocket()
{
    opened_ = false;
    if (socket_ != INVALID_TCP_SOCKET)
    {
#if defined(_WIN32)
        closesocket(socket_);
#else
        ::close(socket_);
#endif
        socket_ = INVALID_TCP_SOCKET;
    }
#if defined(_WIN32)
    if (wsaStarted_)
    {
        WSACleanup();
        wsaStarted_ = false;
    }
#endif
}

terra_status_t TcpTransport::waitReady(bool writing, const std::chrono::steady_clock::time_point &deadline)
{
    for (;;)
    {
        if (cancelled_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
        {
            return TERRA_ERR_TIMEOUT;
        }
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
        const int delay = static_cast<int>((std::min)(static_cast<long long>(CANCEL_POLL_MS), (std::max)(1LL, remaining * 1LL)));
        timeval timeout = {0, delay * 1000};
        fd_set ready;
        FD_ZERO(&ready);
        FD_SET(socket_, &ready);
        fd_set errors = ready;
        const int result = select(static_cast<int>(socket_) + 1, writing ? nullptr : &ready, writing ? &ready : nullptr, &errors, &timeout);
        if (result > 0)
        {
            if (FD_ISSET(socket_, &errors))
            {
                return TERRA_ERR_DEVICE_IO;
            }
            return TERRA_OK;
        }
        if (result < 0 && !retryable())
        {
            return TERRA_ERR_DEVICE_IO;
        }
    }
}

terra_status_t TcpTransport::open()
{
    std::lock_guard<std::mutex> lock(operationMutex_);
    if (opened_)
    {
        return TERRA_OK;
    }
    cancelled_ = false;
    if (connectTimeoutMs_ <= 0 || remotePort_ < 1 || remotePort_ > 65535)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    sockaddr_in remote = {};
    sockaddr_in local = {};
    remote.sin_family = AF_INET;
    remote.sin_port = htons(static_cast<uint16_t>(remotePort_));
    local.sin_family = AF_INET;
#if defined(_WIN32)
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0)
    {
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    wsaStarted_ = true;
#endif
    if (inet_pton(AF_INET, remoteIp_.c_str(), &remote.sin_addr) != 1 ||
        (!localIp_.empty() && inet_pton(AF_INET, localIp_.c_str(), &local.sin_addr) != 1))
    {
        releaseSocket();
        return TERRA_ERR_INVALID_PARAM;
    }
    socket_ = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (socket_ == INVALID_TCP_SOCKET)
    {
        releaseSocket();
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    // 请求仅18字节，禁用Nagle以避免短命令等待上一段确认。
    const int noDelay = 1;
    if (setsockopt(socket_, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char *>(&noDelay), sizeof(noDelay)) != 0)
    {
        releaseSocket();
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    // 缓冲扩容属于性能提示；平台拒绝时继续使用系统默认值。
    setsockopt(socket_, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char *>(&RECEIVE_BUFFER_BYTES), sizeof(RECEIVE_BUFFER_BYTES));
#if defined(_WIN32)
    u_long nonblocking = 1;
    const bool configured = ioctlsocket(socket_, FIONBIO, &nonblocking) == 0;
#else
    const int flags = fcntl(socket_, F_GETFL, 0);
    const bool configured = flags >= 0 && fcntl(socket_, F_SETFL, flags | O_NONBLOCK) == 0 && socket_ < FD_SETSIZE;
#endif
    if (!configured || (!localIp_.empty() && ::bind(socket_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) != 0))
    {
        releaseSocket();
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(connectTimeoutMs_);
    if (::connect(socket_, reinterpret_cast<sockaddr *>(&remote), sizeof(remote)) != 0)
    {
        terra_status_t status = retryable() ? waitReady(true, deadline) : TERRA_ERR_DEVICE_OPEN_FAIL;
        int error = 0;
#if defined(_WIN32)
        int length = sizeof(error);
#else
        socklen_t length = sizeof(error);
#endif
        if (status == TERRA_OK && (getsockopt(socket_, SOL_SOCKET, SO_ERROR, reinterpret_cast<char *>(&error), &length) != 0 || error != 0))
        {
            status = TERRA_ERR_DEVICE_OPEN_FAIL;
        }
        if (status != TERRA_OK)
        {
            releaseSocket();
            return status;
        }
    }
    if (cancelled_)
    {
        releaseSocket();
        return TERRA_ERR_DEVICE_CLOSED;
    }
    opened_ = true;
    return TERRA_OK;
}

terra_status_t TcpTransport::close()
{
    cancelled_ = true;
    std::lock_guard<std::mutex> lock(operationMutex_);
    releaseSocket();
    return TERRA_OK;
}

bool TcpTransport::isOpen() const
{
    return opened_ && !cancelled_;
}

terra_status_t TcpTransport::send(const std::vector<uint8_t> &data, int timeoutMs)
{
    std::lock_guard<std::mutex> lock(operationMutex_);
    if (data.empty() || timeoutMs <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    if (!isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    size_t offset = 0;
    while (offset < data.size())
    {
        terra_status_t status = waitReady(true, deadline);
        if (status != TERRA_OK)
        {
            releaseSocket();
            return status;
        }
        const int count = static_cast<int>((std::min)(data.size() - offset, static_cast<size_t>(INT_MAX)));
#if defined(MSG_NOSIGNAL)
        const int flags = MSG_NOSIGNAL;
#else
        const int flags = 0;
#endif
        const int sent = static_cast<int>(::send(socket_, reinterpret_cast<const char *>(data.data() + offset), count, flags));
        if (sent > 0)
        {
            offset += static_cast<size_t>(sent);
        }
        else if (sent == 0 || !retryable())
        {
            releaseSocket();
            return TERRA_ERR_DEVICE_IO;
        }
    }
    return TERRA_OK;
}

terra_status_t TcpTransport::receiveExact(std::vector<uint8_t> &data, size_t expectedBytes, int firstByteTimeoutMs,
                                          int idleTimeoutMs, int totalTimeoutMs)
{
    std::lock_guard<std::mutex> lock(operationMutex_);
    data.clear();
    if (expectedBytes == 0 || firstByteTimeoutMs <= 0 || idleTimeoutMs <= 0 || totalTimeoutMs <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    if (!isOpen())
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    const auto start = std::chrono::steady_clock::now();
    const auto totalDeadline = start + std::chrono::milliseconds(totalTimeoutMs);
    auto idleDeadline = start + std::chrono::milliseconds(firstByteTimeoutMs);
    data.reserve(expectedBytes);
    while (data.size() < expectedBytes)
    {
        if (cancelled_ || std::chrono::steady_clock::now() >= (std::min)(totalDeadline, idleDeadline))
        {
            releaseSocket();
            return cancelled_ ? TERRA_ERR_DEVICE_CLOSED : TERRA_ERR_TIMEOUT;
        }
        uint8_t buffer[16384];
        const int count = static_cast<int>((std::min)(expectedBytes - data.size(), sizeof(buffer)));
        const int received = static_cast<int>(::recv(socket_, reinterpret_cast<char *>(buffer), count, 0));
        if (received > 0)
        {
            data.insert(data.end(), buffer, buffer + received);
            idleDeadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(idleTimeoutMs);
        }
        else if (received == 0 || !retryable())
        {
#if defined(_WIN32)
            const int socketError = received == 0 ? 0 : WSAGetLastError();
#else
            const int socketError = received == 0 ? 0 : errno;
#endif
            // 仅失败时记录断连类型和已收长度，不影响正常采集热路径。
            std::cerr << "QCAT TCP receive failed: result=" << received << " socket_error=" << socketError
                      << " received=" << data.size() << " expected=" << expectedBytes << std::endl;
            releaseSocket();
            return TERRA_ERR_DEVICE_IO;
        }
        else
        {
            // 数据已在内核缓冲时直接读取，只有暂时无数据才调用select。
            const terra_status_t status = waitReady(false, (std::min)(totalDeadline, idleDeadline));
            if (status != TERRA_OK)
            {
                releaseSocket();
                return status;
            }
        }
    }
    return TERRA_OK;
}
}
}
