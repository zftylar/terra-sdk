#include "UdpTransport.h"

#include "../../utils/Logger.h"
#include <algorithm>
#include <chrono>

#if !defined(_WIN32)
#include <arpa/inet.h>
#include <cerrno>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace terra
{
namespace transport
{
namespace
{
#if defined(_WIN32)
const SOCKET INVALID_UDP_SOCKET = INVALID_SOCKET;
#else
const int INVALID_UDP_SOCKET = -1;
#endif
} // namespace

UdpTransport::UdpTransport(const std::string &remoteIp, int remotePort, const std::string &localIp, int receiveTimeoutMs)
    : remoteIp_(remoteIp), remotePort_(remotePort), localIp_(localIp), receiveTimeoutMs_(receiveTimeoutMs), socket_(INVALID_UDP_SOCKET),
      opened_(false)
{
}

UdpTransport::~UdpTransport()
{
    close();
}

terra_status_t UdpTransport::open()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (opened_)
    {
        return TERRA_OK;
    }
    if (remoteIp_.empty() || localIp_.empty() || remotePort_ < 1 || remotePort_ > 65535)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
#if defined(_WIN32)
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0)
    {
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
#endif
    socket_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_ == INVALID_UDP_SOCKET)
    {
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }

    sockaddr_in localAddress = {};
    localAddress.sin_family = AF_INET;
    localAddress.sin_port = htons(0);
    sockaddr_in remoteAddress = {};
    remoteAddress.sin_family = AF_INET;
    remoteAddress.sin_port = htons(static_cast<uint16_t>(remotePort_));
    if (inet_pton(AF_INET, localIp_.c_str(), &localAddress.sin_addr) != 1 || inet_pton(AF_INET, remoteIp_.c_str(), &remoteAddress.sin_addr) != 1)
    {
#if defined(_WIN32)
        closesocket(socket_);
#else
        ::close(socket_);
#endif
        socket_ = INVALID_UDP_SOCKET;
        return TERRA_ERR_INVALID_PARAM;
    }
    if (::bind(socket_, reinterpret_cast<const sockaddr *>(&localAddress), sizeof(localAddress)) != 0 ||
        ::connect(socket_, reinterpret_cast<const sockaddr *>(&remoteAddress), sizeof(remoteAddress)) != 0)
    {
#if defined(_WIN32)
        closesocket(socket_);
#else
        ::close(socket_);
#endif
        socket_ = INVALID_UDP_SOCKET;
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    opened_ = true;
    return TERRA_OK;
}

terra_status_t UdpTransport::close()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (socket_ != INVALID_UDP_SOCKET)
    {
#if defined(_WIN32)
        closesocket(socket_);
        WSACleanup();
#else
        ::close(socket_);
#endif
        socket_ = INVALID_UDP_SOCKET;
    }
    opened_ = false;
    return TERRA_OK;
}

bool UdpTransport::isOpen() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return opened_;
}

terra_status_t UdpTransport::send(const std::vector<uint8_t> &data)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (data.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const int sent = ::send(socket_, reinterpret_cast<const char *>(data.data()), static_cast<int>(data.size()), 0);
    return sent == static_cast<int>(data.size()) ? TERRA_OK : TERRA_ERR_DEVICE_IO;
}

terra_status_t UdpTransport::receiveUnlocked(std::vector<uint8_t> &data, int timeoutMs)
{
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
#if defined(_WIN32)
    DWORD timeout = static_cast<DWORD>(timeoutMs > 0 ? timeoutMs : receiveTimeoutMs_);
    setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char *>(&timeout), sizeof(timeout));
#else
    timeval timeout = {(timeoutMs > 0 ? timeoutMs : receiveTimeoutMs_) / 1000, ((timeoutMs > 0 ? timeoutMs : receiveTimeoutMs_) % 1000) * 1000};
    setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
#endif
    std::vector<uint8_t> packet(65536);
    const int received = ::recv(socket_, reinterpret_cast<char *>(packet.data()), static_cast<int>(packet.size()), 0);
    if (received <= 0)
    {
        return TERRA_ERR_TIMEOUT;
    }
    packet.resize(static_cast<size_t>(received));
    data.swap(packet);
    return TERRA_OK;
}

terra_status_t UdpTransport::receive(std::vector<uint8_t> &data, int timeoutMs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    return receiveUnlocked(data, timeoutMs);
}

terra_status_t UdpTransport::receiveExact(std::vector<uint8_t> &data, size_t expectedBytes, int firstPacketTimeoutMs, int packetIdleTimeoutMs,
                                          int totalTimeoutMs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    data.clear();
    data.reserve(expectedBytes);
    const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    bool first = true;
    while (data.size() < expectedBytes)
    {
        const int elapsed = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count());
        if (elapsed >= totalTimeoutMs)
        {
            return TERRA_ERR_TIMEOUT;
        }
        const int timeout = (std::min)(first ? firstPacketTimeoutMs : packetIdleTimeoutMs, totalTimeoutMs - elapsed);
        std::vector<uint8_t> packet;
        const terra_status_t status = receiveUnlocked(packet, timeout);
        if (status != TERRA_OK)
        {
            return status;
        }
        const size_t collectedBytes = data.size();
        const size_t remainingBytes = expectedBytes - collectedBytes;
        const size_t copyLength = (std::min)(packet.size(), remainingBytes);
        data.insert(data.end(), packet.begin(), packet.begin() + copyLength);
        if (copyLength != packet.size())
        {
            logging::warn(
                "UdpTransport",
                "UDP packet exceeds requested length: packet=" + std::to_string(packet.size())
                    + ", before=" + std::to_string(collectedBytes) + ", copied=" + std::to_string(copyLength)
                    + ", collected=" + std::to_string(data.size()) + ", expected=" + std::to_string(expectedBytes));
            return TERRA_ERR_INVALID_RESPONSE;
        }
        first = false;
    }
    return TERRA_OK;
}

terra_status_t UdpTransport::drainReceiveBuffer()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!opened_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    for (;;)
    {
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(socket_, &readSet);
        timeval timeout = {0, 0};
        const int ready = select(static_cast<int>(socket_) + 1, &readSet, NULL, NULL, &timeout);
        if (ready <= 0)
        {
            break;
        }
        std::vector<uint8_t> ignored;
        if (receiveUnlocked(ignored, 1) != TERRA_OK)
        {
            break;
        }
    }
    return TERRA_OK;
}

} // namespace transport
} // namespace terra
