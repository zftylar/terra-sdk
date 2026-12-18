#include <terra/terra.h>

#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#else
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/select.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace
{
constexpr uint16_t discoveryPort = 5001;
constexpr size_t serialBytes = 16;
using Clock = std::chrono::steady_clock;

#if defined(_WIN32)
using Socket = SOCKET;
constexpr Socket invalidSocket = INVALID_SOCKET;
// 每次扫描独立持有 Winsock 引用，可与 TCP 会话并行。
struct SocketRuntime
{
    WSADATA data{}; // Winsock 初始化信息。
    bool ready = WSAStartup(MAKEWORD(2, 2), &data) == 0; // 初始化状态。

    ~SocketRuntime()
    {
        if (ready)
        {
            WSACleanup();
        }
    }
};
#else
using Socket = int;
constexpr Socket invalidSocket = -1;
#endif

struct DiscoverySocket
{
    Socket handle = invalidSocket; // 绑定到单个本机 IPv4 的 UDP 套接字。
    sockaddr_in broadcast{};       // 此网卡对应的目标广播地址。
    char localIp[16]{};            // 本机 IPv4 文本。

    ~DiscoverySocket()
    {
        if (handle != invalidSocket)
        {
#if defined(_WIN32)
            closesocket(handle);
#else
            close(handle);
#endif
        }
    }
};

using Addresses = std::vector<std::pair<in_addr, uint32_t>>;

/** 获取已启用的 IPv4 地址及其网络字节序掩码。 */
bool listAddresses(Addresses &addresses)
{
#if defined(_WIN32)
    ULONG length = 15000;
    std::vector<unsigned char> buffer;
    ULONG status = ERROR_BUFFER_OVERFLOW;
    const ULONG flags = GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER;
    for (int attempt = 0; attempt < 3 && status == ERROR_BUFFER_OVERFLOW; ++attempt)
    {
        buffer.resize(length);
        status = GetAdaptersAddresses(AF_INET, flags, nullptr, reinterpret_cast<IP_ADAPTER_ADDRESSES *>(buffer.data()), &length);
    }
    if (status != NO_ERROR)
    {
        return status == ERROR_NO_DATA;
    }
    for (auto *adapter = reinterpret_cast<IP_ADAPTER_ADDRESSES *>(buffer.data()); adapter; adapter = adapter->Next)
    {
        if (adapter->OperStatus != IfOperStatusUp || adapter->IfType == IF_TYPE_SOFTWARE_LOOPBACK)
        {
            continue;
        }
        for (auto *entry = adapter->FirstUnicastAddress; entry; entry = entry->Next)
        {
            const auto *address = entry->Address.lpSockaddr;
            const unsigned prefix = entry->OnLinkPrefixLength;
            if (address && address->sa_family == AF_INET && prefix > 0 && prefix < 31)
            {
                addresses.emplace_back(reinterpret_cast<const sockaddr_in *>(address)->sin_addr, htonl(0xFFFFFFFFu << (32 - prefix)));
            }
        }
    }
#else
    ifaddrs *list = nullptr;
    if (getifaddrs(&list) != 0)
    {
        return false;
    }
    const std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> owner(list, &freeifaddrs);
    for (auto *entry = list; entry; entry = entry->ifa_next)
    {
        if (entry->ifa_addr && entry->ifa_addr->sa_family == AF_INET && entry->ifa_netmask &&
            (entry->ifa_flags & IFF_UP) && (entry->ifa_flags & IFF_BROADCAST) && !(entry->ifa_flags & IFF_LOOPBACK))
        {
            const auto mask = reinterpret_cast<const sockaddr_in *>(entry->ifa_netmask)->sin_addr.s_addr;
            if (ntohl(mask) > 0 && ntohl(mask) < 0xFFFFFFFEu)
            {
                addresses.emplace_back(reinterpret_cast<const sockaddr_in *>(entry->ifa_addr)->sin_addr, mask);
            }
        }
    }
#endif
    return true;
}

/** 向此网卡的子网广播地址发出序列号查询。 */
bool sendQuery(const DiscoverySocket &socket)
{
    const std::array<char, 18> request{{0x05, 0x00}};
    return sendto(socket.handle, request.data(), static_cast<int>(request.size()), 0,
                  reinterpret_cast<const sockaddr *>(&socket.broadcast), sizeof(socket.broadcast)) == static_cast<int>(request.size());
}

/** 校验序列号回复并识别光谱仪系列。 */
bool receiveReply(const DiscoverySocket &socket, terra_net_discovery_info_t &result)
{
    std::array<char, serialBytes + 1> bytes{};
    sockaddr_in source{};
#if defined(_WIN32)
    int length = sizeof(source);
#else
    socklen_t length = sizeof(source);
#endif
    const auto received = recvfrom(socket.handle, bytes.data(), static_cast<int>(bytes.size()), 0,
                                   reinterpret_cast<sockaddr *>(&source), &length);
    if (received != static_cast<int>(serialBytes) || source.sin_family != AF_INET || source.sin_port != htons(discoveryPort))
    {
        return false;
    }
    const auto end = std::find(bytes.begin(), bytes.begin() + serialBytes, '\0');
    if (end - bytes.begin() <= 4 ||
        !std::all_of(bytes.begin(), end, [](unsigned char byte) { return byte >= 0x21 && byte <= 0x7E; }))
    {
        return false;
    }
    if (std::memcmp(bytes.data(), "QCAM", 4) == 0)
    {
        result.device_family = TERRA_NET_DEVICE_FAMILY_QCAM;
    }
    else if (std::memcmp(bytes.data(), "QCAT", 4) == 0)
    {
        result.device_family = TERRA_NET_DEVICE_FAMILY_QCAT;
    }
    else
    {
        return false;
    }
    std::copy(bytes.begin(), end, result.serial_number);
    std::memcpy(result.local_ip, socket.localIp, sizeof(result.local_ip));
    return inet_ntop(AF_INET, &source.sin_addr, result.remote_ip, sizeof(result.remote_ip)) != nullptr;
}

/** 收集应答直至窗口结束，并在窗口中途重发一次。 */
terra_status_t scan(const std::vector<std::unique_ptr<DiscoverySocket>> &sockets, int timeoutMs,
                    terra_net_discovery_info_t *devices, int capacity, int &count)
{
    const auto start = Clock::now();
    const auto deadline = start + std::chrono::milliseconds(timeoutMs);
    const auto retryAt = start + std::chrono::milliseconds(timeoutMs / 2);
    bool retried = timeoutMs < 2;
#if !defined(_WIN32)
    const int maxFd = (*std::max_element(sockets.begin(), sockets.end(),
        [](const std::unique_ptr<DiscoverySocket> &a, const std::unique_ptr<DiscoverySocket> &b) { return a->handle < b->handle; }))->handle;
#endif
    std::set<std::pair<std::string, std::string>> seen;
    while (Clock::now() < deadline && count < capacity)
    {
        const auto now = Clock::now();
        if (!retried && now >= retryAt)
        {
            for (const auto &socket : sockets)
            {
                sendQuery(*socket);
            }
            retried = true;
        }
        const auto end = retried ? deadline : retryAt;
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(end - now).count();
        if (remaining <= 0)
        {
            continue;
        }
        timeval wait{};
        wait.tv_sec = static_cast<long>(remaining / 1000000);
        wait.tv_usec = static_cast<long>(remaining % 1000000);
        fd_set readable;
        FD_ZERO(&readable);
        for (const auto &socket : sockets)
        {
            FD_SET(socket->handle, &readable);
        }
#if defined(_WIN32)
        const int ready = select(0, &readable, nullptr, nullptr, &wait);
#else
        const int ready = select(maxFd + 1, &readable, nullptr, nullptr, &wait);
#endif
        if (ready < 0)
        {
            return TERRA_ERR_DEVICE_IO;
        }
        for (const auto &socket : sockets)
        {
            terra_net_discovery_info_t result{};
            if (FD_ISSET(socket->handle, &readable) && receiveReply(*socket, result) &&
                seen.emplace(result.serial_number, result.remote_ip).second)
            {
                devices[count++] = result;
                if (count == capacity)
                {
                    break;
                }
            }
        }
    }
    return TERRA_OK;
}
}

extern "C" TERRA_API terra_status_t terra_discover_net_devices(const char *local_ip, int timeout_ms,
                                                               terra_net_discovery_info_t *devices, int capacity, int *count)
{
    if (!count)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    *count = 0;
    if (!devices || capacity <= 0 || timeout_ms <= 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
#if defined(_WIN32)
    SocketRuntime runtime;
    if (!runtime.ready)
    {
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
#endif
    const bool specified = local_ip && *local_ip;
    in_addr selected{};
    if (specified && inet_pton(AF_INET, local_ip, &selected) != 1)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    try
    {
        Addresses addresses;
        if (!listAddresses(addresses))
        {
            return TERRA_ERR_DEVICE_IO;
        }
        std::vector<std::unique_ptr<DiscoverySocket>> sockets;
        bool matched = false;
        for (const auto &entry : addresses)
        {
            if (specified && selected.s_addr != entry.first.s_addr)
            {
                continue;
            }
            matched = true;
            std::unique_ptr<DiscoverySocket> socket(new DiscoverySocket());
            socket->handle = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (socket->handle == invalidSocket)
            {
                continue;
            }
#if !defined(_WIN32)
            if (socket->handle >= FD_SETSIZE)
            {
                continue;
            }
#endif
            sockaddr_in local{};
            local.sin_family = AF_INET;
            local.sin_addr = entry.first;
            socket->broadcast.sin_family = AF_INET;
            socket->broadcast.sin_port = htons(discoveryPort);
            socket->broadcast.sin_addr.s_addr = entry.first.s_addr | ~entry.second;
            const int enabled = 1;
            if (!inet_ntop(AF_INET, &local.sin_addr, socket->localIp, sizeof(socket->localIp)) ||
                setsockopt(socket->handle, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char *>(&enabled), sizeof(enabled)) != 0 ||
                bind(socket->handle, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) != 0 || !sendQuery(*socket))
            {
                continue;
            }
            sockets.push_back(std::move(socket));
            if (sockets.size() == FD_SETSIZE)
            {
                break;
            }
        }
        if (sockets.empty())
        {
            return matched ? TERRA_ERR_DEVICE_IO : TERRA_ERR_DEVICE_NOT_FOUND;
        }
        const terra_status_t status = scan(sockets, timeout_ms, devices, capacity, *count);
        if (status != TERRA_OK)
        {
            *count = 0;
        }
        return status;
    }
    catch (...)
    {
        *count = 0;
        return TERRA_ERR_INTERNAL;
    }
}
