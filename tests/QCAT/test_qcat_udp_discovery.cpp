/** @file test_qcat_udp_discovery.cpp
 * @brief 在指定网卡广播查询QCAT序列号并显示所有原始回复。
 */
#include <winsock2.h>
#include <ws2tcpip.h>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

/** 封装UDP广播查询；不建立TCP连接或更改设备配置。 */
class QcatUdpDiscoveryTest
{
  public:
    /** 初始化无效套接字及Winsock资源状态。 */
    QcatUdpDiscoveryTest() : socket_(INVALID_SOCKET), started_(false)
    {
    }

    /** 释放套接字和Winsock引用。 */
    ~QcatUdpDiscoveryTest()
    {
        if (socket_ != INVALID_SOCKET)
        {
            closesocket(socket_);
        }
        if (started_)
        {
            WSACleanup();
        }
    }

    /**
     * 在指定本机网卡广播查询并收集窗口内所有回复。
     * @param localIp 本机IPv4地址。
     * @param broadcastIp 目标网段广播地址。
     * @param port 设备UDP发现端口。
     * @param durationMs 回复收集时间，单位毫秒。
     * @return 收到回复返回0，无回复返回1，参数或套接字错误返回2。
     */
    int run(const char *localIp, const char *broadcastIp, int port, int durationMs)
    {
        if (port < 1 || port > 65535 || durationMs <= 0)
        {
            return 2;
        }
        WSADATA data;
        if (WSAStartup(MAKEWORD(2, 2), &data) != 0)
        {
            return 2;
        }
        started_ = true;
        socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        BOOL broadcast = TRUE;
        sockaddr_in local = {};
        local.sin_family = AF_INET;
        sockaddr_in remote = {};
        remote.sin_family = AF_INET;
        remote.sin_port = htons(static_cast<u_short>(port));
        if (socket_ == INVALID_SOCKET || inet_pton(AF_INET, localIp, &local.sin_addr) != 1
            || inet_pton(AF_INET, broadcastIp, &remote.sin_addr) != 1
            || setsockopt(socket_, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char *>(&broadcast), sizeof(broadcast)) != 0
            || bind(socket_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) != 0)
        {
            std::cerr << "UDP setup failed: " << WSAGetLastError() << '\n';
            return 2;
        }
        int localLength = sizeof(local);
        getsockname(socket_, reinterpret_cast<sockaddr *>(&local), &localLength);
        std::vector<unsigned char> request(18, 0);
        request[0] = 5;
        const int sent = sendto(socket_, reinterpret_cast<const char *>(request.data()), static_cast<int>(request.size()), 0,
                                reinterpret_cast<sockaddr *>(&remote), sizeof(remote));
        if (sent != static_cast<int>(request.size()))
        {
            std::cerr << "Broadcast send failed: " << WSAGetLastError() << '\n';
            return 2;
        }
        std::cout << "TX " << localIp << ':' << ntohs(local.sin_port) << " -> " << broadcastIp << ':' << port
                  << " length=18 HEX=05 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00\n";
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(durationMs);
        unsigned replies = 0;
        while (std::chrono::steady_clock::now() < deadline)
        {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
            if (left <= 0)
            {
                break;
            }
            timeval timeout = {static_cast<long>(left / 1000), static_cast<long>((left % 1000) * 1000)};
            fd_set ready;
            FD_ZERO(&ready);
            FD_SET(socket_, &ready);
            const int selected = select(0, &ready, nullptr, nullptr, &timeout);
            if (selected == 0)
            {
                break;
            }
            if (selected == SOCKET_ERROR)
            {
                std::cerr << "UDP select failed: " << WSAGetLastError() << '\n';
                return 2;
            }
            unsigned char bytes[65536];
            sockaddr_in sender = {};
            int senderLength = sizeof(sender);
            const int count = recvfrom(socket_, reinterpret_cast<char *>(bytes), sizeof(bytes), 0,
                                       reinterpret_cast<sockaddr *>(&sender), &senderLength);
            if (count == SOCKET_ERROR)
            {
                std::cerr << "UDP receive failed: " << WSAGetLastError() << '\n';
                return 2;
            }
            char source[INET_ADDRSTRLEN] = {};
            inet_ntop(AF_INET, &sender.sin_addr, source, sizeof(source));
            std::cout << "RX " << source << ':' << ntohs(sender.sin_port) << " length=" << count << " HEX=";
            for (int i = 0; i < count; ++i)
            {
                std::cout << (i ? " " : "") << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
                          << static_cast<unsigned>(bytes[i]);
            }
            std::string serial;
            for (int i = 0; i < count && bytes[i] != 0; ++i)
            {
                serial += bytes[i] >= 32 && bytes[i] <= 126 ? static_cast<char>(bytes[i]) : '?';
            }
            std::cout << std::dec << " serial=" << serial << " protocol="
                      << (count == 16 && serial.compare(0, 4, "QCAT") == 0 ? "QCAT" : "unrecognized") << '\n';
            ++replies;
        }
        std::cout << "replies=" << replies << '\n';
        return replies ? 0 : 1;
    }

  private:
    SOCKET socket_; // 绑定本机网卡的UDP套接字。
    bool started_; // 是否成功初始化Winsock。
};

/** 参数依次为本机IP、广播IP、设备端口和收集时长毫秒。 */
int main(int argc, char **argv)
{
    std::cout.setf(std::ios::unitbuf);
    QcatUdpDiscoveryTest test;
    return test.run(argc > 1 ? argv[1] : "192.168.1.109", argc > 2 ? argv[2] : "192.168.1.255",
                    argc > 3 ? std::atoi(argv[3]) : 5001, argc > 4 ? std::atoi(argv[4]) : 3000);
}
