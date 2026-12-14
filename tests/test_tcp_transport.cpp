#include "../src/transports/network/TcpTransport.h"
#include <chrono>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>
#if !defined(_WIN32)
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace
{
// 检查测试条件，失败时输出上下文。
void require(bool condition, const char *message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

// 本地服务端负责验证请求完整性并产生拆包、粘包和超时场景。
void serve(std::promise<int> &ready)
{
    const auto listener = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = 0;
    inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
    if (::bind(listener, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0 || listen(listener, 1) != 0)
    {
        ready.set_exception(std::make_exception_ptr(std::runtime_error("listen failed")));
        return;
    }
#if defined(_WIN32)
    int addressLength = sizeof(address);
#else
    socklen_t addressLength = sizeof(address);
#endif
    getsockname(listener, reinterpret_cast<sockaddr *>(&address), &addressLength);
    ready.set_value(ntohs(address.sin_port));
    for (int scenario = 0; scenario < 6; ++scenario)
    {
        fd_set waiting;
        FD_ZERO(&waiting);
        FD_SET(listener, &waiting);
        timeval timeout = {3, 0};
        if (select(static_cast<int>(listener) + 1, &waiting, nullptr, nullptr, &timeout) <= 0)
        {
            break;
        }
        const auto peer = accept(listener, nullptr, nullptr);
        if (scenario == 0)
        {
            char request[18];
            int collected = 0;
            while (collected < 18)
            {
                const int count = recv(peer, request + collected, 18 - collected, 0);
                if (count <= 0)
                {
                    break;
                }
                collected += count;
            }
            ::send(peer, "abc", 3, 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            ::send(peer, "defghNEXT", 9, 0);
        }
        else if (scenario == 1)
        {
            ::send(peer, "ab", 2, 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        }
        else if (scenario == 2)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        }
        else if (scenario == 4)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        }
        else if (scenario == 5)
        {
            ::send(peer, "ab", 2, 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
        }
#if defined(_WIN32)
        closesocket(peer);
#else
        ::close(peer);
#endif
    }
#if defined(_WIN32)
    closesocket(listener);
#else
    ::close(listener);
#endif
}
}

// 验证累计接收、后续数据保留、超时、取消、远端关闭及重连。
int main()
{
#if defined(_WIN32)
    WSADATA data;
    WSAStartup(MAKEWORD(2, 2), &data);
#endif
    std::promise<int> ready;
    std::thread server(serve, std::ref(ready));
    int result = 0;
    try
    {
        const int port = ready.get_future().get();
        terra::transport::TcpTransport tcp("127.0.0.1", port, "127.0.0.1");
        std::vector<uint8_t> bytes;
        const terra_status_t openStatus = tcp.open();
        std::cout << "open status=" << openStatus << '\n';
        require(openStatus == TERRA_OK, "open");
        require(tcp.send(std::vector<uint8_t>(18, 7)) == TERRA_OK, "send complete request");
        require(tcp.receiveExact(bytes, 8, 500, 500, 1000) == TERRA_OK, "fragmented receive");
        require(std::string(bytes.begin(), bytes.end()) == "abcdefgh", "fragment content");
        require(tcp.receiveExact(bytes, 4, 500, 500, 1000) == TERRA_OK, "coalesced remainder");
        require(std::string(bytes.begin(), bytes.end()) == "NEXT", "remainder content");
        tcp.close();
        require(tcp.open() == TERRA_OK, "reopen");
        require(tcp.receiveExact(bytes, 4, 500, 50, 1000) == TERRA_ERR_TIMEOUT, "idle timeout");
        require(bytes.size() == 2 && !tcp.isOpen(), "partial receive invalidates connection");
        require(tcp.open() == TERRA_OK, "reopen cancellation");
        auto receiving = std::async(std::launch::async, [&tcp, &bytes]() { return tcp.receiveExact(bytes, 4, 5000, 5000, 5000); });
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        const auto start = std::chrono::steady_clock::now();
        tcp.close();
        require(receiving.get() == TERRA_ERR_DEVICE_CLOSED, "close cancels receive");
        require(std::chrono::steady_clock::now() - start < std::chrono::seconds(1), "bounded cancellation");
        require(tcp.open() == TERRA_OK, "reopen remote close");
        require(tcp.receiveExact(bytes, 1, 1000, 1000, 1000) == TERRA_ERR_DEVICE_IO, "remote EOF");
        require(!tcp.isOpen(), "EOF invalidates connection");
        require(tcp.open() == TERRA_OK, "reopen first byte timeout");
        require(tcp.receiveExact(bytes, 4, 50, 500, 1000) == TERRA_ERR_TIMEOUT, "first byte timeout");
        require(bytes.empty(), "no first byte");
        require(tcp.open() == TERRA_OK, "reopen total timeout");
        require(tcp.receiveExact(bytes, 4, 500, 500, 150) == TERRA_ERR_TIMEOUT, "absolute total timeout");
        require(!tcp.isOpen(), "total timeout invalidates connection");
        terra::transport::TcpTransport invalid("invalid", port);
        require(invalid.open() == TERRA_ERR_INVALID_PARAM, "invalid address");
        std::cout << "TCP transport tests passed\n";
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        result = 1;
    }
    server.join();
#if defined(_WIN32)
    WSACleanup();
#endif
    return result;
}
