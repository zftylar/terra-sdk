/** @file test_serial_laser_concurrency_hardware.cpp
 * @brief 只读并发访问串口激光器并测试并发关闭，不启用激光发射。
 */
#include <terra/terra.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <thread>
#include <vector>

int main(int argc, char **argv)
{
    terra_serial_laser_param_t param{};
    std::snprintf(param.port_name, sizeof(param.port_name), "%s", argc > 1 ? argv[1] : "COM5");
    terra_handle_t handle = TERRA_INVALID_HANDLE;
    terra_status_t status = terra_connect_serial_laser(&param, &handle);
    if (status != TERRA_OK)
    {
        std::cerr << "连接串口激光器失败 status=" << status << std::endl;
        terra_shutdown();
        return 1;
    }
    char serial[64] = {};
    char firmware[64] = {};
    const terra_status_t snStatus = terra_get_serial_number(handle, serial);
    const terra_status_t fwStatus = terra_get_firmware_version(handle, firmware);
    std::cout << "serial=" << serial << " firmware=" << firmware << " serial_status=" << snStatus
              << " firmware_status=" << fwStatus << std::endl;
    std::atomic<int> failures(0);
    std::atomic<int> completed(0);
    std::vector<std::thread> workers;
    for (int thread = 0; thread < 4; ++thread)
    {
        workers.emplace_back([&, thread]()
        {
            for (int index = 0; index < 5; ++index)
            {
                char value[64] = {};
                const terra_status_t result = thread % 2 == 0 ? terra_get_serial_number(handle, value)
                    : terra_get_firmware_version(handle, value);
                if (result != TERRA_OK || value[0] == '\0')
                {
                    ++failures;
                }
                ++completed;
            }
        });
    }
    for (size_t index = 0; index < workers.size(); ++index)
    {
        workers[index].join();
    }
    std::cout << "并发查询 completed=" << completed << " failures=" << failures << std::endl;
    std::atomic<bool> go(false);
    std::atomic<int> closed(0);
    workers.clear();
    for (int thread = 0; thread < 12; ++thread)
    {
        workers.emplace_back([&]()
        {
            while (!go)
            {
                std::this_thread::yield();
            }
            char value[64] = {};
            const terra_status_t result = terra_get_firmware_version(handle, value);
            if (result == TERRA_ERR_DEVICE_CLOSED || result == TERRA_ERR_INVALID_HANDLE)
            {
                ++closed;
            }
            else if (result != TERRA_OK)
            {
                ++failures;
            }
        });
    }
    go = true;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const terra_status_t closeStatus = terra_close_device(handle);
    for (size_t index = 0; index < workers.size(); ++index)
    {
        workers[index].join();
    }
    const terra_status_t shutdownStatus = terra_shutdown();
    std::cout << "并发关闭 close=" << closeStatus << " canceled=" << closed << " shutdown=" << shutdownStatus
              << " failures=" << failures << std::endl;
    return snStatus == TERRA_OK && fwStatus == TERRA_OK && completed == 20 && failures == 0 && closed > 0
        && closeStatus == TERRA_OK && shutdownStatus == TERRA_OK ? 0 : 1;
}
