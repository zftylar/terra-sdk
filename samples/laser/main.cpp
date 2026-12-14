/**
 * @file main.cpp
 * @brief 演示使用发布版 SDK 控制串口激光器。
 *
 * 本示例会实际发射激光。每次发射固定持续三秒，并在任何退出路径关闭激光器。
 */
#include <terra/terra.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <thread>


/**
 * 运行：
 * cmake --build build --target example_serial_laser -j 12
 * .\build\samples\example_serial_laser.exe COM9 115200
 */
namespace
{
constexpr int kDefaultBaudRate = 115200;
constexpr int kEmissionDurationSeconds = 5;
constexpr int kTecReadyTimeoutSeconds = 10;
constexpr int kTecPollIntervalSeconds = 1;
constexpr int kFirstLaserPowerMw = 100;
constexpr int kLastLaserPowerMw = 500;
constexpr int kLaserPowerStepMw = 100;

bool checkStatus(const char *operation, terra_status_t status)
{
    if (status == TERRA_OK)
    {
        std::cout << "[PASS] " << operation << std::endl;
        return true;
    }

    std::cerr << "[FAIL] " << operation << " (status=" << status << ")" << std::endl;
    return false;
}

/**
 * 激光器关闭保护。
 *
 * 只要连接已成功，无论示例在哪个步骤失败，析构时都会发送总关闭命令并释放设备句柄。
 */
class LaserCloseGuard
{
  public:
    explicit LaserCloseGuard(terra_handle_t handle) : handle_(handle)
    {
    }

    ~LaserCloseGuard()
    {
        close();
    }

    LaserCloseGuard(const LaserCloseGuard &) = delete;
    LaserCloseGuard &operator=(const LaserCloseGuard &) = delete;

    /**
     * @brief 关闭激光器并释放设备句柄。
     *
     * @return TERRA_OK 表示关闭成功。
     */
    terra_status_t close()
    {
        if (handle_ == TERRA_INVALID_HANDLE)
        {
            return TERRA_OK;
        }

        // 即使此前的开启命令返回错误，也保守地发送总关闭命令。
        const terra_status_t laserOffStatus = terra_laser_set_all_off(handle_);
        const terra_status_t closeStatus = terra_close_device(handle_);
        handle_ = TERRA_INVALID_HANDLE;
        return laserOffStatus != TERRA_OK ? laserOffStatus : closeStatus;
    }

  private:
    // 当前持有的已连接激光器句柄。
    terra_handle_t handle_;
};

bool waitForTecReady(terra_handle_t handle)
{
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(kTecReadyTimeoutSeconds);

    while (true)
    {
        terra_laser_status_t status{};
        uint8_t rawStatus[16]{};
        if (!checkStatus("terra_laser_get_status()", terra_laser_get_status(handle, &status, rawStatus)))
        {
            return false;
        }

        const float temperature = (status.tec_temperature_sign == 0 ? 1.0F : -1.0F) *
                                  (static_cast<float>(status.tec_temperature_integer) +
                                   static_cast<float>(status.tec_temperature_decimal) / 100.0F);
        std::cout << "TEC temperature: " << temperature
                  << " C, TEC ready state = " << static_cast<int>(status.tec_ready_state) << std::endl;
        if (status.tec_ready_state == 1)
        {
            return true;
        }

        if (std::chrono::steady_clock::now() >= deadline)
        {
            std::cerr << "TEC did not become ready within " << kTecReadyTimeoutSeconds << " seconds." << std::endl;
            return false;
        }

        std::this_thread::sleep_for(std::chrono::seconds(kTecPollIntervalSeconds));
    }
}

bool emitAtPower(terra_handle_t handle, int powerMw)
{
    if (!waitForTecReady(handle))
    {
        return false;
    }

    if (!checkStatus("terra_laser_set_power_mw()", terra_laser_set_power_mw(handle, powerMw)))
    {
        return false;
    }

    std::cout << "Setting laser power to " << powerMw << " mW and starting emission for "
              << kEmissionDurationSeconds << " seconds." << std::endl;
    const terra_status_t laserOnStatus = terra_laser_set_emission_on(handle);
    if (!checkStatus("terra_laser_set_emission_on()", laserOnStatus))
    {
        return false;
    }

    std::this_thread::sleep_for(std::chrono::seconds(kEmissionDurationSeconds));
    if (!checkStatus("terra_laser_set_emission_off()", terra_laser_set_emission_off(handle)))
    {
        return false;
    }

    float tecTemperature = 0.0F;
    if (!checkStatus("terra_laser_get_tec_temperature()", terra_laser_get_tec_temperature(handle, &tecTemperature)))
    {
        return false;
    }

    std::cout << "TEC temperature after " << powerMw << " mW emission: " << tecTemperature << " C" << std::endl;
    return true;
}

int runLaserExample(const char *portName, int baudRate)
{
    terra_serial_laser_param_t connection{};
    const int written = std::snprintf(connection.port_name, sizeof(connection.port_name), "%s", portName);
    if (written < 0 || written >= static_cast<int>(sizeof(connection.port_name)))
    {
        std::cerr << "Invalid COM port name." << std::endl;
        return 2;
    }

    connection.baud_rate = baudRate;
    connection.read_timeout_ms = 1000;
    connection.write_timeout_ms = 1000;

    terra_handle_t handle = TERRA_INVALID_HANDLE;
    if (!checkStatus("terra_connect_serial_laser()", terra_connect_serial_laser(&connection, &handle)))
    {
        return 1;
    }

    LaserCloseGuard closeGuard(handle);

    char serialNumber[64]{};
    char firmwareVersion[64]{};
    int wavelength = 0;
    bool succeeded = checkStatus("terra_get_serial_number()", terra_get_serial_number(handle, serialNumber));
    succeeded = checkStatus("terra_get_firmware_version()", terra_get_firmware_version(handle, firmwareVersion)) && succeeded;
    succeeded = checkStatus("terra_get_excitation_wavelength()", terra_get_excitation_wavelength(handle, &wavelength)) &&
                succeeded;
    succeeded = checkStatus("terra_laser_set_drive_power_on()", terra_laser_set_drive_power_on(handle)) && succeeded;
    succeeded = checkStatus("terra_laser_set_tec_temperature()", terra_laser_set_tec_temperature(handle, -10)) && succeeded;
    succeeded = checkStatus("terra_laser_set_tec_on()", terra_laser_set_tec_on(handle)) && succeeded;

    if (succeeded)
    {
        std::cout << "Serial number      : " << serialNumber << std::endl;
        std::cout << "Firmware version  : " << firmwareVersion << std::endl;
        std::cout << "Excitation wavelength: " << wavelength << " nm" << std::endl;
    }

    for (int powerMw = kFirstLaserPowerMw; powerMw <= kLastLaserPowerMw && succeeded; powerMw += kLaserPowerStepMw)
    {
        succeeded = emitAtPower(handle, powerMw);
    }

    const terra_status_t closeStatus = closeGuard.close();
    succeeded = checkStatus("terra_close_device()", closeStatus) && succeeded;
    return succeeded ? 0 : 1;
}

} // namespace

int main(int argc, char *argv[])
{
    if (argc < 2 || argc > 3)
    {
        std::cerr << "Usage: serial_laser_example <port> [baud_rate]\n"
                  << "Example: serial_laser_example /dev/ttyUSB0 115200\n";
        return 2;
    }

    const char *portName = argv[1];
    const int baudRate = argc == 3 ? std::atoi(argv[2]) : kDefaultBaudRate;
    if (baudRate <= 0)
    {
        std::cerr << "Invalid baud rate: " << argv[2] << std::endl;
        return 2;
    }

    const int result = runLaserExample(portName, baudRate);
    const terra_status_t shutdownStatus = terra_shutdown();
    return checkStatus("terra_shutdown()", shutdownStatus) && result == 0 ? 0 : 1;
}
