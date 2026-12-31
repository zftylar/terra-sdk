#include <terra/terra.h>

#include <cstring>
#include <iostream>
#include <string>

namespace
{
bool checkStatus(const char *name, terra_status_t status)
{
    if (status == TERRA_OK)
    {
        std::cout << "[PASS] " << name << std::endl;
        return true;
    }

    std::cout << "[FAIL] " << name << " (status=" << status << ")" << std::endl;
    return false;
}

bool readSerialNumber(terra_handle_t handle, std::string &serialNumber)
{
    char value[64]{};
    const terra_status_t status = terra_get_serial_number(handle, value);
    if (!checkStatus("terra_get_serial_number()", status))
    {
        return false;
    }

    serialNumber = value;
    std::cout << "  serial_number=" << serialNumber << std::endl;
    return true;
}

bool testSerialNumberWriteAndRestore(terra_handle_t handle)
{
    std::string originalSerialNumber;
    if (!readSerialNumber(handle, originalSerialNumber) || originalSerialNumber.empty() || originalSerialNumber.size() > 16)
    {
        std::cout << "[FAIL] serial number test requires a serial number of 1..16 bytes" << std::endl;
        return false;
    }

    std::string testSerialNumber = originalSerialNumber;
    testSerialNumber.back() = testSerialNumber.back() == 'Z' ? 'Y' : 'Z';
    const terra_status_t setStatus = terra_set_serial_number(handle, testSerialNumber.c_str());
    bool passed = checkStatus("terra_set_serial_number(test value)", setStatus);
    if (setStatus == TERRA_OK)
    {
        std::string actualSerialNumber;
        passed = readSerialNumber(handle, actualSerialNumber) && actualSerialNumber == testSerialNumber && passed;
        std::cout << (actualSerialNumber == testSerialNumber ? "[PASS] serial number write/readback" :
                                                                  "[FAIL] serial number write/readback")
                  << std::endl;
    }

    const terra_status_t restoreStatus = terra_set_serial_number(handle, originalSerialNumber.c_str());
    passed = checkStatus("terra_set_serial_number(restore original)", restoreStatus) && passed;
    if (restoreStatus == TERRA_OK)
    {
        std::string restoredSerialNumber;
        const bool readStatus = readSerialNumber(handle, restoredSerialNumber);
        const bool restored = readStatus && restoredSerialNumber == originalSerialNumber;
        std::cout << (restored ? "[PASS] serial number restored" : "[FAIL] serial number restored") << std::endl;
        passed = restored && passed;
    }

    return passed;
}

} // namespace

int main()
{
    terra_serial_laser_param_t connection{};
    std::strncpy(connection.port_name, "COM9", sizeof(connection.port_name) - 1);
    connection.baud_rate = 115200;
    connection.read_timeout_ms = 1000;
    connection.write_timeout_ms = 1000;

    bool passed = true;
    terra_handle_t handle = TERRA_INVALID_HANDLE;
    if (passed)
    {
        passed = checkStatus("terra_connect_serial_laser()", terra_connect_serial_laser(&connection, &handle));
    }

    if (passed)
    {
        terra_device_info_t info{};
        passed = checkStatus("terra_get_device_info()", terra_get_device_info(handle, &info)) && passed;
        if (passed)
        {
            std::cout << "  serial=" << info.serial_number << ", firmware=" << info.firmware_version << std::endl;
        }

        passed = testSerialNumberWriteAndRestore(handle) && passed;

        int wavelength = 0;
        const terra_status_t wavelengthStatus = terra_get_excitation_wavelength(handle, &wavelength);
        passed = checkStatus("terra_get_excitation_wavelength()", wavelengthStatus) && passed;
        if (wavelengthStatus == TERRA_OK)
        {
            std::cout << "  wavelength_nm=" << wavelength << std::endl;
        }

        float tecTemperature = 0.0F;
        const terra_status_t temperatureStatus = terra_laser_get_tec_temperature(handle, &tecTemperature);
        passed = checkStatus("terra_laser_get_tec_temperature()", temperatureStatus) && passed;
        if (temperatureStatus == TERRA_OK)
        {
            std::cout << "  tec_temperature_celsius=" << tecTemperature << std::endl;
        }

        terra_laser_status_t status{};
        uint8_t rawStatus[16]{};
        const terra_status_t statusResult = terra_laser_get_status(handle, &status, rawStatus);
        passed = checkStatus("terra_laser_get_status()", statusResult) && passed;
        if (statusResult == TERRA_OK)
        {
            std::cout << "  tec_ready_state=" << static_cast<int>(status.tec_ready_state)
                      << ", drive_power_on=" << static_cast<int>(status.drive_power_on) << ", raw_status=";
            for (int index = 0; index < 16; ++index)
            {
                std::cout << (index == 0 ? "" : ",") << static_cast<int>(rawStatus[index]);
            }
            std::cout << std::endl;
        }

        int32_t coefficients[4]{};
        int count = 4;
        const terra_status_t coefficientStatus = terra_get_laser_power_calibration(handle, coefficients, &count);
        passed = checkStatus("terra_get_laser_power_calibration()", coefficientStatus) && passed;
        if (coefficientStatus == TERRA_OK)
        {
            std::cout << "  coefficients=";
            for (int index = 0; index < count; ++index)
            {
                std::cout << (index == 0 ? "" : ",") << coefficients[index];
            }
            std::cout << std::endl;
        }

        // 老设备可能不支持锚点命令，仅打印结果；写入锚点属标定数据，实机测试不做。
        int32_t anchors[4]{};
        int anchorCount = 4;
        const terra_status_t anchorStatus = terra_get_laser_power_calibration_anchors(handle, anchors, &anchorCount);
        std::cout << "  power_calibration_anchors status=" << anchorStatus << ", values=";
        for (int index = 0; index < anchorCount; ++index)
        {
            std::cout << (index == 0 ? "" : ",") << anchors[index];
        }
        std::cout << std::endl;
    }

    if (handle != TERRA_INVALID_HANDLE)
    {
        checkStatus("terra_close_device()", terra_close_device(handle));
    }
    checkStatus("terra_shutdown()", terra_shutdown());
    return passed ? 0 : 1;
}
