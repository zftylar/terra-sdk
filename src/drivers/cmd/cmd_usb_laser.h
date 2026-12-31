#pragma once

#include <cstdint>
#include <vector>

namespace USBLaserCmd
{
    // Defines the byte count of a fixed-length laser response.
    inline constexpr int32_t RESP_DATA_LENGTH = 16;

    // 设备通用信息命令。串口激光器和 USB 激光器使用相同的18字节命令负载。
    inline const std::vector<uint8_t> cmd_get_serial_number{0x05, 0x00};
    inline const std::vector<uint8_t> cmd_set_serial_number{0x06, 0x00};
    inline const std::vector<uint8_t> cmd_get_excitation_wavelength{0x05, 0x05};
    inline const std::vector<uint8_t> cmd_set_excitation_wavelength{0x06, 0x05};
    inline const std::vector<uint8_t> cmd_get_laser_power_calibration_coefficient{0x05, 0x0F};
    inline const std::vector<uint8_t> cmd_set_laser_power_calibration_coefficient{0x06, 0x0F};
    inline const std::vector<uint8_t> cmd_get_firmware_version{0x05, 0x11};
    inline const std::vector<uint8_t> cmd_set_firmware_version{0x06, 0x11};
    inline const std::vector<uint8_t> cmd_get_laser_power_calibration_coefficient_anchor{0x05, 0x30};
    inline const std::vector<uint8_t> cmd_set_laser_power_calibration_coefficient_anchor{0x06, 0x30};
    // 8.1.0 和 8.1.1 固件使用 05 15 / 06 15 访问功率标尺锚点，其他版本使用上面的 05 30 / 06 30。
    inline const std::vector<uint8_t> cmd_get_laser_power_calibration_coefficient_anchor_v810{0x05, 0x15};
    inline const std::vector<uint8_t> cmd_set_laser_power_calibration_coefficient_anchor_v810{0x06, 0x15};

    // Controls all laser functions together.
    inline const std::vector<uint8_t> cmd_set_laser_all_on{0x03, 0x00, 0x11};
    inline const std::vector<uint8_t> cmd_set_laser_all_off{0x03, 0x00, 0x00};

    // Controls the laser power supply.
    inline const std::vector<uint8_t> cmd_set_laser_power_on{0x03, 0x00, 0x21};
    inline const std::vector<uint8_t> cmd_set_laser_power_off{0x03, 0x00, 0x20};
    inline const std::vector<uint8_t> cmd_set_laser_shutter_on{0x03, 0x00, 0x22};
    inline const std::vector<uint8_t> cmd_set_laser_shutter_off{0x03, 0x00, 0x23};

    // 串口激光器电源开关使用独立子命令，不能误用 USB 的 0x21/0x20。
    inline const std::vector<uint8_t> cmd_set_serial_laser_power_on{0x03, 0x00, 0x51};
    inline const std::vector<uint8_t> cmd_set_serial_laser_power_off{0x03, 0x00, 0x50};

    // Controls laser emission.
    inline const std::vector<uint8_t> cmd_set_laser_on{0x03, 0x00, 0x31};
    inline const std::vector<uint8_t> cmd_set_laser_off{0x03, 0x00, 0x30};

    // Controls the laser TEC.
    inline const std::vector<uint8_t> cmd_set_laser_tec_on{0x03, 0x00, 0x41};
    inline const std::vector<uint8_t> cmd_set_laser_tec_off{0x03, 0x00, 0x40};

    // Configures laser power, current, frequency, and TEC temperature.
    inline const std::vector<uint8_t> cmd_set_laser_power{0x04, 0x01};
    inline const std::vector<uint8_t> cmd_set_laser_current{0x04, 0x02};
    inline const std::vector<uint8_t> cmd_set_laser_frequency{0x04, 0x03}; //仅THBD型号支持
    inline const std::vector<uint8_t> cmd_set_laser_tec_temperature{0x04, 0x04};

    // Configures BLADE laser PWM power. 仅BLADE型号支持
    // PWM 模式下设置激光电流。
    inline const std::vector<uint8_t> cmd_set_pwm_current{0x04, 0x05};
    // PWM 模式下设置激光功率。
    inline const std::vector<uint8_t> cmd_set_laser_pwm_power{0x04, 0x06};

    // Reads or writes the laser state.
    inline const std::vector<uint8_t> cmd_get_laser_status{0x05, 0x13};

    //检查激光器制冷是否到位（数据：第一位为0x11代表成功）,在cmd_get_laser_status返回值第11字节已包含
    inline const std::vector<uint8_t> cmd_check_laser_tec_status = {0xE2};

} // namespace USBLaserCmd
