#pragma once

#include <cstdint>
#include <vector>

namespace USBRamanCmd
{
// Defines the byte count of a fixed-length USB Raman response.
inline constexpr int32_t RESP_DATA_LENGTH = 16;

// Starts or stops the Raman scanning motor.
inline const std::vector<uint8_t> cmd_set_raman_scan_on{0x03, 0x00, 0x91};
inline const std::vector<uint8_t> cmd_set_raman_scan_off{0x03, 0x00, 0x90};

// Reads or writes the Raman-shift offset.
inline const std::vector<uint8_t> cmd_get_raman_shift_gap{0x05, 0x1F};
inline const std::vector<uint8_t> cmd_set_raman_shift_gap{0x06, 0x1F};

    /****以下命令都是EPO方式通信*****/
//读取电池温度（拉曼）
inline const std::vector<uint8_t> cmd_get_battery_temperature = {0xD7};

//读取电池电压
inline const std::vector<uint8_t> cmd_get_battery_voltage = {0xD8};

//检查与PMIC通讯是否正常（数据：值为0x0000或0x0080为正常）
inline const std::vector<uint8_t> cmd_get_register_status = {0xD9};

//读取电池电量
inline const std::vector<uint8_t> cmd_get_battery_status = {0xDB};

//检查CCD制冷是否到位（数据：第一位为0x11代表成功）
inline const std::vector<uint8_t> cmd_check_ccd_tec_status = {0xE1};

} // namespace USBRamanCmd
