#pragma once
#include "../../include/terra/terra_types.h"
#include "../core/ModelProfile.h"
#include "../transports/usb/UsbTransport.h"
#include <vector>

namespace terra::services
{
//发现设备信息结构体
struct ScannedUsbDevice
{
    bool configurationOnly = false; // 未配置设备仅允许参数维护，不执行型号初始化。
    core::ModelProfile profile;   // 完整型号信息
    libusb_device_handle *handle; // 已 open+claim 的 handle
    // 端点信息（按设备型号可能不同）
    uint8_t ep_out = 0x01;
    uint8_t ep_int_in = 0x81;
    uint8_t ep_bulk_in = 0x82;
    uint32_t timeout_ms = 2000;
};

/**
 * 设备发现服务（USB / Net / Serial）
 */
class DiscoveryService
{
  public:
    static DiscoveryService &instance();

    /** 扫描 USB 设备 */
    std::vector<ScannedUsbDevice> scanUsbDevices(int bus = -1, int address = -1, const char *serial = nullptr,
                                                  const uint8_t *ports = nullptr, int portCount = 0, bool factoryMode = false);

    /** 检查是否是光谱仪 USB */
    static bool isSpectrometerUsb(uint16_t vid, uint16_t pid);
    static bool isLaserUsb(uint16_t vid, uint16_t pid);

  private:
    DiscoveryService() = default;

    // VID/PID 映射表
    static constexpr uint16_t SPEC_VID = 0x1234; // 示意
    static constexpr uint16_t SPEC_PID_USB = 0x5001;
    static constexpr uint16_t LASER_VID = 0x5678;
    static constexpr uint16_t LASER_PID_USB = 0x6001;
};

} // namespace terra::services