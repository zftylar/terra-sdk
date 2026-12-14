// src/drivers/spectrometer/SpectrometerFactory.hpp
#pragma once
#include "../../services/DiscoveryService.h" // ScannedUsbDevice 定义
#include "../interfaces//IDevice.hpp"
#include <memory>

namespace terra::driver
{
/**
 * 光谱仪驱动工厂（原 SpectrometerDriverFactory 重命名）
 *
 * 唯一职责：
 *   根据 ScannedUsbDevice 中的 SN 前4字符，
 *   装配 Transport + ModelProfile，
 *   返回对应型号的 IDeviceDriver 子类实例。
 *
 * 未识别型号使用 UnknownSpectrometer。
 * 该通用驱动仅执行可确认的公共 USB 命令；无法安全确定数据格式的专属功能返回不支持。
 *
 * 新增型号：只需新增子类 .hpp + 在 create() 中加一行 if，零改动其他代码。
 */
class SpectrometerFactory
{
  public:
    SpectrometerFactory() = delete; // 纯静态工厂，禁止实例化

    /**
     * 根据已扫描的 USB 设备信息，创建对应型号的驱动对象
     *
     * @param item  DiscoveryService::scanUsbDevices() 返回的设备描述
     * @return      对应型号的 IDeviceDriver 子类；失败时返回 nullptr
     */
    static std::shared_ptr<IDevice> create(const services::ScannedUsbDevice &item);
};

} // namespace terra::driver
