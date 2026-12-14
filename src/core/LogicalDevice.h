#pragma once
#include "../../include/terra/terra_types.h"
#include "../drivers/interfaces/IDevice.hpp"
#include "../drivers/execution/DeviceOperationProxy.h"
#include <memory>
#include <mutex>
#include <string>

namespace terra::core
{
/**
 * 逻辑设备（对 Driver 的统一包装）
 * 对外隐藏具体设备实现
 */
class LogicalDevice
{
  public:
    explicit LogicalDevice(const std::shared_ptr<driver::IDevice> &driver, uint16_t vendorId = 0,
                           uint16_t productId = 0, bool hasUsbIdentifiers = false);

    terra_status_t open();
    terra_status_t close();
    bool isOpen() const;

    // 设备信息
    terra_device_type_t deviceType() const;
    terra_capability_t capabilities() const;
    int pixelCount() const;
    // 获取连接时从 USB 描述符读取的厂商 ID。
    terra_status_t getVendorId(uint16_t &vendorId) const;
    // 获取连接时从 USB 描述符读取的产品 ID。
    terra_status_t getProductId(uint16_t &productId) const;

    std::string getSerialNumber() const;

    /**
     * @brief 使用设备已有工作队列执行完整操作；未迁移的设备保留原有调用路径。
     *
     * @param operation 对目标驱动执行的操作。
     * @return 操作执行结果。
     */
    terra_status_t executeOperation(const std::function<terra_status_t(driver::IDevice &)> &operation) const;

    /**
     * @brief 执行由设备自身管理调度的特殊入口。
     * @param operation 采集、停止或状态快照操作。
     * @return 设备入口的执行结果。
     */
    terra_status_t executeEntry(const std::function<terra_status_t(driver::IDevice &)> &operation) const;

    // 获取原始驱动
    driver::IDevice *driver() const
    {
        return driver_.get();
    }

  private:
    std::shared_ptr<driver::IDevice> driver_;
    // 代理与驱动具有相同会话生命周期，代理不会被驱动反向持有。
    std::unique_ptr<driver::DeviceOperationProxy> operationProxy_;
    mutable std::mutex closeMutex_; // 串行化同一设备的重复关闭。
    bool closed_ = false; // 当前逻辑设备是否已完成关闭。
    mutable std::mutex serialMutex_; // 保护序列号缓存的并发访问。
    mutable std::string cachedSn_;
    uint16_t vendorId_ = 0;              // 连接时从 USB 描述符读取的厂商 ID。
    uint16_t productId_ = 0;             // 连接时从 USB 描述符读取的产品 ID。
    bool hasUsbIdentifiers_ = false;     // 当前逻辑设备是否具备有效 USB VID/PID。
};

} // namespace terra::core
