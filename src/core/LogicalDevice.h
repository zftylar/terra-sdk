#pragma once
#include "../../include/terra/terra_types.h"
#include "../drivers/interfaces/IDevice.hpp"
#include "../drivers/execution/DeviceOperationProxy.h"
#include "SpectrumProcessor.h"
#include <memory>
#include <mutex>
#include <string>
#include <vector>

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

    // 当前设备句柄独立持有的软件光谱处理器。
    SpectrumProcessor processing;
    // 加载算法参数并校验本次请求，返回不可变的处理快照。
    terra_status_t prepareProcessing(SpectrumProcessor::Snapshot &snapshot, terra_spectrum_processing_info_t &info);
    // 执行校正并记录失败阶段，保留最后成功处理结果。
    void processSpectrum(const SpectrumProcessor::Snapshot &snapshot, std::vector<double> &spectrum,
                         terra_spectrum_processing_info_t &info) const;

    /** 首次采集前加载坏点配置。 */
    void prepareBadPixelCorrection();
    /** 成功读写后同步坏点配置。 */
    void updateBadPixels(const std::vector<int> &pixels);
    /** 同步光谱反转状态以映射物理坏点。 */
    void updateBadPixelInversion(bool inverted);
    /** 校正待返回的完整光谱。 */
    void correctBadPixels(std::vector<double> &spectrum) const;
    /** 连续采集仅在有坏点时复制并校正回调帧。 */
    const std::vector<double> &correctedSpectrum(const std::vector<double> &spectrum, std::vector<double> &scratch) const;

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
    mutable std::mutex badPixelMutex_; // 保护采集与参数设置共享的坏点配置。
    std::vector<int> badPixels_; // 已排序、去重的坏点索引。
    bool badPixelsLoaded_ = false; // 当前连接已读取或设置坏点配置。
    bool badPixelInverted_ = false; // 当前输出是否反转。
    uint16_t vendorId_ = 0;              // 连接时从 USB 描述符读取的厂商 ID。
    uint16_t productId_ = 0;             // 连接时从 USB 描述符读取的产品 ID。
    bool hasUsbIdentifiers_ = false;     // 当前逻辑设备是否具备有效 USB VID/PID。
};

} // namespace terra::core
