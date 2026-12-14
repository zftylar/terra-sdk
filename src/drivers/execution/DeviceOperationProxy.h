#pragma once

#include "DeviceCommandExecutor.h"
#include "../interfaces/IDevice.hpp"

#include <functional>
#include <memory>

namespace terra
{
namespace driver
{
/** @brief 暴露设备唯一工作队列，供会话代理复用。 */
class IDeviceOperationExecutor
{
  public:
    virtual ~IDeviceOperationExecutor() = default;

    /** @brief 获取设备已有的命令执行器。 */
    virtual DeviceCommandExecutor &deviceOperationExecutor() = 0;
};

/**
 * @brief 使用设备现有工作队列执行完整操作，并在调用期间持有设备对象。
 *
 * 此类不创建线程，也不拥有执行器；调用方必须保证执行器的生命周期覆盖代理的调用。
 */
class DeviceOperationProxy
{
  public:
    /**
     * @brief 绑定目标设备及其已有的命令执行器。
     *
     * @param device 需要保持存活的目标设备。
     * @param executor 该设备唯一的命令执行器。
     */
    DeviceOperationProxy(const std::shared_ptr<IDevice> &device, DeviceCommandExecutor &executor)
        : device_(device), executor_(executor)
    {
    }

    /**
     * @brief 同步执行一个完整设备操作。
     *
     * @param operation 在设备工作线程执行的操作。
     * @return 操作实际返回的状态；设备无效或队列关闭时返回对应错误。
     */
    terra_status_t execute(const std::function<terra_status_t(IDevice &)> &operation) const
    {
        if (!device_ || !operation)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const std::shared_ptr<IDevice> device = device_;
        return executor_.execute([device, operation]() { return operation(*device); });
    }

    /**
     * @brief 在调用线程执行负责自身调度的设备入口，保持设备生命周期。
     * @param operation 负责检查采集状态或等待回调的设备入口。
     * @return 设备入口返回的状态。
     */
    terra_status_t executeEntry(const std::function<terra_status_t(IDevice &)> &operation) const
    {
        if (!device_ || !operation)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const std::shared_ptr<IDevice> device = device_;
        return operation(*device);
    }

  private:
    // 保持目标设备在代理使用期间存活。
    std::shared_ptr<IDevice> device_;
    // 引用设备已有工作队列，避免为同一设备创建第二条队列。
    DeviceCommandExecutor &executor_;
};

} // namespace driver
} // namespace terra
