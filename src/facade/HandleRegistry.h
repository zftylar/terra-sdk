#pragma once
#include "../../include/terra/terra_export.h"
#include "../../include/terra/terra_types.h"
#include "../core/LogicalDevice.h"
#include <map>
#include <memory>
#include <mutex>

namespace terra::facade
{
/**
 * 句柄 ↔ 逻辑设备映射表（线程安全）
 */
class TERRA_API HandleRegistry
{
  public:
    static HandleRegistry &instance();

    // 分配新句柄
    terra_handle_t allocate(const std::shared_ptr<core::LogicalDevice> &device);

    // 查询设备
    std::shared_ptr<core::LogicalDevice> get(terra_handle_t h);

    // 释放句柄
    void release(terra_handle_t h);

    // 获取所有句柄
    std::vector<terra_handle_t> getAllHandles();

  private:
    HandleRegistry() = default;

    std::map<terra_handle_t, std::shared_ptr<core::LogicalDevice>> devices_;
    std::mutex mutex_;
    terra_handle_t nextHandle_ = 1;
};

} // namespace terra::facade
