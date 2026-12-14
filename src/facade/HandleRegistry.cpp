#include "HandleRegistry.h"

namespace terra::facade
{
HandleRegistry &HandleRegistry::instance()
{
    static HandleRegistry reg;
    return reg;
}

terra_handle_t HandleRegistry::allocate(const std::shared_ptr<core::LogicalDevice> &device)
{
    std::lock_guard<std::mutex> lock(mutex_);
    terra_handle_t h = nextHandle_++;
    devices_[h] = device;
    return h;
}

std::shared_ptr<core::LogicalDevice> HandleRegistry::get(terra_handle_t h)
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = devices_.find(h);
    return it != devices_.end() ? it->second : nullptr;
}

void HandleRegistry::release(terra_handle_t h)
{
    std::lock_guard<std::mutex> lock(mutex_);
    devices_.erase(h);
}

std::vector<terra_handle_t> HandleRegistry::getAllHandles()
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<terra_handle_t> handles;
    for (const auto &p : devices_)
    {
        handles.push_back(p.first);
    }
    return handles;
}

} // namespace terra::facade