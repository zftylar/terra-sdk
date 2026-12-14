#pragma once

#include "../../../transports/usb/IUsbTransport.hpp"

#include <memory>

namespace terra
{
namespace driver
{
/** USB 光谱仪主板电源初始化辅助类。 */
class UsbMotherboardPowerInitializer
{
  public:
    // 发送主板开机命令并通过D1状态确认主板已开启。
    static terra_status_t initialize(const std::shared_ptr<transport::IUsbTransport> &transport);

  private:
    // 读取D1响应并判断主板是否已经开启。
    static terra_status_t getPowerState(const std::shared_ptr<transport::IUsbTransport> &transport, bool &enabled);

    // 在指定超时时间内轮询D1，等待主板完成启动。
    static terra_status_t waitForPowerOn(const std::shared_ptr<transport::IUsbTransport> &transport, int timeoutMs);
};

} // namespace driver
} // namespace terra
