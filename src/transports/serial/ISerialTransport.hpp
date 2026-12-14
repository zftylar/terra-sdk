#pragma once

#include "../ITransport.hpp"

#include <string>

namespace terra::transport
{
/**
 * 串口传输层抽象。
 *
 * 仅负责串口字节收发，不包含任何激光器协议语义。
 */
class ISerialTransport : public ITransport
{
  public:
    ~ISerialTransport() override = default;

    /**
     * @brief 获取当前串口名称。
     *
     * @return 例如 COM9。
     */
    virtual const std::string &portName() const = 0;
};

} // namespace terra::transport
