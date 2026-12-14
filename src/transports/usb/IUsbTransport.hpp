#pragma once
#include "../ITransport.hpp"

namespace terra::transport
{
// USB 扩展接口
class IUsbTransport : public ITransport
{
  public:
    /** 不执行EP0校验，直接写入USB命令。 */
    virtual terra_status_t writeNoVerify(const std::vector<uint8_t> &data, int sleep_ms = 0) = 0;

    /**
     * @brief 多端点批量读
     * @param endpoint  端点地址（0x82）
     * @param buf       缓冲区
     * @param expected  期望字节数
     * @param actual    实际字节数
     * @param timeout   超时
     */
    virtual terra_status_t bulkRead(uint8_t endpoint, std::vector<uint8_t> &buf, int expected, int &actual, int timeout_ms = 0) = 0;

    virtual terra_status_t controlTransfer(uint8_t bRequest, std::vector<uint8_t> &response, int timeout_ms = 0) = 0;
};
} // namespace terra::transport
