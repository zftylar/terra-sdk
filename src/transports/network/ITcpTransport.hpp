#pragma once

#include "../../../include/terra/terra_status.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace terra
{
namespace transport
{
/** TCP字节流接口；协议分帧和命令长度由设备驱动负责。 */
class ITcpTransport
{
  public:
    /**
     * 释放传输对象。
     */
    virtual ~ITcpTransport()
    {
    }

    /**
     * 建立TCP连接。
     */
    virtual terra_status_t open() = 0;

    /**
     * 取消正在执行的操作并关闭连接。
     */
    virtual terra_status_t close() = 0;

    /**
     * 返回本地连接状态，不主动探测远端。
     */
    virtual bool isOpen() const = 0;

    /**
     * 在总超时内完整发送数据；失败后连接失效。
     * @param data 待发送字节流。
     * @param timeoutMs 总超时毫秒数，必须大于零。
     */
    virtual terra_status_t send(const std::vector<uint8_t> &data, int timeoutMs = 1000) = 0;

    /**
     * 累计接收指定长度，不消费后续字节；失败保留本次已收数据并关闭连接。
     * @param data 输出本次接收到的数据。
     * @param expectedBytes 期望字节数，必须大于零。
     * @param firstByteTimeoutMs 首字节超时毫秒数。
     * @param idleTimeoutMs 相邻接收之间的空闲超时毫秒数。
     * @param totalTimeoutMs 整次接收的总超时毫秒数。
     */
    virtual terra_status_t receiveExact(std::vector<uint8_t> &data, size_t expectedBytes, int firstByteTimeoutMs,
                                       int idleTimeoutMs, int totalTimeoutMs) = 0;
};
}
}
