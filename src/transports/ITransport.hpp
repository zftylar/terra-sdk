#pragma once
#include "../../include/terra/terra_status.h"
#include <cstdint>
#include <string>
#include <vector>

namespace terra::transport
{
/**
 * 通信层抽象
 * 职责：字节的收发，不感知协议语义
 */
class ITransport
{
  public:
    virtual ~ITransport() = default;

    virtual terra_status_t open() = 0;
    virtual terra_status_t close() = 0;
    virtual bool isOpen() const = 0;

    /**
     * 发送字节流
     * @param data    待发送数据
     * @param sleep_ms  睡眠（10=默认），因为发送后设备立即返回，睡眠10ms是为了让设备命令生效（执行完成）
     */
    virtual terra_status_t write(const std::vector<uint8_t> &data, int sleep_ms = 10) = 0;

    /**
     * 接收字节流
     * @param buf         接收缓冲区（调用方分配）
     * @param expected    期望接收字节数
     * @param actual      [out] 实际接收字节数
     * @param timeout_ms  超时（0=默认）
     */
    virtual terra_status_t read(std::vector<uint8_t> &buf, int expected, int &actual, int timeout_ms = 0) = 0;

    /** 发送后立刻接收（request-response 模式） */
    virtual terra_status_t transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response, int expectedResponseLen,
                                    int timeout_ms = 0) = 0;

    //读取设备序列号
    virtual void getSerialNumber(std::string &sn) = 0;
};

} // namespace terra::transport