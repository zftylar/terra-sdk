#pragma once

#include "ISpectrometer.hpp"

#include <cstdint>
#include <vector>

namespace terra
{
namespace driver
{
/**
 * @brief 一帧光谱及设备端帧信息。
 */
struct SpectrumFrameInfo
{
    std::vector<double> spectrum; // 当前帧的像素强度数据。
    double integrationTimeMs = 0.0; // 当前帧尾中记录的实际积分时间，单位毫秒。
    uint32_t frameIndex = 0; // 当前帧尾中记录的设备有效帧计数值。
};

/**
 * 支持设备端多帧光谱缓存的光谱仪接口。
 *
 * 实现该接口的设备同时具备 ISpectrometer 定义的单帧采集能力。
 */
class IBufferedSpectrometer : public ISpectrometer
{
  public:
    virtual ~IBufferedSpectrometer()
    {
    }

    // 设置设备帧缓冲区需要采集的帧数。
    virtual terra_status_t setFrameBufferNumber(int frameCount) = 0;

    // 检查帧缓冲区是否采集完成以及当前缓存帧数。
    // Frame-buffer status API.
    virtual terra_status_t checkFrameBuffer(bool &complete, int &frameCount) = 0;

    /**
     * @brief 从设备帧缓存读取光谱及每帧信息。
     *
     * @param frames [out] 输出帧列表；每帧包含光谱、积分时间和设备帧索引。
     * @param autoCheck [in] 为 true 时先等待缓存完成。
     * @return 读取成功时返回 TERRA_OK。
     */
    virtual terra_status_t getSpectraInfoFromFrameBuffer(std::vector<SpectrumFrameInfo> &frames, bool autoCheck) = 0;

    /**
     * @brief 获取 ZYNQ 固件版本。
     *
     * @param version [out] 固件版本文本，例如 PS1.0.0-PL1.0.0。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t getZynqFirmwareVersion(std::string &version)
    {
        version.clear();
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief 设置设备保存的网口 IP 地址。
     *
     * @param ip [in] IPv4 地址文本。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t setNetDeviceIp(const std::string &ip)
    {
        (void)ip;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief 获取设备保存的网口 IP 地址。
     *
     * @param ip [out] IPv4 地址文本。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t getNetDeviceIp(std::string &ip)
    {
        ip.clear();
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief 设置设备保存的网口端口。
     *
     * @param port [in] 端口号。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t setNetDevicePort(int port)
    {
        (void)port;
        return TERRA_ERR_NOT_SUPPORTED;
    }

    /**
     * @brief 获取设备保存的网口端口。
     *
     * @param port [out] 端口号。
     * @return TERRA_OK 表示成功；不支持时返回 TERRA_ERR_NOT_SUPPORTED。
     */
    virtual terra_status_t getNetDevicePort(int &port)
    {
        (void)port;
        return TERRA_ERR_NOT_SUPPORTED;
    }
};

} // namespace driver
} // namespace terra
