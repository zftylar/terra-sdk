#pragma once
#include "../../../include/terra/terra_types.h"
#include "../interfaces/IDevice.hpp"
#include "../../core/ModelProfile.h"
#include "../../transports/network/ITcpTransport.hpp"
#include <memory>
namespace terra
{
namespace driver
{
// 根据连接参数和CCD型号创建QCAM UDP或QCAT TCP驱动。
class NetSpectrometerFactory
{
  public:
    /**
     * 按本机IP是否为空选择TCP或UDP并创建驱动。
     * @param parameter local_ip为空连接QCAT TCP，否则连接QCAM UDP。
     * @param device 输出设备，失败时清空。
     * @param factoryMode 工厂模式允许参数未配置设备连接，参数有效时可采集光谱。
     * @return 连接和型号探测状态。
     */
    static terra_status_t create(const terra_net_param_t &parameter, std::shared_ptr<IDevice> &device, bool factoryMode = false);

    /**
     * 为QCAT具体驱动准备TCP连接和型号配置，不注册设备句柄。
     * @param parameter 远端地址、端口及可选本机地址。
     * @param transport 输出已打开的TCP连接，失败时清空。
     * @param profile 输出匹配的型号配置，失败时清空。
     * @return 连接及身份探测状态码。
     */
    static terra_status_t prepareTcp(const terra_net_param_t &parameter, std::shared_ptr<transport::ITcpTransport> &transport,
                                     core::ModelProfile &profile);

    /**
     * 建立QCAT TCP连接并创建1402驱动。
     * @param parameter TCP连接参数。
     * @param device 输出设备对象，失败时清空。
     * @param factoryMode 工厂模式允许参数未配置设备连接，参数有效时可采集光谱。
     * @return 工厂创建状态。
     */
    static terra_status_t createTcp(const terra_net_param_t &parameter, std::shared_ptr<IDevice> &device, bool factoryMode = false);
};
} // namespace driver
} // namespace terra
