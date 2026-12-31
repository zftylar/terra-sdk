#pragma once

#include "../../core/ModelProfile.h"
#include "../../transports/network/ITcpTransport.hpp"
#include "../../../include/terra/terra_types.h"
#include <memory>

namespace terra
{
namespace driver
{
/** QCAT驱动创建前的TCP连接和型号探测工厂。 */
class QcatSpectrometerFactory
{
  public:
    /**
     * 建立TCP连接并查询设备身份，成功后连接交给调用方持有。
     * @param parameter 远端地址、端口及可选本机地址。
     * @param transport 输出已打开的TCP连接，失败时清空。
     * @param profile 输出QCAT配置，失败时清空。
     * @param factoryMode 工厂模式允许参数未配置设备连接，参数有效时可采集光谱。
     * @return 连接或协议状态码。
     */
    static terra_status_t prepare(const terra_net_param_t &parameter, std::shared_ptr<transport::ITcpTransport> &transport,
                                  core::ModelProfile &profile, bool factoryMode = false);

    /**
     * 使用指定传输查询身份，便于驱动工厂复用和模拟测试。
     * @param transport 由调用方提供的专用TCP传输；失败时关闭。
     * @param profile 输出QCAT配置，失败时清空。
     * @param factoryMode 工厂模式允许参数未配置设备连接，参数有效时可采集光谱。
     * @return 连接或协议状态码。
     */
    static terra_status_t probe(const std::shared_ptr<transport::ITcpTransport> &transport, core::ModelProfile &profile, bool factoryMode = false);
};
}
}
