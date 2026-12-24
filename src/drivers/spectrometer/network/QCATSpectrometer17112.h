#pragma once

#include "QCATSpectrometer1402.h"

namespace terra
{
namespace driver
{
// QCAT-17112 设备：复用 QCAT TCP 协议，使用 17112 探测器的数据排列。
class QCATSpectrometer17112 : public QCATSpectrometer1402
{
  public:
    /**
     * @brief
     * 使用型号配置和专用 TCP 连接创建 17112 设备。
     * @param profile 型号配置。
     * @param transport 专用 TCP 连接。
     * @param ccdModel CCD 型号字符串。
     */
    QCATSpectrometer17112(const std::shared_ptr<core::ModelProfile> &profile,
                        const std::shared_ptr<transport::ITcpTransport> &transport, const std::string &ccdModel);

  protected:
    /**
     * @brief
     * 按 QCAM-17112 的位深、像素排列和反转规则解码光谱。
     * @param raw 原始帧数据。
     * @param length 原始帧字节数。
     * @param spectrum 输出光谱。
     * @return 解码状态。
     */
    terra_status_t decodeFrame(const uint8_t *raw, size_t length, std::vector<double> &spectrum) const override;
};
}
}
