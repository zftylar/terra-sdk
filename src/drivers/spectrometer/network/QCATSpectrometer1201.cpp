#include "QCATSpectrometer1201.h"
#include <algorithm>

namespace terra
{
namespace driver
{
QCATSpectrometer1201::QCATSpectrometer1201(const std::shared_ptr<core::ModelProfile> &profile,
                                         const std::shared_ptr<transport::ITcpTransport> &transport, const std::string &ccdModel)
    : QCATSpectrometer1402(profile, transport, ccdModel)
{
}

terra_status_t QCATSpectrometer1201::decodeFrame(const uint8_t *raw, size_t length, std::vector<double> &spectrum) const
{
    // 1201 原有 QCAT 解码已在基础实现中验证，独立设备类保持相同的数据处理。
    return QCATSpectrometer1402::decodeFrame(raw, length, spectrum);
}
}
}
