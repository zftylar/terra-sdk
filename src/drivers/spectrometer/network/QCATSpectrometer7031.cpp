#include "QCATSpectrometer7031.h"
#include <algorithm>

namespace terra
{
namespace driver
{
QCATSpectrometer7031::QCATSpectrometer7031(const std::shared_ptr<core::ModelProfile> &profile,
                                         const std::shared_ptr<transport::ITcpTransport> &transport, const std::string &ccdModel)
    : QCATSpectrometer1402(profile, transport, ccdModel)
{
}

terra_status_t QCATSpectrometer7031::decodeFrame(const uint8_t *raw, size_t length, std::vector<double> &spectrum) const
{
    const terra_status_t status = QCATSpectrometer1402::decodeFrame(raw, length, spectrum);
    if (status == TERRA_OK)
    {
        // 7031 的 18 位双像素组和 16 位四像素组均与基础 QCAT 排列互为整体反转。
        std::reverse(spectrum.begin(), spectrum.end());
    }
    return status;
}
}
}
