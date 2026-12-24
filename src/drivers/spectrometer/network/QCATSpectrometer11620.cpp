#include "QCATSpectrometer11620.h"
#include <algorithm>

namespace terra
{
namespace driver
{
QCATSpectrometer11620::QCATSpectrometer11620(const std::shared_ptr<core::ModelProfile> &profile,
                                         const std::shared_ptr<transport::ITcpTransport> &transport, const std::string &ccdModel)
    : QCATSpectrometer1402(profile, transport, ccdModel)
{
}

bool QCATSpectrometer11620::usesShortPixels() const
{
    const std::string &serial = decodingProfile().serialNumber;
    const std::string code = serial.size() >= 10 ? serial.substr(4, 6) : std::string();
    return code.size() == 6 && code.find_first_not_of("0123456789") == std::string::npos && code > "360600";
}

size_t QCATSpectrometer11620::frameBytes() const
{
    return static_cast<size_t>(decodingProfile().pixelCount) * (usesShortPixels() ? 2 : 4) + 24;
}

terra_status_t QCATSpectrometer11620::decodeFrame(const uint8_t *r, size_t length, std::vector<double> &out) const
{
    if (!r || length < frameBytes())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    out.assign(decodingProfile().pixelCount, 0);
    size_t t = 0;
    if (usesShortPixels())
    {
        for (size_t j = 0; j + 7 < length - 24 && t + 3 < out.size(); j += 8)
        {
            const int d1 = r[j] | (r[j + 1] << 8), d2 = r[j + 2] | (r[j + 3] << 8), d3 = r[j + 4] | (r[j + 5] << 8), d4 = r[j + 6] | (r[j + 7] << 8);
            out[t++] = d4;
            out[t++] = d3;
            out[t++] = d2;
            out[t++] = d1;
        }
    }
    else
    {
        for (size_t j = 0; j + 7 < length - 24 && t + 1 < out.size(); j += 8)
        {
            const int a = ((r[j + 2] & 15) << 16) | (r[j + 1] << 8) | r[j];
            const int c = ((r[j + 6] & 15) << 16) | (r[j + 5] << 8) | r[j + 4];
            out[t++] = c;
            out[t++] = a;
        }
    }
    if (decodingInverted())
    {
        std::reverse(out.begin(), out.end());
    }
    return TERRA_OK;
}

}
}
