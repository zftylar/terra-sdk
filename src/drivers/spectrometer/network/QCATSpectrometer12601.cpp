#include "QCATSpectrometer12601.h"
#include <algorithm>

namespace terra
{
namespace driver
{
QCATSpectrometer12601::QCATSpectrometer12601(const std::shared_ptr<core::ModelProfile> &profile,
                                         const std::shared_ptr<transport::ITcpTransport> &transport, const std::string &ccdModel)
    : QCATSpectrometer1402(profile, transport, ccdModel)
{
}

terra_status_t QCATSpectrometer12601::decodeFrame(const uint8_t *r, size_t length, std::vector<double> &out) const
{
    if (!r || length < frameBytes())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    out.assign(decodingProfile().pixelCount, 0);
    if (decodingAdcBits() == 18)
    {
        for (int pixel = 0; pixel < decodingProfile().pixelCount; pixel += 2)
        {
            const size_t source = static_cast<size_t>(pixel) * 4;
            const double d1 = static_cast<double>(((r[source + 2] & 0x03) << 16) | (r[source + 1] << 8) | r[source]);
            const double d2 = static_cast<double>(((r[source + 6] & 0x03) << 16) | (r[source + 5] << 8) | r[source + 4]);
            if (decodingInverted())
            {
                out[static_cast<size_t>(pixel)] = d2;
                out[static_cast<size_t>(pixel + 1)] = d1;
            }
            else
            {
                const size_t target = static_cast<size_t>(decodingProfile().pixelCount - pixel - 2);
                out[target] = d1;
                out[target + 1] = d2;
            }
        }
        return TERRA_OK;
    }

    for (int pixel = 0; pixel < decodingProfile().pixelCount; pixel += 4)
    {
        const size_t source = static_cast<size_t>(pixel) * 2;
        const double d1 = static_cast<double>(((r[source + 1] & 0xFF) << 8) | r[source]);
        const double d2 = static_cast<double>(((r[source + 3] & 0xFF) << 8) | r[source + 2]);
        const double d3 = static_cast<double>(((r[source + 5] & 0xFF) << 8) | r[source + 4]);
        const double d4 = static_cast<double>(((r[source + 7] & 0xFF) << 8) | r[source + 6]);
        if (decodingInverted())
        {
            out[static_cast<size_t>(pixel)] = d4;
            out[static_cast<size_t>(pixel + 1)] = d3;
            out[static_cast<size_t>(pixel + 2)] = d2;
            out[static_cast<size_t>(pixel + 3)] = d1;
        }
        else
        {
            const size_t target = static_cast<size_t>(decodingProfile().pixelCount - pixel - 4);
            out[target] = d1;
            out[target + 1] = d2;
            out[target + 2] = d3;
            out[target + 3] = d4;
        }
    }
    return TERRA_OK;
}

}
}
