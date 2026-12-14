#include "AlgorithmHelper.h"
#include "DataConverter.h"

#include <cmath>
#include <cerrno>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace terra
{
namespace utils
{
bool AlgorithmHelper::checkSupportedBoarderControl(const std::string &firmwareVersion)
{
    // 验证基本格式
    if (firmwareVersion.length() < 11 || !DataConverter::contains(firmwareVersion, "-"))
    {
        return false;
    }

    // 移除所有点号
    std::string buf = DataConverter::replace(firmwareVersion, ".", "");

    // 按'-'分割
    std::vector<std::string> parts = DataConverter::split(buf, "-");
    if (parts.size() != 2)
    {
        return false;
    }

    // 提取主板版本
    int mainBoard = DataConverter::stringToInt(parts[0]);

    return mainBoard >= 240;
}

double AlgorithmHelper::getWavelengthFromCoeffs(double n, const std::vector<double> &coeffs)
{
    if (coeffs.empty())
    {
        return 0.0;
    }

    double sum = 0.0;
    double power = 1.0;

    for (double coeff : coeffs)
    {
        sum += coeff * power;
        power *= n;
    }

    return sum;
}

terra_status_t AlgorithmHelper::formatCoefficientPayload(double value, size_t maxPayloadBytes, std::string &payload)
{
    if (!std::isfinite(value) || maxPayloadBytes == 0)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision((std::numeric_limits<double>::max_digits10)) << value;
    payload = stream.str();
    if (payload.size() <= maxPayloadBytes)
    {
        return TERRA_OK;
    }

    const size_t decimalPosition = payload.find('.');
    size_t mantissaEnd = payload.find_first_of("eE");
    if (mantissaEnd == std::string::npos)
    {
        mantissaEnd = payload.size();
    }
    if (decimalPosition == std::string::npos || decimalPosition >= mantissaEnd)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    while (payload.size() > maxPayloadBytes && mantissaEnd > decimalPosition + 1)
    {
        payload.erase(mantissaEnd - 1, 1);
        --mantissaEnd;
    }

    return payload.size() <= maxPayloadBytes ? TERRA_OK : TERRA_ERR_INVALID_PARAM;
}

bool AlgorithmHelper::parseCcdFrequency(const std::string &frequencyText, double &integrationRatio)
{
    if (frequencyText.size() < 2 || frequencyText.back() != 'K')
    {
        return false;
    }

    const std::string number = frequencyText.substr(0, frequencyText.size() - 1);
    char *end = nullptr;
    errno = 0;
    const double parsed = std::strtod(number.c_str(), &end);
    if (end == number.c_str() || *end != '\0' || errno == ERANGE || !std::isfinite(parsed) || parsed <= 0.0)
    {
        return false;
    }

    integrationRatio = parsed;
    return true;
}

bool AlgorithmHelper::parseBufferedFrameTail(const uint8_t *rawFrame, size_t frameBytes, uint32_t &integrationTicks,
                                             uint32_t &frameIndex)
{
    const size_t frameTailBytes = 24;
    if (rawFrame == nullptr || frameBytes < frameTailBytes)
    {
        return false;
    }

    const uint8_t *rawTail = rawFrame + frameBytes - frameTailBytes;
    uint8_t frameTail[frameTailBytes] = {};
    for (size_t pair = 0; pair < 3; ++pair)
    {
        for (size_t word = 0; word < 2; ++word)
        {
            const size_t sourceWord = pair * 2 + (1 - word);
            const size_t targetWord = pair * 2 + word;
            for (size_t byte = 0; byte < 4; ++byte)
            {
                frameTail[targetWord * 4 + byte] = rawTail[sourceWord * 4 + (3 - byte)];
            }
        }
    }

    static const uint8_t header[] = {'L', 'Q', 'O', 'P', 'T', 'I', 'C', 'S', '2', '0'};
    static const uint8_t footer[] = {'2', '6', 'Q', 'C', 'A', 'M'};
    for (size_t index = 0; index < sizeof(header); ++index)
    {
        if (frameTail[index] != header[index])
        {
            return false;
        }
    }
    for (size_t index = 0; index < sizeof(footer); ++index)
    {
        if (frameTail[18 + index] != footer[index])
        {
            return false;
        }
    }

    integrationTicks = (static_cast<uint32_t>(frameTail[10]) << 24)
                       | (static_cast<uint32_t>(frameTail[11]) << 16)
                       | (static_cast<uint32_t>(frameTail[12]) << 8)
                       | static_cast<uint32_t>(frameTail[13]);
    frameIndex = (static_cast<uint32_t>(frameTail[14]) << 24) | (static_cast<uint32_t>(frameTail[15]) << 16)
               | (static_cast<uint32_t>(frameTail[16]) << 8) | static_cast<uint32_t>(frameTail[17]);
    return true;
}

} // namespace utils
} // namespace terra
