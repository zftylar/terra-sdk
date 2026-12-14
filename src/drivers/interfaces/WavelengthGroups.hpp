#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include <sstream>
#include <locale>
#include <string>

namespace terra
{
namespace driver
{
/** @brief 三组四项波长校准系数的命令和参数校验。 */
struct WavelengthGroups
{
    /**
     * @brief 检查组号。
     * @param groupId 从零开始的组号。
     */
    static bool validGroup(int groupId)
    {
        return groupId >= 0 && groupId < 3;
    }

    /**
     * @brief 检查系数数量及有限数值。
     * @param coefficients 四个多项式系数。
     */
    static bool validValues(const std::vector<double> &coefficients)
    {
        if (coefficients.size() != 4)
        {
            return false;
        }
        for (double value : coefficients)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
        return true;
    }

    /**
     * @brief 严格解析 ASCII 系数，拒绝空数据、尾随垃圾和非有限数。
     * @param response 设备响应。
     * @param value 输出系数。
     */
    static bool parse(const std::vector<uint8_t> &response, double &value)
    {
        std::string text(response.begin(), response.end());
        const size_t zero = text.find('\0');
        if (zero != std::string::npos)
        {
            text.resize(zero);
        }
        std::istringstream stream(text);
        stream.imbue(std::locale::classic());
        if (!(stream >> value) || !std::isfinite(value))
        {
            return false;
        }
        stream >> std::ws;
        return stream.eof();
    }

    /**
     * @brief 生成组对应的四条读写命令。
     * @param groupId 组号 0、1、2。
     * @param write true 表示写入，false 表示读取。
     */
    static std::vector<std::vector<uint8_t>> commands(int groupId, bool write)
    {
        if (!validGroup(groupId))
        {
            return {};
        }
        const uint8_t starts[] = {0x01, 0x28, 0x2C};
        std::vector<std::vector<uint8_t>> result;
        for (int index = 0; index < 4; ++index)
        {
            result.push_back({static_cast<uint8_t>(write ? 0x06 : 0x05), static_cast<uint8_t>(starts[groupId] + index)});
        }
        return result;
    }
};
} // namespace driver
} // namespace terra
