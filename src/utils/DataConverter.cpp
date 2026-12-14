#include "DataConverter.h"
#include <algorithm>
#include <climits>
#include <cstring>

#if defined(_WIN32)
#include <windows.h>
#else
#include <sys/time.h>
#include <unistd.h>
#endif

namespace terra
{
namespace utils
{
// ============== 数值转字符串 ==============

std::string DataConverter::doubleToString(double d)
{
    std::ostringstream oss;
    oss << d;
    return oss.str();
}

std::string DataConverter::floatToString(float f)
{
    std::ostringstream oss;
    oss << f;
    return oss.str();
}

std::string DataConverter::intToString(int i)
{
    std::ostringstream oss;
    oss << i;
    return oss.str();
}

double DataConverter::parseDouble(const char *str)
{
    if (!str)
    {
        return 0.0;
    }
    return std::atof(str);
}

int DataConverter::parseInt(const char *str)
{
    if (!str)
    {
        return 0;
    }
    return std::atoi(str);
}

// ============== 字符串转数值 ==============

double DataConverter::stringToDouble(const std::string &str)
{
    try
    {
        return std::stod(str);
    }
    catch (...)
    {
        return 0.0;
    }
}

float DataConverter::stringToFloat(const std::string &str)
{
    try
    {
        return std::stof(str);
    }
    catch (...)
    {
        return 0.0f;
    }
}

int DataConverter::stringToInt(const std::string &str)
{
    try
    {
        return std::stoi(str);
    }
    catch (...)
    {
        return 0;
    }
}

double parseDouble(const char *str)
{
    return str ? std::atof(str) : 0.0;
}

int parseInt(const char *str)
{
    return str ? std::atoi(str) : 0;
}
// ============== 特殊转换 ==============

int DataConverter::doubleToInt(double d)
{
    // 注意：这是一个特殊的浮点转整数方法，保留原逻辑
    // 现代C++建议使用 static_cast<int>(d)
    d += 6755399441055744.0;
    return *(int *)&d;
}

std::vector<uint8_t> DataConverter::intToBytes(int value)
{
    std::vector<uint8_t> result(4);
    result[0] = (value >> 24) & 0xFF; // 大端序
    result[1] = (value >> 16) & 0xFF;
    result[2] = (value >> 8) & 0xFF;
    result[3] = value & 0xFF;
    return result;
}

// ============== 字节处理 ==============

std::string DataConverter::bytesToHex(const std::vector<uint8_t> &data)
{
    static const char HEX_DIGITS[] = "0123456789ABCDEF";
    std::string result;
    result.reserve(data.size() * 2);

    for (uint8_t byte : data)
    {
        result.push_back(HEX_DIGITS[(byte >> 4) & 0xF]);
        result.push_back(HEX_DIGITS[byte & 0xF]);
    }
    return result;
}

std::string DataConverter::bytesToHexStr(const uint8_t *data, size_t length)
{
    if (!data || length == 0)
    {
        return "";
    }

    std::ostringstream oss;
    oss << std::hex << std::uppercase << std::setfill('0');

    for (size_t i = 0; i < length; ++i)
    {
        oss << std::setw(2) << static_cast<int>(data[i]);
        if (i < length - 1)
        {
            oss << " ";
        }
    }
    return oss.str();
}

std::vector<uint8_t> DataConverter::stringToBytes(const std::string &s)
{
    return std::vector<uint8_t>(s.begin(), s.end());
}

std::vector<uint8_t> DataConverter::doubleToByteVector(double value)
{
    std::ostringstream oss;
    oss << std::defaultfloat << std::setprecision(15) << value;
    std::string str = oss.str();

    // 限制长度
    if (str.length() > 16)
    {
        str.resize(16);
    }

    return stringToBytes(str);
}

// ============== 字符串处理 ==============

bool DataConverter::contains(const std::string &str, const std::string &substr)
{
    return str.find(substr) != std::string::npos;
}

std::string DataConverter::replace(std::string src, const std::string &oldStr, const std::string &newStr, int count)
{
    if (oldStr.empty())
    {
        return src;
    }

    size_t pos = 0;
    int replaced = 0;

    // count == -1 表示全部替换
    int limit = (count < 0) ? INT_MAX : count;

    while (replaced < limit && (pos = src.find(oldStr, pos)) != std::string::npos)
    {
        src.replace(pos, oldStr.length(), newStr);
        pos += newStr.length();
        replaced++;
    }

    return src;
}

std::vector<std::string> DataConverter::split(const std::string &str, const std::string &delim)
{
    std::vector<std::string> result;

    if (str.empty() || delim.empty())
    {
        if (!str.empty())
        {
            result.push_back(str);
        }
        return result;
    }

    size_t start = 0;
    size_t end = str.find(delim);

    while (end != std::string::npos)
    {
        result.push_back(str.substr(start, end - start));
        start = end + delim.length();
        end = str.find(delim, start);
    }

    // 添加最后一个部分
    result.push_back(str.substr(start));

    return result;
}

std::string DataConverter::trim(std::string str)
{
    // 去除前导空白
    auto start = str.begin();
    while (start != str.end() && std::isspace(*start))
    {
        start++;
    }

    // 去除尾部空白
    auto end = str.end();
    do
    {
        end--;
    } while (std::distance(start, end) > 0 && std::isspace(*end));

    return std::string(start, end + 1);
}

} // namespace utils
} // namespace terra