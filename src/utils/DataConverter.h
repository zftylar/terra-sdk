#ifndef DATA_CONVERTER_H
#define DATA_CONVERTER_H

#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

/*
 * 数据转换和字符串处理工具
 * 支持：数值↔字符串转换、字节处理、字符串操作等
 * Cross-platform: Windows & Linux
 *
 * #include "DataConverter.h"

using namespace terra::utils;

int main() {
    // 数值转字符串
    std::string num = DataConverter::intToString(42);

    // 字符串转数值
    double val = DataConverter::stringToDouble("3.14159");

    // 字符串处理
    std::vector<std::string> parts = DataConverter::split("A,B,C", ",");
    std::string clean = DataConverter::trim("  hello  ");

    // 字节处理
    std::vector<uint8_t> data = {0xAA, 0xBB, 0xCC};
    std::string hex = DataConverter::bytesToHex(data);  // "AABBCC"

    // CSV转换
    std::vector<double> values = {1.1, 2.2, 3.3};
    std::string csv = DataConverter::vectorToCsv(values, 2);  // "1.10,2.20,3.30"

    return 0;
}
 */

namespace terra
{
namespace utils
{
class DataConverter
{
  public:
    // ============== 数值转字符串 ==============

    /**
     * double 转字符串
     */
    static std::string doubleToString(double d);

    /**
     * float 转字符串
     */
    static std::string floatToString(float f);

    /**
     * int 转字符串
     */
    static std::string intToString(int i);

    // ============== 字符串转数值 ==============

    /**
     * 字符串转 double
     * @param str 输入字符串
     * @return 转换结果，失败返回0.0
     */
    static double stringToDouble(const std::string &str);

    /**
     * 字符串转 float
     * @param str 输入字符串
     * @return 转换结果，失败返回0.0f
     */
    static float stringToFloat(const std::string &str);

    /**
     * 字符串转 int
     * @param str 输入字符串
     * @return 转换结果，失败返回0
     */
    static int stringToInt(const std::string &str);

    /**
     * 字符串转 double（C风格）
     * @param str 输入字符串
     * @return 转换结果，失败返回0
     */
    static double parseDouble(const char *str);

    /**
     * 字符串转 int（C风格）
     * @param str 输入字符串
     * @return 转换结果，失败返回0
     */
    static int parseInt(const char *str);

    // ============== 特殊转换 ==============

    /**
     * double 转 int（特殊方法）
     * @param d double值
     * @return 转换后的int值
     */
    static int doubleToInt(double d);

    /**
     * int 转字节数组（大端序）
     * @param value 整数值
     * @return 4字节数组
     */
    static std::vector<uint8_t> intToBytes(int value);

    // ============== 字节处理 ==============

    /**
     * 字节数组转十六进制字符串（无空格）
     * @param data 字节数据
     * @return 十六进制字符串，如"1234ABCD"
     */
    static std::string bytesToHex(const std::vector<uint8_t> &data);

    /**
     * 字节数组转十六进制字符串（有空格）
     * @param data 字节指针
     * @param length 数据长度
     * @return 十六进制字符串，如"12 34 AB CD"
     */
    static std::string bytesToHexStr(const uint8_t *data, size_t length);

    /**
     * 字符串转字节数组（ASCII/UTF-8）
     * @param s 输入字符串
     * @return 字节数组
     */
    static std::vector<uint8_t> stringToBytes(const std::string &s);

    /**
     * double 转字节数组
     * @param value double值
     * @return 字节数组（限制为16字节）
     */
    static std::vector<uint8_t> doubleToByteVector(double value);

    /**
     * 向量转CSV格式字符串
     * @tparam T 数据类型
     * @param vec 输入向量
     * @param precision 浮点数精度（-1表示不设置）
     * @return CSV格式字符串，如"1,2,3"
     */
    template <typename T> static std::string vectorToCsv(const std::vector<T> &vec, int precision = -1)
    {
        if (vec.empty())
        {
            return "";
        }
        std::ostringstream oss;

        if (precision >= 0)
        {
            oss << std::fixed << std::setprecision(precision);
        }

        oss << vec[0];
        for (size_t i = 1; i < vec.size(); ++i)
        {
            oss << "," << vec[i];
        }
        return oss.str();
    }

    // ============== 字符串处理 ==============

    /**
     * 检查字符串是否包含子字符串
     * @param str 源字符串
     * @param substr 子字符串
     * @return 是否包含
     */
    static bool contains(const std::string &str, const std::string &substr);

    /**
     * 字符串替换（限制次数）
     * @param src 源字符串
     * @param oldStr 旧字符串
     * @param newStr 新字符串
     * @param count 最多替换次数（-1表示全部替换）
     * @return 替换后的字符串
     */
    static std::string replace(std::string src, const std::string &oldStr, const std::string &newStr, int count = -1);

    /**
     * 字符串分割
     * @param str 源字符串
     * @param delim 分隔符
     * @return 分割结果向量
     */
    static std::vector<std::string> split(const std::string &str, const std::string &delim);

    /**
     * 去除字符串前后空白
     * @param str 源字符串
     * @return 去除空白后的字符串
     */
    static std::string trim(std::string str);
};

} // namespace utils
} // namespace terra

#endif // DATA_CONVERTER_H
