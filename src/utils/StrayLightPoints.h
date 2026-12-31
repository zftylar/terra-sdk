#pragma once
#include "../../include/terra/terra_status.h"
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
namespace terra
{
namespace utils
{
// 解码最多四个一起始、四位 ASCII 点位，0000 或全零字节槽位表示未设置。
inline terra_status_t decodeStrayLightPoints(const std::string &text, std::vector<int> &points)
{
    points.clear();
    if (text.size() > 16)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    for (size_t offset = 0; offset < text.size(); offset += 4)
    {
        const std::string item = text.substr(offset, 4);
        bool padding = true;
        int point = 0;
        for (unsigned char value : item)
        {
            padding = padding && (value == 0 || value == ' ');
        }
        if (padding)
        {
            continue;
        }
        if (item.size() != 4 || item.find_first_not_of("0123456789") != std::string::npos)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        for (char value : item)
        {
            point = point * 10 + value - '0';
        }
        if (point > 0)
        {
            points.push_back(point);
        }
    }
    return TERRA_OK;
}

// 编码固定16字节数据，点位范围1至9999，空列表清除设备点位。
inline terra_status_t encodeStrayLightPoints(const std::vector<int> &points, std::string &text)
{
    if (points.size() > 4)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::ostringstream stream;
    for (int point : points)
    {
        if (point < 1 || point > 9999)
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        stream << std::setw(4) << std::setfill('0') << point;
    }
    text = stream.str();
    text.append(16 - text.size(), '0');
    return TERRA_OK;
}
}
}
