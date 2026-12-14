#include "utils.h"
#include <chrono>
#include <iomanip>
#include <sstream>
#include <string.h>
#include <thread>
#include <time.h>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <sys/time.h>
#include <unistd.h>
#endif
#include "SleepTuner.h"

namespace Terra
{
using namespace std;

void msleep(int msecs)
{
#if defined(_WIN32)
    static terra::utils::SleepTuner tuner;
    tuner.sleepMs(msecs);
#else
    const struct timespec ts = {msecs / 1000, (msecs % 1000) * 1000000L};
    nanosleep(&ts, NULL);
#endif
}

string doubleToString(double d)
{
    ostringstream os;
    if (os << d)
    {
        return os.str();
    }
    return "";
}

double stringToDouble(string str)
{
    istringstream iss(str);
    double x;
    if (iss >> x)
    {
        return x;
    }
    return 0.0;
}

string floatToString(float d)
{
    ostringstream os;
    if (os << d)
    {
        return os.str();
    }
    return "";
}

float stringToFloat(string str)
{
    istringstream iss(str);
    float x;
    if (iss >> x)
    {
        return x;
    }
    return 0.0;
}

string intToString(int d)
{
    ostringstream os;
    if (os << d)
    {
        return os.str();
    }
    return "";
}

int stringToInt(string str)
{
    istringstream iss(str);
    int x;
    if (iss >> x)
    {
        return x;
    }
    return 0;
}

int doubleToInt(double d)
{
    d += 6755399441055744.0;
    return *(int *)&d;
}

uchar *intToChar(int m)
{
    uchar buf[4];
    memcpy(buf, &m, 4);
    static uchar result[4] = {0};
    for (int i = 0; i < 4; i++)
    {
        result[i] = 0;
    }

    for (int i = 3; i >= 0; i--)
    {
        result[3 - i] = buf[i];
    }
    return result;
}

std::string bytesToHex(const std::vector<uint8_t> &data)
{
    static const char hex_digits[] = "0123456789ABCDEF";
    std::string result;
    result.reserve(data.size() * 2);
    for (uint8_t b : data)
    {
        result.push_back(hex_digits[(b >> 4) & 0xF]);
        result.push_back(hex_digits[b & 0xF]);
    }
    return result;
}

std::string bytesToHexStr(const uint8_t *data, size_t length)
{
    std::stringstream ss;
    ss << std::hex << std::uppercase << std::setfill('0');
    for (size_t i = 0; i < length; ++i)
    {
        ss << std::setw(2) << static_cast<int>(data[i]);
        if (i < length - 1)
        {
            ss << " ";
        }
    }
    return ss.str();
}

// 按字节拷贝（ASCII/UTF-8 原始字节）："abc" -> {0x61,0x62,0x63}
std::vector<uint8_t> stringToBytes(const std::string &s)
{
    return std::vector<uint8_t>(s.begin(), s.end());
}

std::vector<uint8_t> doubleToByteVector(double value)
{
    std::ostringstream oss;
    oss << std::defaultfloat << std::setprecision(15);
    oss << value;
    std::string str = oss.str();

    if (str.length() > 16)
    {
        str = str.substr(0, 16);
    }

    std::vector<uint8_t> bytes;
    bytes.reserve(str.length());
    for (char c : str)
    {
        bytes.push_back(static_cast<uint8_t>(c));
    }

    return bytes;
}

std::vector<uint8_t> intToByteVector(uint32_t m)
{
    return {static_cast<uint8_t>((m >> 24) & 0xFF), static_cast<uint8_t>((m >> 16) & 0xFF), static_cast<uint8_t>((m >> 8) & 0xFF),
            static_cast<uint8_t>((m >> 0) & 0xFF)};
}

uint32_t vectorToInt(const std::vector<uint8_t> &data)
{
    if (data.empty() || data.size() > 4)
    {
        throw std::invalid_argument("vectorToInt: data length must be between 1 and 4 bytes.");
    }

    uint32_t result = 0;
    // 大端模式（Big-Endian）：data[0] 是最高有效位
    for (size_t i = 0; i < data.size(); ++i)
    {
        result = (result << 8) | static_cast<uint32_t>(data[i]);
    }

    return result;
}

uint32_t intToUint32Safe(int value)
{
    if (value < 0)
    {
        return UINT32_MAX;
    }
    return static_cast<uint32_t>(value);
}

bool mContains(string desc, string sub)
{
    string::size_type idx = desc.find(sub);
    return idx != string::npos;
}

string mReplace(string strSrc, const string &oldStr, const string &newStr, int count)
{
    static string strRet = "";
    strRet = "";
    strRet = strSrc;
    size_t pos = 0;
    int l_count = 0;
    if (-1 == count)
    {
        count = strRet.size();
    }
    while ((pos = strRet.find(oldStr, pos)) != string::npos)
    {
        strRet.replace(pos, oldStr.size(), newStr);
        if (++l_count >= count)
        {
            break;
        }
        pos += newStr.size();
    }
    return strRet;
}

vector<string> mSplit(const string &str, const string &delim)
{
    static vector<string> res;
    if ("" == str)
    {
        return res;
    }
    res.clear();

    char *strs = new char[str.length() + 1];
    strcpy(strs, str.c_str());

    char *d = new char[delim.length() + 1];
    strcpy(d, delim.c_str());

    char *p = strtok(strs, d);
    while (p)
    {
        string s = p;
        res.push_back(s);
        p = strtok(NULL, d);
    }
    delete[] strs;
    delete[] d;
    return res;
}

bool checkSupportedBoarderControl(string firmwareVersion)
{
    if (firmwareVersion.size() < 11 || mContains(firmwareVersion, "-") == false)
    {
        return false;
    }
    string buf = mReplace(firmwareVersion, ".", "", -1);
    vector<string> v = mSplit(buf, "-");
    if (v.size() != 2)
    {
        return false;
    }

    int mainBoard = stringToInt(v[0].c_str());
    int firmware = stringToInt(v[1].c_str());
    return mainBoard >= 240;
}

double getWavelengthFromCoeffs(double n, const std::vector<double> &coeffs)
{
    double sum = 0.0;
    double power = 1.0;

    for (size_t i = 0; i < coeffs.size(); ++i)
    {
        sum += coeffs[i] * power;
        power *= n;
    }
    return sum;
}
} // namespace Terra
