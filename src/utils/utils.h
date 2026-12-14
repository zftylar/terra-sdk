#pragma once
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace Terra
{
using namespace std;
typedef unsigned char uchar;

//线程睡眠
void msleep(int msecs);

/*************类型转换函数*****************/
string doubleToString(double d);

double stringToDouble(string str);

string floatToString(float d);

float stringToFloat(string str);

string intToString(int d);

int stringToInt(string str);

int doubleToInt(double d);

uint32_t intToUint32Safe(int value);

uchar *intToChar(int m);

std::string bytesToHex(const std::vector<uint8_t> &data);

std::string bytesToHexStr(const uint8_t *data, size_t length);

std::vector<uint8_t> doubleToByteVector(double value);

std::vector<uint8_t> intToByteVector(uint32_t value);

std::vector<uint8_t> stringToBytes(const std::string &s);

uint32_t vectorToInt(const std::vector<uint8_t> &data);

template <typename T> std::string vectorToCsv(const std::vector<T> &vec)
{
    if (vec.empty())
    {
        return "";
    }
    std::ostringstream oss;
    oss << vec[0];
    for (size_t i = 1; i < vec.size(); ++i)
    {
        oss << "," << vec[i];
    }
    return oss.str();
}

/****************字符串处理函数***********************/
bool mContains(string desc, string sub);

string mReplace(string strSrc, const string &oldStr, const string &newStr, int count);

vector<string> mSplit(const string &str, const string &delim);

/****************工程提取函数***********************/
bool checkSupportedBoarderControl(string firmwareVersion);

double getWavelengthFromCoeffs(double n, const std::vector<double> &coeffs);

} // namespace Terra
