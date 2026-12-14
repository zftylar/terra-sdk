#pragma once
#include "../../../include/terra/terra_status.h"
#include "../../../include/terra/terra_types.h"
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace terra::driver
{
/**
 * 所有设备驱动的基础接口
 */
class IDevice
{
  public:
    virtual ~IDevice() = default;

    //打开设备
    virtual terra_status_t open() = 0;

    //关闭设备
    virtual terra_status_t close() = 0;

    //打开设备状态
    virtual bool isOpen() const = 0;

    //获取设备序列号
    virtual terra_status_t getSerialNumber(std::string &sn) = 0;

    //设置设备序列号
    virtual terra_status_t setSerialNumber(const std::string &sn) = 0;

    //获取设备固件版本号
    virtual terra_status_t getFirmwareVersion(std::string &ver) = 0;

    //设置设备固件版本号
    virtual terra_status_t setFirmwareVersion(const std::string &version) = 0;

    // 获取设备保存的激发波长文本；多个波长以英文逗号分隔。
    virtual terra_status_t getExcitedWaveLength(std::string &excitedWaveLength) = 0;

    // 设置设备保存的激发波长文本；多个波长以英文逗号分隔。
    virtual terra_status_t setExcitedWaveLength(const std::string &excitedWaveLength) = 0;

    /**
     * @brief 获取首个激发波长。
     *
     * 设备返回多个激发波长时，仅返回逗号前的第一个波长。
     *
     * @param excitedWaveLength [out] 激发波长，单位纳米。
     * @return TERRA_OK 表示成功。
     */
    terra_status_t getExcitedWaveLength(int &excitedWaveLength)
    {
        std::string wavelengths;
        const terra_status_t status = getExcitedWaveLength(wavelengths);
        if (status != TERRA_OK)
        {
            return status;
        }

        const std::size_t comma = wavelengths.find(',');
        const std::string firstValue = wavelengths.substr(0, comma);
        const std::size_t first = firstValue.find_first_not_of(" \t\r\n");
        const std::size_t last = firstValue.find_last_not_of(" \t\r\n");
        if (first == std::string::npos)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        const std::string wavelengthText = firstValue.substr(first, last - first + 1);

        errno = 0;
        char *end = nullptr;
        const long parsed = std::strtol(wavelengthText.c_str(), &end, 10);
        if (errno == ERANGE || end == wavelengthText.c_str() || *end != '\0' || parsed <= 0 || parsed > INT_MAX)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }

        excitedWaveLength = static_cast<int>(parsed);
        return TERRA_OK;
    }

    //获取FPGA版本
    virtual terra_status_t getFpgaVersion(std::string &ver) = 0;

    //设备类型()
    virtual terra_device_type_t deviceType() const = 0;

    //功能控制
    virtual terra_capability_t capabilities() const = 0;
};

} // namespace terra::driver
