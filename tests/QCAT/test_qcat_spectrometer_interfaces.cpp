/**
 * @file test_qcat_spectrometer_interfaces.cpp
 * @brief 验证 QCAT TCP 光谱仪、缓存采集和定标接口。
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "drivers/interfaces/IBufferedSpectrometer.hpp"
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
using Spectrometer = terra::driver::ISpectrometer;
constexpr char kDefaultIp[] = "192.168.1.10";
constexpr int kDefaultPort = 5001;
constexpr size_t kUniversalBytes = 512;

/** 运行 QCAT 实机接口测试并汇总结果。 */
class QcatInterfaceTest
{
  public:
    /** 关闭本次测试打开的设备并释放 SDK。 */
    ~QcatInterfaceTest()
    {
        if (handle_ != TERRA_INVALID_HANDLE)
        {
            terra_close_device(handle_);
        }
        terra_shutdown();
    }

    /** 建立 TCP 连接并获取光谱仪接口。 */
    bool connect(const terra_net_param_t &parameter)
    {
        record("terra_connect_tcp_device", terra_connect_tcp_device(&parameter, &handle_));
        const auto device = terra::facade::HandleRegistry::instance().get(handle_);
        spectrometer_ = device ? dynamic_cast<Spectrometer *>(device->driver()) : nullptr;
        buffered_ = device ? dynamic_cast<terra::driver::IBufferedSpectrometer *>(device->driver()) : nullptr;
        return spectrometer_ && buffered_;
    }

    /** 依次测试状态、配置和采集接口。 */
    int run(bool writeBack, bool universal)
    {
        record("isOpen", spectrometer_->isOpen() ? TERRA_OK : TERRA_ERR_DEVICE_CLOSED);
        record("deviceType", spectrometer_->deviceType() == TERRA_DEV_SPECTROMETER_NET ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
        record("capabilities", spectrometer_->capabilities() != TERRA_CAP_NONE ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
        testSettings(writeBack);
        testUniversal(universal);
        testAcquisition();
        if (record("terra_close_device", terra_close_device(handle_)))
        {
            handle_ = TERRA_INVALID_HANDLE;
        }
        std::cout << "PASS=" << passed_ << " SKIP=" << skipped_ << " FAIL=" << failures_ << '\n';
        return failures_ == 0 ? 0 : 1;
    }

  private:
    /** 输出接口状态。不支持的接口记为跳过，其余错误记为失败。 */
    bool record(const std::string &name, terra_status_t status)
    {
        if (status == TERRA_OK)
        {
            ++passed_;
            std::cout << "PASS ";
        }
        else if (status == TERRA_ERR_NOT_SUPPORTED)
        {
            ++skipped_;
            std::cout << "SKIP ";
        }
        else
        {
            ++failures_;
            std::cout << "FAIL ";
        }
        std::cout << name << " status=" << status << '\n';
        return status == TERRA_OK;
    }

    /** 验证只读接口。 */
    template <typename T, typename Getter>
    void read(const char *name, Getter getter)
    {
        T value{};
        record(name, (spectrometer_->*getter)(value));
    }

    /** 读取原值，按需写回原值并校验，避免改动持久化配置。 */
    template <typename T, typename Getter, typename Setter, typename Device = Spectrometer>
    void readWrite(const char *getName, Getter getter, const char *setName, Setter setter, bool writeBack, Device *device = nullptr)
    {
        if (!device)
        {
            device = dynamic_cast<Device *>(spectrometer_);
        }
        T value{};
        const bool readOk = record(getName, (device->*getter)(value));
        if (!readOk || !writeBack)
        {
            skip(setName, writeBack ? "original value unavailable" : "requires --write-back");
            return;
        }
        if (record(setName, (device->*setter)(value)))
        {
            T readback{};
            if (record(std::string(getName) + " readback", (device->*getter)(readback)))
            {
                record(std::string(setName) + " verify", equivalent(value, readback) ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            }
        }
    }

    /** 记录因运行选项或前置条件而未执行的接口。 */
    void skip(const char *name, const char *reason)
    {
        ++skipped_;
        std::cout << "SKIP " << name << " (" << reason << ")\n";
    }

    /** 校验离散配置的回读值。 */
    template <typename T>
    bool equivalent(const T &expected, const T &actual) const
    {
        return expected == actual;
    }

    /** 允许十进制线上编码造成的微小舍入误差。 */
    bool equivalent(double expected, double actual) const
    {
        return std::abs(expected - actual) <= 1e-10 * std::abs(expected) + 1e-14;
    }

    /** 逐个校验定标系数。 */
    bool equivalent(const std::vector<double> &expected, const std::vector<double> &actual) const
    {
        if (expected.size() != actual.size())
        {
            return false;
        }
        for (size_t index = 0; index < expected.size(); ++index)
        {
            if (!equivalent(expected[index], actual[index]))
            {
                return false;
            }
        }
        return true;
    }

    /** 验证设备信息、参数和定标接口。 */
    void testSettings(bool writeBack)
    {
        read<std::string>("getFpgaVersion", &Spectrometer::getFpgaVersion);
        std::string zynqVersion;
        record("getZynqFirmwareVersion", buffered_->getZynqFirmwareVersion(zynqVersion));
        read<double>("getIntegrationRatio", &Spectrometer::getIntegrationRatio);
        read<double>("getMinReadDataTime", &Spectrometer::getMinReadDataTime);
        read<double>("getMaxIntensity", &Spectrometer::getMaxIntensity);
        read<int>("getPixelCount", &Spectrometer::getPixelCount);
        read<std::vector<double>>("getWavelengths", &Spectrometer::getWavelengths);
        read<std::vector<double>>("getWavenumbers", &Spectrometer::getWavenumbers);
        read<std::vector<uint8_t>>("getCcdTecState", &Spectrometer::getCcdTecState);
        read<float>("getCcdTecTemperature", &Spectrometer::getCcdTecTemperature);
        read<bool>("isSpectrumReady", &Spectrometer::isSpectrumReady);
        readWrite<std::string>("getSerialNumber", &Spectrometer::getSerialNumber,
            "setSerialNumber", &Spectrometer::setSerialNumber, writeBack);
        readWrite<std::string>("getFirmwareVersion", &Spectrometer::getFirmwareVersion,
            "setFirmwareVersion", &Spectrometer::setFirmwareVersion, writeBack);
        readWrite<int>("getRamanShiftGap", &Spectrometer::getRamanShiftGap,
            "setRamanShiftGap", &Spectrometer::setRamanShiftGap, writeBack);
        using Buffered = terra::driver::IBufferedSpectrometer;
        readWrite<std::string>("getNetDeviceIp", &Buffered::getNetDeviceIp,
            "setNetDeviceIp", &Buffered::setNetDeviceIp, writeBack, buffered_);
        readWrite<int>("getNetDevicePort", &Buffered::getNetDevicePort,
            "setNetDevicePort", &Buffered::setNetDevicePort, writeBack, buffered_);
        using ExcitedWavelengthGetter = terra_status_t (Spectrometer::*)(std::string &);
        readWrite<std::string>("getExcitedWaveLength", static_cast<ExcitedWavelengthGetter>(&Spectrometer::getExcitedWaveLength),
            "setExcitedWaveLength", &Spectrometer::setExcitedWaveLength, writeBack);
        readWrite<std::string>("getSlit", &Spectrometer::getSlit,
            "setSlit", &Spectrometer::setSlit, writeBack);
        readWrite<bool>("isSupportMotherboardControl", &Spectrometer::isSupportMotherboardControl,
            "setSupportMotherboardControl", &Spectrometer::setSupportMotherboardControl, writeBack);
        readWrite<double>("getTriggerDelayTime", &Spectrometer::getTriggerDelayTime,
            "setTriggerDelayTime", &Spectrometer::setTriggerDelayTime, writeBack);
        readWrite<double>("getLampDelayTime", &Spectrometer::getLampDelayTime,
            "setLampDelayTime", &Spectrometer::setLampDelayTime, writeBack);
        readWrite<double>("getLampInterval", &Spectrometer::getLampInterval,
            "setLampInterval", &Spectrometer::setLampInterval, writeBack);
        readWrite<double>("getLampWidth", &Spectrometer::getLampWidth,
            "setLampWidth", &Spectrometer::setLampWidth, writeBack);
        readWrite<bool>("getMotherboardPowerState", &Spectrometer::getMotherboardPowerState,
            "setMotherboardPower", &Spectrometer::setMotherboardPower, writeBack);
        readWrite<std::vector<double>>("getWavelengthCalibrationCoefficient", &Spectrometer::getWavelengthCalibrationCoefficient,
            "setWavelengthCalibrationCoefficient", &Spectrometer::setWavelengthCalibrationCoefficient, writeBack);
        readWrite<std::vector<double>>("getNonlinearCalibrationCoefficient", &Spectrometer::getNonlinearCalibrationCoefficient,
            "setNonlinearCalibrationCoefficient", &Spectrometer::setNonlinearCalibrationCoefficient, writeBack);
        readWrite<std::vector<double>>("getRamanShiftCalibrationCoefficient", &Spectrometer::getRamanShiftCalibrationCoefficient,
            "setRamanShiftCalibrationCoefficient", &Spectrometer::setRamanShiftCalibrationCoefficient, writeBack);
        readWrite<int>("getNonlinearCalibrationOrder", &Spectrometer::getNonlinearCalibrationOrder,
            "setNonlinearCalibrationOrder", &Spectrometer::setNonlinearCalibrationOrder, writeBack);
        readWrite<std::vector<int>>("getLaserPowerCalibrationCoefficient", &Spectrometer::getLaserPowerCalibrationCoefficient,
            "setLaserPowerCalibrationCoefficient", &Spectrometer::setLaserPowerCalibrationCoefficient, writeBack);
        readWrite<std::vector<double>>("getYAxisCalibrationCoefficient", &Spectrometer::getYAxisCalibrationCoefficient,
            "setYAxisCalibrationCoefficient", &Spectrometer::setYAxisCalibrationCoefficient, writeBack);
        readWrite<std::vector<int>>("getBadPixels", &Spectrometer::getBadPixels,
            "setBadPixels", &Spectrometer::setBadPixels, writeBack);
        readWrite<bool>("getSpectrumInversion", &Spectrometer::getSpectrumInversion,
            "setSpectrumInversion", &Spectrometer::setSpectrumInversion, writeBack);
        readWrite<std::string>("getCCDModel", &Spectrometer::getCCDModel,
            "setCCDModel", &Spectrometer::setCCDModel, writeBack);
        readWrite<std::string>("getCCDFrequency", &Spectrometer::getCCDFrequency,
            "setCCDFrequency", &Spectrometer::setCCDFrequency, writeBack);
        readWrite<int>("getCCDAdcBits", &Spectrometer::getCCDAdcBits,
            "setCCDAdcBits", &Spectrometer::setCCDAdcBits, writeBack);
        std::vector<double> coefficients;
        const bool groupRead = record("getWavelengthCalicoeffByGroup(0)", spectrometer_->getWavelengthCalicoeffByGroup(0, coefficients));
        if (groupRead)
        {
            record("setActiveWavelengthCalicoeff(0)", spectrometer_->setActiveWavelengthCalicoeff(0));
        }
        else
        {
            skip("setActiveWavelengthCalicoeff(0)", "group coefficients unavailable");
        }
        if (!groupRead || !writeBack)
        {
            skip("setWavelengthCalicoeffByGroup(0)", writeBack ? "original value unavailable" : "requires --write-back");
        }
        if (groupRead && writeBack && record("setWavelengthCalicoeffByGroup(0)", spectrometer_->setWavelengthCalicoeffByGroup(0, coefficients)))
        {
            std::vector<double> readback;
            if (record("getWavelengthCalicoeffByGroup(0) readback", spectrometer_->getWavelengthCalicoeffByGroup(0, readback)))
            {
                record("wavelength group verify", equivalent(coefficients, readback) ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            }
        }

        // 无独立读回接口的控制项，仅在显式允许时测试关闭状态。
        if (writeBack)
        {
            record("setTriggerDelayEnable(false)", spectrometer_->setTriggerDelayEnable(false));
            record("setLampEnable(false)", spectrometer_->setLampEnable(false));
        }
        else
        {
            skip("setTriggerDelayEnable", "requires --write-back");
            skip("setLampEnable", "requires --write-back");
        }
        record("setCcdTecEnable(false)", spectrometer_->setCcdTecEnable(false));
        record("setCcdTecTemperature", spectrometer_->setCcdTecTemperature(1000));
    }

    /** 将预期的错误码转换成测试结果。 */
    void recordExpected(const char *name, terra_status_t actual, terra_status_t expected)
    {
        record(name, actual == expected ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
    }

    /** 验证单次、缓存和连续采集接口。 */
    void testAcquisition()
    {
        double minimum = 0;
        double maximum = 0;
        double originalIntegration = 0;
        record("getMinMaxIntegrationTime", spectrometer_->getMinMaxIntegrationTime(minimum, maximum));
        const bool restore = record("getIntegrationTime", spectrometer_->getIntegrationTime(originalIntegration));
        if (restore)
        {
            record("setIntegrationTime", spectrometer_->setIntegrationTime(originalIntegration));
        }
        record("setAverageTimes(1)", spectrometer_->setAverageTimes(1));
        record("setTriggerMode(0)", spectrometer_->setTriggerMode(0));
        std::vector<double> spectrum;
        if (record("getSpectrum", spectrometer_->getSpectrum(spectrum)))
        {
            record("single spectrum data", spectrum.empty() ? TERRA_ERR_INVALID_RESPONSE : TERRA_OK);
        }

        record("setFrameBufferNumber(2)", buffered_->setFrameBufferNumber(2));
        record("clearFrameBuffer", buffered_->clearFrameBuffer());
        bool ready = false;
        int count = 0;
        record("checkFrameBuffer", buffered_->checkFrameBuffer(ready, count));
        std::vector<std::vector<double>> frames;
        if (record("getSpectraFromFrameBuffer", buffered_->getSpectraFromFrameBuffer(frames, true)))
        {
            record("buffered spectrum count", frames.size() == 2 ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
        }
        std::vector<terra::driver::SpectrumFrameInfo> frameInfo;
        if (record("getSpectraInfoFromFrameBuffer", buffered_->getSpectraInfoFromFrameBuffer(frameInfo, true)))
        {
            record("buffered frame info count", frameInfo.size() == 2 ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
        }

        if (record("startSpectrumStreaming", spectrometer_->startSpectrumStreaming(
            [this](const std::vector<double> &frame)
            {
                if (!frame.empty())
                {
                    ++callbacks_;
                }
            })))
        {
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            while (callbacks_ == 0 && std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            terra_spectrum_stream_status_t state{};
            record("getSpectrumStreamStatus", spectrometer_->getSpectrumStreamStatus(state));
            record("stopSpectrumStreaming", spectrometer_->stopSpectrumStreaming());
            record("stream callback", callbacks_ > 0 ? TERRA_OK : TERRA_ERR_TIMEOUT);
        }
    }

    /** 检查通用写入长度，按需验证 512 字节写回和读取。 */
    void testUniversal(bool enabled)
    {
        recordExpected("universalWrite length check", spectrometer_->universalWrite({}), TERRA_ERR_INVALID_PARAM);
        if (!enabled)
        {
            skip("universalRead/universalWrite", "requires --universal");
            return;
        }
        std::vector<uint8_t> original;
        if (!record("universalRead", spectrometer_->universalRead(original)))
        {
            return;
        }
        if (!record("universalRead 512 bytes", original.size() == kUniversalBytes ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE))
        {
            return;
        }
        const std::vector<uint8_t> pattern(kUniversalBytes, 0x01);
        if (record("universalWrite 512 bytes of 0x01", spectrometer_->universalWrite(pattern)))
        {
            std::vector<uint8_t> readback;
            if (record("universalRead after write", spectrometer_->universalRead(readback)))
            {
                record("universal data verify", readback == pattern ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            }
        }
        if (record("universalWrite restore original", spectrometer_->universalWrite(original)))
        {
            std::vector<uint8_t> restored;
            if (record("universalRead after restore", spectrometer_->universalRead(restored)))
            {
                record("universal restore verify", restored == original ? TERRA_OK : TERRA_ERR_INVALID_RESPONSE);
            }
        }
    }

    terra_handle_t handle_ = TERRA_INVALID_HANDLE; // SDK 设备句柄。
    Spectrometer *spectrometer_ = nullptr; // 由 SDK 句柄持有的光谱仪接口。
    terra::driver::IBufferedSpectrometer *buffered_ = nullptr; // 缓存采集接口。
    std::atomic<unsigned> callbacks_{0}; // 收到非空光谱的回调次数。
    unsigned passed_ = 0; // 通过的测试项数。
    unsigned skipped_ = 0; // 跳过的测试项数。
    unsigned failures_ = 0; // 失败的测试项数。
};
}

int main(int argc, char **argv)
{
    int index = 1;
    bool writeBack = false;
    bool universal = false;
    while (index < argc && argv[index][0] == '-')
    {
        const std::string option = argv[index++];
        if (option == "--write-back")
        {
            writeBack = true;
        }
        else if (option == "--universal")
        {
            universal = true;
        }
        else
        {
            std::cout << "Usage: test_qcat_spectrometer_interfaces [--write-back] [--universal] [remote_ip remote_port]\n";
            return option == "--help" ? 0 : 2;
        }
    }
    terra_net_param_t parameter{};
    const int remaining = argc - index;
    const char *ip = remaining == 2 ? argv[index] : kDefaultIp;
    char *portEnd = nullptr;
    const long port = remaining == 2 ? std::strtol(argv[index + 1], &portEnd, 10) : kDefaultPort;
    if ((remaining != 0 && remaining != 2) || (portEnd && *portEnd != '\0') || port < 1 || port > 65535
        || std::strlen(ip) >= sizeof(parameter.remote_ip))
    {
        std::cerr << "Invalid QCAT remote_ip or remote_port\n";
        return 2;
    }
    std::memcpy(parameter.remote_ip, ip, std::strlen(ip) + 1);
    parameter.remote_port = static_cast<int>(port);
    QcatInterfaceTest test;
    return test.connect(parameter) ? test.run(writeBack, universal) : 1;
}

