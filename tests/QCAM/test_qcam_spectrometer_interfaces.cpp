/**
 * @file test_qcam_spectrometer_interfaces.cpp
 * @brief 使用QCAM网口设备验证ISpectrometer和IBufferedSpectrometer接口。
 *
 * 默认连接参数与C# DeviceWrapper.connectNetDevice("192.168.1.10", 5001, "192.168.1.109")一致。
 * 可读写参数采用“读取原值 -> 写测试值 -> 读回校验 -> 写回原值 -> 再读回校验”的流程。
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "drivers/interfaces/IBufferedSpectrometer.hpp"
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
const char kDefaultRemoteIp[] = "192.168.1.10";
const char kDefaultLocalIp[] = "192.168.1.109";
const int kDefaultRemotePort = 5001;
const int kPowerReadyTimeoutMs = 5000;
const int kPowerPollIntervalMs = 10;
const int kStreamDurationSeconds = 5;
const int kFrameBufferNumber = 2;
// 接口测试采谱使用的积分时间，单位毫秒；保持较短以便单帧与连续采集测试在限定时间内完成。
const double kAcquisitionIntegrationTimeMs = 10.0;
// 是否打印每个测试步骤的详细状态；false时仅输出原有PASS/SKIP/FAIL和汇总信息。
const bool kPrintTestDetails = true;

/** 将Windows控制台输入输出代码页统一设置为UTF-8，避免中文日志按GBK解析。 */
void configureConsoleEncoding()
{
#ifdef _WIN32
    SetConsoleCP(CP_UTF8);
    SetConsoleOutputCP(CP_UTF8);
#endif
}

/** 安全复制IPv4地址到SDK网络参数。 */
bool copyIp(char *destination, size_t capacity, const char *source)
{
    if (!destination || capacity == 0 || !source)
    {
        return false;
    }
    const size_t length = std::strlen(source);
    if (length == 0 || length >= capacity)
    {
        return false;
    }
    std::memcpy(destination, source, length + 1);
    return true;
}

/** 判断两个浮点数是否在协议精度范围内相同。 */
bool sameDouble(double left, double right)
{
    const double scale = (std::max)(1.0, (std::max)(std::fabs(left), std::fabs(right)));
    return std::fabs(left - right) <= scale * 1e-5;
}

/** 判断两个浮点数组是否在协议精度范围内相同。 */
bool sameDoubleVector(const std::vector<double> &left, const std::vector<double> &right)
{
    if (left.size() != right.size())
    {
        return false;
    }
    for (size_t index = 0; index < left.size(); ++index)
    {
        if (!sameDouble(left[index], right[index]))
        {
            return false;
        }
    }
    return true;
}

/** 生成同长度的字符串测试值。 */
std::string makeTestString(const std::string &original, const std::string &fallback)
{
    std::string value = original.empty() ? fallback : original;
    value[value.size() - 1] = value[value.size() - 1] == 'Z' ? 'Y' : 'Z';
    return value;
}

/** 生成整数测试值，并保持在给定范围内。 */
int makeTestInteger(int original, int minimum, int maximum)
{
    if (original < maximum)
    {
        return original + 1;
    }
    return original > minimum ? original - 1 : original;
}

/** 将普通获取结果转换为详细日志文本。 */
template <typename Value>
std::string getValueText(const Value &value)
{
    std::ostringstream stream;
    stream << value;
    return stream.str();
}

/** 将布尔获取结果转换为明确的true或false文本。 */
std::string getValueText(bool value)
{
    return value ? "true" : "false";
}

/** 将单字节获取结果按无符号整数输出。 */
std::string getValueText(uint8_t value)
{
    return std::to_string(static_cast<unsigned int>(value));
}

/** 将数组获取结果转换为完整的逗号分隔文本。 */
template <typename Value>
std::string getValueText(const std::vector<Value> &values)
{
    std::ostringstream stream;
    stream << '[';
    for (size_t index = 0; index < values.size(); ++index)
    {
        if (index > 0)
        {
            stream << ", ";
        }
        stream << getValueText(values[index]);
    }
    stream << ']';
    return stream.str();
}

/** 成功获取双精度数组后，打印数组元素数量及范围。 */
void printDoubleRange(const std::string &name, terra_status_t status, const std::vector<double> &values)
{
    if (status != TERRA_OK)
    {
        return;
    }
    if (values.empty())
    {
        std::cout << "[INFO] " << name << "：数量=0，范围为空\n";
        return;
    }
    const auto range = std::minmax_element(values.begin(), values.end());
    std::cout << "[INFO] " << name << "：数量=" << values.size() << "，范围=[" << std::setprecision(17) << *range.first
              << ", " << *range.second << "]\n";
}

/** 输出每步结果并保存失败项。 */
class TestReporter
{
  public:
    /** 创建测试报告器。 */
    explicit TestReporter(bool printDetails) : printDetails_(printDetails), passed_(0), skipped_(0), failed_(0)
    {
    }

    /** 记录SDK状态码。 */
    bool recordStatus(const std::string &name, terra_status_t status)
    {
        if (status == TERRA_OK)
        {
            ++passed_;
            print(name, "PASS", status);
            return true;
        }
        if (status == TERRA_ERR_NOT_SUPPORTED)
        {
            ++skipped_;
            print(name, "SKIP", status);
            return false;
        }
        ++failed_;
        failures_.push_back(name + " (status=" + std::to_string(status) + ")");
        print(name, "FAIL", status);
        return false;
    }

    /** 记录get方法状态，并在启用详细日志时输出获取值。 */
    template <typename Value>
    bool recordGet(const std::string &name, terra_status_t status, const Value &value)
    {
        const bool passed = recordStatus(name, status);
        if (printDetails_ && status == TERRA_OK)
        {
            std::cout << "[DETAIL] " << name << "，value=" << getValueText(value) << '\n';
        }
        return passed;
    }

    /** 记录普通布尔校验。 */
    bool recordCheck(const std::string &name, bool passed, const std::string &detail = std::string())
    {
        if (passed)
        {
            ++passed_;
            std::cout << "[PASS] " << name << '\n';
        }
        else
        {
            ++failed_;
            failures_.push_back(name + (detail.empty() ? std::string() : " (" + detail + ")"));
            std::cout << "[FAIL] " << name;
            if (!detail.empty())
            {
                std::cout << " (" << detail << ')';
            }
            std::cout << '\n';
        }
        if (printDetails_)
        {
            std::cout << "[DETAIL] " << name << "，result=" << (passed ? "PASS" : "FAIL");
            if (!detail.empty())
            {
                std::cout << "，detail=" << detail;
            }
            std::cout << '\n';
        }
        return passed;
    }

    /** 输出最终测试统计。 */
    int printSummary() const
    {
        std::cout << "\n========== QCAM测试汇总 ==========\n";
        std::cout << "通过: " << passed_ << "，跳过: " << skipped_ << "，FAIL失败数量: " << failed_ << '\n';
        if (failures_.empty())
        {
            std::cout << "[PASS] 没有FAIL项\n";
            return 0;
        }
        std::cout << "\n========== FAIL失败详情（共" << failures_.size() << "项） ==========\n";
        for (size_t index = 0; index < failures_.size(); ++index)
        {
            std::cout << "[FAIL " << index + 1 << "] " << failures_[index] << '\n';
        }
        std::cout << "========================================\n";
        return failed_;
    }

  private:
    /** 按控制变量打印状态码详情。 */
    void print(const std::string &name, const char *result, terra_status_t status) const
    {
        std::cout << '[' << result << "] " << name;
        if (std::string(result) == "SKIP")
        {
            std::cout << " (not supported)";
        }
        else if (std::string(result) == "FAIL")
        {
            std::cout << " (status=" << status << ')';
        }
        std::cout << '\n';
        if (printDetails_)
        {
            std::cout << "[DETAIL] " << name << "，result=" << result << "，status=" << status << '\n';
        }
    }

    // 控制是否输出每个测试步骤的详细状态。
    bool printDetails_;
    // 保存通过的测试步骤数量。
    int passed_;
    // 保存跳过的测试步骤数量。
    int skipped_;
    // 保存失败的测试步骤数量。
    int failed_;
    // 保存失败项目说明。
    std::vector<std::string> failures_;
};

/** QCAM网口光谱仪接口测试执行器。 */
class QCAMInterfaceTest
{
  public:
    /** 创建未连接设备的测试执行器。 */
    QCAMInterfaceTest(const char *remoteIp, int remotePort, const char *localIp)
        : initialized_(false), handle_(TERRA_INVALID_HANDLE), spectrometer_(nullptr), bufferedSpectrometer_(nullptr), reporter_(kPrintTestDetails)
    {
        copyIp(parameter_.remote_ip, sizeof(parameter_.remote_ip), remoteIp);
        copyIp(parameter_.local_ip, sizeof(parameter_.local_ip), localIp);
        parameter_.remote_port = remotePort;
    }

    /** 确保退出时关闭网口设备与SDK。 */
    ~QCAMInterfaceTest()
    {
        shutdown();
    }

    /** 自动初始化SDK并连接QCAM网口设备。 */
    terra_status_t initialize()
    {
        terra_status_t status = TERRA_OK;
        initialized_ = true;
        status = terra_connect_net_device(&parameter_, &handle_);
        if (status != TERRA_OK)
        {
            return status;
        }

        const std::shared_ptr<terra::core::LogicalDevice> logicalDevice = terra::facade::HandleRegistry::instance().get(handle_);
        spectrometer_ = logicalDevice ? dynamic_cast<terra::driver::ISpectrometer *>(logicalDevice->driver()) : nullptr;
        bufferedSpectrometer_ = logicalDevice ? dynamic_cast<terra::driver::IBufferedSpectrometer *>(logicalDevice->driver()) : nullptr;
        if (spectrometer_->deviceType() != TERRA_DEV_SPECTROMETER_NET || !bufferedSpectrometer_)
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        return TERRA_OK;
    }

    /** 执行全部分类测试。 */
    int run()
    {
        std::cout << "Connected QCAM: " << parameter_.remote_ip << ':' << parameter_.remote_port << "，local=" << parameter_.local_ip << '\n';
        testInitialization();
        testInformation();
        testReadWriteParameters();
        testAcquisition();
        return reporter_.printSummary();
    }

    /** 关闭网口设备与SDK；允许重复调用。 */
    void shutdown()
    {
        spectrometer_ = nullptr;
        bufferedSpectrometer_ = nullptr;
        if (initialized_)
        {
            if (handle_ != TERRA_INVALID_HANDLE)
            {
                terra_close_device(handle_);
            }
            terra_shutdown();
            handle_ = TERRA_INVALID_HANDLE;
            initialized_ = false;
        }
    }

  private:
    /** 等待设备主板电源状态满足预期。 */
    terra_status_t waitForPowerState(bool expected)
    {
        const std::chrono::steady_clock::time_point deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(kPowerReadyTimeoutMs);
        do
        {
            bool enabled = false;
            const terra_status_t status = spectrometer_->getMotherboardPowerState(enabled);
            if (status != TERRA_OK || enabled == expected)
            {
                return status;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(kPowerPollIntervalMs));
        } while (std::chrono::steady_clock::now() < deadline);
        return TERRA_ERR_TIMEOUT;
    }

    /** 测试设备打开状态与可选的主板控制接口。 */
    void testInitialization()
    {
        std::cout << "\n---- 设备初始化类 ----\n";
        const terra_status_t enableStatus = spectrometer_->setMotherboardPower(true);
        reporter_.recordStatus("setMotherboardPower(true)", enableStatus);
        if (enableStatus == TERRA_OK)
        {
            reporter_.recordStatus("getMotherboardPowerState()", waitForPowerState(true));
        }
        reporter_.recordCheck("isOpen()", spectrometer_->isOpen(), "device is not open");
    }

    /** 测试设备只读信息接口。 */
    void testInformation()
    {
        std::cout << "\n---- 设备信息类 ----\n";
        double minimum = 0.0;
        double maximum = 0.0;
        const terra_status_t rangeStatus = spectrometer_->getMinMaxIntegrationTime(minimum, maximum);
        reporter_.recordGet("getMinMaxIntegrationTime()", rangeStatus, std::vector<double>{minimum, maximum});
        double value = 0.0;
        terra_status_t status = spectrometer_->getIntegrationRatio(value);
        reporter_.recordGet("getIntegrationRatio()", status, value);
        status = spectrometer_->getMinReadDataTime(value);
        reporter_.recordGet("getMinReadDataTime()", status, value);
        status = spectrometer_->getMaxIntensity(value);
        reporter_.recordGet("getMaxIntensity()", status, value);
        int pixelCount = 0;
        status = spectrometer_->getPixelCount(pixelCount);
        reporter_.recordGet("getPixelCount()", status, pixelCount);
        std::string version;
        status = spectrometer_->getFpgaVersion(version);
        reporter_.recordGet("getFpgaVersion()", status, version);
        reporter_.recordCheck("deviceType()", spectrometer_->deviceType() == TERRA_DEV_SPECTROMETER_NET, "unexpected device type");
        reporter_.recordCheck("capabilities()", spectrometer_->capabilities() != TERRA_CAP_NONE, "no capability reported");
    }

    /** 统一测试“读取、写入、验证、还原、验证”类型的接口。 */
    template <typename Value, typename Getter, typename Setter, typename Maker, typename Comparator>
    void testReadWritePair(const std::string &name, const Getter &getter, const Setter &setter, const Maker &makeValue,
                           const Comparator &comparator)
    {
        Value original;
        const terra_status_t originalStatus = getter(original);
        if (!reporter_.recordGet(name + "：读取原值", originalStatus, original))
        {
            return;
        }
        const Value testValue = makeValue(original);
        const terra_status_t writeTestStatus = setter(testValue);
        reporter_.recordStatus(name + "：写测试值", writeTestStatus);
        Value readTest;
        const terra_status_t readTestStatus = writeTestStatus == TERRA_OK ? getter(readTest) : writeTestStatus;
        if (writeTestStatus == TERRA_OK && reporter_.recordGet(name + "：读回测试值", readTestStatus, readTest))
        {
            const std::string detail = "expected=" + getValueText(testValue) + ", actual=" + getValueText(readTest);
            reporter_.recordCheck(name + "：校验测试值", comparator(readTest, testValue), detail);
        }

        const terra_status_t restoreStatus = setter(original);
        reporter_.recordStatus(name + "：写回原值", restoreStatus);
        Value restored;
        const terra_status_t restoredStatus = restoreStatus == TERRA_OK ? getter(restored) : restoreStatus;
        if (restoreStatus == TERRA_OK && reporter_.recordGet(name + "：再次读回原值", restoredStatus, restored))
        {
            const std::string detail = "expected=" + getValueText(original) + ", actual=" + getValueText(restored);
            reporter_.recordCheck(name + "：校验原值", comparator(restored, original), detail);
        }
    }

    /** 测试可读写配置；设备不支持的接口会明确显示为SKIP。 */
    void testReadWriteParameters()
    {
        std::cout << "\n---- 设备可读写参数类 ----\n";
        testReadWritePair<std::string>("setSerialNumber()/getSerialNumber()", [this](std::string &value) {
            return spectrometer_->getSerialNumber(value);
        }, [this](const std::string &value) { return spectrometer_->setSerialNumber(value); },
                                       [](const std::string &value) { return makeTestString(value, "QCAMTEST"); }, std::equal_to<std::string>());
        testReadWritePair<std::string>("setFirmwareVersion()/getFirmwareVersion()", [this](std::string &value) {
            return spectrometer_->getFirmwareVersion(value);
        }, [this](const std::string &value) { return spectrometer_->setFirmwareVersion(value); },
                                       [](const std::string &value) { return makeTestString(value, "1.0.0"); }, std::equal_to<std::string>());
        testReadWritePair<std::string>("setExcitedWaveLength()/getExcitedWaveLength()", [this](std::string &value) {
            return spectrometer_->getExcitedWaveLength(value);
        }, [this](const std::string &value) { return spectrometer_->setExcitedWaveLength(value); },
                                       [](const std::string &) { return "785,830"; },
                                       std::equal_to<std::string>());
        testReadWritePair<std::string>("setSlit()/getSlit()", [this](std::string &value) { return spectrometer_->getSlit(value); },
                                       [this](const std::string &value) { return spectrometer_->setSlit(value); },
                                       [](const std::string &value) { return makeTestString(value, "25um"); }, std::equal_to<std::string>());
        testReadWritePair<bool>("setSpectrumInversion()/getSpectrumInversion()", [this](bool &value) {
            return spectrometer_->getSpectrumInversion(value);
        }, [this](bool value) { return spectrometer_->setSpectrumInversion(value); }, [](bool value) { return !value; }, std::equal_to<bool>());
        testReadWritePair<std::string>("setCCDModel()/getCCDModel()", [this](std::string &value) {
            return spectrometer_->getCCDModel(value);
        }, [this](const std::string &value) { return spectrometer_->setCCDModel(value); },
                                       [](const std::string &value) { return makeTestString(value, "QCAMCCD"); }, std::equal_to<std::string>());
        testReadWritePair<std::string>("setCCDFrequency()/getCCDFrequency()", [this](std::string &value) {
            return spectrometer_->getCCDFrequency(value);
        }, [this](const std::string &value) { return spectrometer_->setCCDFrequency(value); },
                                       [](const std::string &value) { return makeTestString(value, "250K"); }, std::equal_to<std::string>());
        testReadWritePair<int>("setCCDAdcBits()/getCCDAdcBits()", [this](int &value) {
            return spectrometer_->getCCDAdcBits(value);
        }, [this](int value) { return spectrometer_->setCCDAdcBits(value); },
                                [](int value) { return value == 16 ? 18 : 16; }, std::equal_to<int>());
        testUniversalIo();
    }

    /** 测试只读原始命令透传，避免向设备写入未知命令。 */
    void testUniversalIo()
    {
        const std::vector<uint8_t> getSerialNumberCommand = {0x05, 0x00};
        const terra_status_t writeStatus = spectrometer_->universalWrite(getSerialNumberCommand);
        reporter_.recordStatus("universalWrite()：发送读取序列号命令", writeStatus);
        if (writeStatus == TERRA_OK)
        {
            std::vector<uint8_t> response;
            if (reporter_.recordStatus("universalRead()：读取序列号响应", spectrometer_->universalRead(response)))
            {
                reporter_.recordCheck("universalRead()：响应非空", !response.empty(), "empty response");
            }
        }
    }

    /** 测试不持久化的采集参数和采集接口。 */
    void testAcquisition()
    {
        std::cout << "\n---- 设备检测参数类（不恢复） ----\n";
        reporter_.recordStatus("setAverageTimes(1)", spectrometer_->setAverageTimes(1));
        reporter_.recordStatus("setTriggerMode(0)", spectrometer_->setTriggerMode(0));
        double minimum = 0.0;
        double maximum = 0.0;
        const terra_status_t rangeStatus = spectrometer_->getMinMaxIntegrationTime(minimum, maximum);
        if (reporter_.recordGet("getMinMaxIntegrationTime()：获取积分范围", rangeStatus, std::vector<double>{minimum, maximum}))
        {
            const double integrationTime = kAcquisitionIntegrationTimeMs;
            reporter_.recordStatus("setIntegrationTime()", spectrometer_->setIntegrationTime(integrationTime));
        }
        reporter_.recordStatus("setFrameBufferNumber(2)", bufferedSpectrometer_->setFrameBufferNumber(kFrameBufferNumber));
        std::vector<double> wavelengths;
        const terra_status_t wavelengthsStatus = spectrometer_->getWavelengths(wavelengths);
        reporter_.recordGet("getWavelengths()", wavelengthsStatus, wavelengths);
        printDoubleRange("getWavelengths()", wavelengthsStatus, wavelengths);
        std::vector<double> wavenumbers;
        const terra_status_t wavenumbersStatus = spectrometer_->getWavenumbers(wavenumbers);
        reporter_.recordGet("getWavenumbers()", wavenumbersStatus, wavenumbers);
        printDoubleRange("getWavenumbers()", wavenumbersStatus, wavenumbers);
        std::vector<uint8_t> ccdTecState;
        reporter_.recordGet("getCcdTecState()", spectrometer_->getCcdTecState(ccdTecState), ccdTecState);
        float ccdTecTemperature = 0.0F;
        reporter_.recordGet(
            "getCcdTecTemperature()",
            spectrometer_->getCcdTecTemperature(ccdTecTemperature),
            ccdTecTemperature);
        std::vector<double> spectrum;
        reporter_.recordGet("getSpectrum()", spectrometer_->getSpectrum(spectrum), spectrum);
        reporter_.recordStatus("clearFrameBuffer()", bufferedSpectrometer_->clearFrameBuffer());
        bool complete = false;
        int frameCount = 0;
        const terra_status_t bufferStatus = bufferedSpectrometer_->checkFrameBuffer(complete, frameCount);
        reporter_.recordGet("checkFrameBuffer()", bufferStatus, std::vector<int>{complete ? 1 : 0, frameCount});
        std::vector<std::vector<double>> spectra;
        const terra_status_t spectraStatus = bufferedSpectrometer_->getSpectraFromFrameBuffer(spectra, true);
        reporter_.recordGet("getSpectraFromFrameBuffer(autoCheck=true)", spectraStatus, spectra);

        std::atomic<int> callbackCount(0);
        const terra_status_t startStatus = spectrometer_->startSpectrumStreaming([&callbackCount](const std::vector<double> &) { ++callbackCount; });
        reporter_.recordStatus("startSpectrumStreaming()", startStatus);
        if (startStatus == TERRA_OK)
        {
            std::this_thread::sleep_for(std::chrono::seconds(kStreamDurationSeconds));
            reporter_.recordStatus("stopSpectrumStreaming()", spectrometer_->stopSpectrumStreaming());
            std::ostringstream detail;
            detail << "callbacks=" << callbackCount.load();
            reporter_.recordCheck("startSpectrumStreaming()：5秒内收到光谱回调", callbackCount.load() > 0, detail.str());
        }
    }

    // 保存SDK初始化状态。
    bool initialized_;
    // 保存网口设备句柄。
    terra_handle_t handle_;
    // 保存网口连接参数。
    terra_net_param_t parameter_;
    // 指向光谱仪基础接口，不拥有其生命周期。
    terra::driver::ISpectrometer *spectrometer_;
    // 指向缓存光谱仪接口，不拥有其生命周期。
    terra::driver::IBufferedSpectrometer *bufferedSpectrometer_;
    // 保存测试结果。
    TestReporter reporter_;
};

} // namespace

int main(int argc, char **argv)
{
    configureConsoleEncoding();

    if (argc != 1 && argc != 4)
    {
        std::cerr << "Usage: test_qcam_spectrometer_interfaces [remote_ip remote_port local_ip]\n";
        return 2;
    }
    const char *remoteIp = argc == 4 ? argv[1] : kDefaultRemoteIp;
    const int remotePort = argc == 4 ? std::atoi(argv[2]) : kDefaultRemotePort;
    const char *localIp = argc == 4 ? argv[3] : kDefaultLocalIp;
    if (remotePort < 1 || remotePort > 65535)
    {
        std::cerr << "remote_port must be 1..65535\n";
        return 2;
    }

    QCAMInterfaceTest test(remoteIp, remotePort, localIp);
    const terra_status_t status = test.initialize();
    if (status != TERRA_OK)
    {
        std::cerr << "QCAM interface test initialization failed: " << status << '\n';
        test.shutdown();
        return 1;
    }
    const int result = test.run() == 0 ? 0 : 1;
    test.shutdown();
    return result;
}
