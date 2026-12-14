/**
 * @file test_rapi_spectrometer_interfaces.cpp
 * @brief 使用已连接的RAPI设备验证ISpectrometer接口。
 *
 * 可读写的设备参数遵循“读取原值 -> 写测试值 -> 读取验证 -> 写回原值 -> 再次验证”的流程，
 * 避免测试改变设备的持久化配置。检测参数按照测试要求不恢复，重新连接设备后由设备恢复默认运行状态。
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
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

#ifndef TERRA_INTERFACE_TEST_DRIVER_HEADER
#define TERRA_INTERFACE_TEST_DRIVER_HEADER "drivers/spectrometer/usb/RAPISpectrometer.h"
#endif

#ifndef TERRA_INTERFACE_TEST_DRIVER_TYPE
#define TERRA_INTERFACE_TEST_DRIVER_TYPE terra::driver::RAPISpectrometer
#endif

#ifndef TERRA_INTERFACE_TEST_MODEL_NAME
#define TERRA_INTERFACE_TEST_MODEL_NAME "RAPI"
#endif

#include TERRA_INTERFACE_TEST_DRIVER_HEADER
#include "facade/HandleRegistry.h"
#include "terra/terra.h"

namespace
{
const int kPowerReadyTimeoutMs = 5000;
const int kPowerPollIntervalMs = 10;
const int kPowerOffWaitMs = 500;
const int kStreamDurationSeconds = 5;
// 接口测试采谱使用的积分时间，单位毫秒；保持较短以便单帧与连续采集测试在限定时间内完成。
const double kAcquisitionIntegrationTimeMs = 10.0;
// 是否在每个测试步骤后额外打印详细状态；false时保持原有的简洁测试输出。
const bool kPrintTestDetails = false;

/** 将Windows控制台输入输出代码页统一设置为UTF-8，避免中文日志按GBK解析。 */
void configureConsoleEncoding()
{
#ifdef _WIN32
    SetConsoleCP(CP_UTF8);
    SetConsoleOutputCP(CP_UTF8);
#endif
}

/** 将状态码转换为便于阅读的字符串。 */
std::string statusText(terra_status_t status)
{
    std::ostringstream stream;
    stream << status;
    return stream.str();
}

/** 判断两个浮点参数是否在设备协议允许的误差范围内相同。 */
bool sameDouble(double left, double right)
{
    const double scale = (std::max)(1.0, (std::max)(std::fabs(left), std::fabs(right)));
    return std::fabs(left - right) <= scale * 1e-5;
}

/** 判断两个浮点数组是否在设备协议允许的误差范围内相同。 */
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

/** 基于原始字符串生成同长度、可还原的测试字符串。 */
std::string makeTestString(const std::string &original, const std::string &fallback)
{
    std::string value = original.empty() ? fallback : original;
    if (value.empty())
    {
        value = "T";
    }
    const char replacement = value[value.size() - 1] == 'Z' ? 'Y' : 'Z';
    value[value.size() - 1] = replacement;
    return value;
}

/** 基于原始整数生成一个在协议合法范围内的不同测试值。 */
int makeTestInteger(int original, int minimum, int maximum)
{
    if (original < maximum)
    {
        return original + 1;
    }
    if (original > minimum)
    {
        return original - 1;
    }
    return original;
}

/** 基于原始浮点数生成一个不同的测试值。 */
double makeTestDouble(double original)
{
    return sameDouble(original, 0.0) ? 1.0 : 0.0;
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

/** 将双精度浮点获取结果按足够回读比较的精度输出。 */
std::string getValueText(double value)
{
    std::ostringstream stream;
    stream << std::setprecision(17) << value;
    return stream.str();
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

/** 将校验的期望值和实际值转换为统一的失败详情。 */
template <typename Expected, typename Actual>
std::string comparisonDetail(const Expected &expected, const Actual &actual)
{
    return "expected=" + getValueText(expected) + ", actual=" + getValueText(actual);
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

/** 记录测试结果和最终失败项。 */
class TestReporter
{
  public:
    /** 创建初始为空的测试报告器。 */
    explicit TestReporter(bool printDetails) : printDetails_(printDetails), passed_(0), skipped_(0)
    {
    }

    /** 记录状态码结果；不支持的接口记为跳过。 */
    bool recordStatus(const std::string &name, terra_status_t status)
    {
        if (status == TERRA_OK)
        {
            ++passed_;
            std::cout << "[PASS] " << name << '\n';
            printStatusDetail(name, status, "PASS");
            return true;
        }
        if (status == TERRA_ERR_NOT_SUPPORTED)
        {
            ++skipped_;
            std::cout << "[SKIP] " << name << " (not supported)\n";
            printStatusDetail(name, status, "SKIP");
            return false;
        }
        const std::string detail = "expected status=" + statusText(TERRA_OK) + ", actual status=" + statusText(status);
        failures_.push_back(name + " (" + detail + ")");
        std::cout << "[FAIL] " << name << " (" << detail << ")\n";
        printStatusDetail(name, status, "FAIL");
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

    /** 记录不涉及状态码的布尔校验结果。 */
    bool recordCheck(const std::string &name, bool passed, const std::string &detail = std::string())
    {
        if (passed)
        {
            ++passed_;
            std::cout << "[PASS] " << name << '\n';
            printCheckDetail(name, true, detail);
            return true;
        }
        failures_.push_back(name + (detail.empty() ? std::string() : " (" + detail + ")"));
        std::cout << "[FAIL] " << name;
        if (!detail.empty())
        {
            std::cout << " (" << detail << ')';
        }
        std::cout << '\n';
        printCheckDetail(name, false, detail);
        return false;
    }

    /** 输出汇总并返回失败数。 */
    int printSummary() const
    {
        std::cout << "\n========== 测试汇总 ==========\n";
        std::cout << "通过: " << passed_ << "，跳过: " << skipped_ << "，FAIL失败数量: " << failures_.size() << '\n';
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
        return static_cast<int>(failures_.size());
    }

  private:
    /** 根据控制变量输出接口调用的详细状态信息。 */
    void printStatusDetail(const std::string &name, terra_status_t status, const char *result) const
    {
        if (printDetails_)
        {
            std::cout << "[DETAIL] " << name << "，result=" << result << "，status=" << status << '\n';
        }
    }

    /** 根据控制变量输出不带状态码的校验详细信息。 */
    void printCheckDetail(const std::string &name, bool passed, const std::string &detail) const
    {
        if (printDetails_)
        {
            std::cout << "[DETAIL] " << name << "，result=" << (passed ? "PASS" : "FAIL");
            if (!detail.empty())
            {
                std::cout << "，detail=" << detail;
            }
            std::cout << '\n';
        }
    }

    // 控制是否输出每个测试步骤的详细状态。
    bool printDetails_;
    // 保存成功的测试步骤数量。
    int passed_;
    // 保存因设备不支持而跳过的测试步骤数量。
    int skipped_;
    // 保存失败步骤的说明，用于最终汇总。
    std::vector<std::string> failures_;
};

/** 单缓存USB光谱仪接口硬件测试执行器。 */
class RAPIInterfaceTest
{
  public:
    /** 创建未初始化的测试执行器。 */
    RAPIInterfaceTest()
        : initialized_(false), handle_(0), spectrometer_(nullptr), reporter_(kPrintTestDetails)
    {
    }

    /** 确保异常退出时关闭SDK资源。 */
    ~RAPIInterfaceTest()
    {
        shutdown();
    }

    /** 自动初始化SDK并连接 USB 设备，确认唯一连接设备为目标型号。 */
    terra_status_t initialize()
    {
        terra_status_t status = TERRA_OK;
        initialized_ = true;

        terra_handle_t handles[16] = {};
        int count = 0;
        status = terra_connect_usb_devices(handles, &count, 16);
        if (status != TERRA_OK)
        {
            return status;
        }
        if (count != 1)
        {
            std::cerr << "Expected exactly one " << TERRA_INTERFACE_TEST_MODEL_NAME << " device, detected=" << count << '\n';
            return TERRA_ERR_DEVICE_NOT_FOUND;
        }
        handle_ = handles[0];

        const std::shared_ptr<terra::core::LogicalDevice> logicalDevice = terra::facade::HandleRegistry::instance().get(handle_);
        spectrometer_ = logicalDevice ? dynamic_cast<terra::driver::ISpectrometer *>(logicalDevice->driver()) : nullptr;
        if (!dynamic_cast<TERRA_INTERFACE_TEST_DRIVER_TYPE *>(spectrometer_))
        {
            std::cerr << "Detected device is not a " << TERRA_INTERFACE_TEST_MODEL_NAME << " driver\n";
            return TERRA_ERR_NOT_SUPPORTED;
        }
        return spectrometer_ ? TERRA_OK : TERRA_ERR_NOT_SUPPORTED;
    }

    /** 执行所有接口分类测试并返回失败数量。 */
    int run()
    {
        testDeviceInitialization();
        testDeviceInformation();
        testPersistentParameters();
        testAcquisitionParameters();
#ifdef TERRA_INTERFACE_TEST_RAMAN
        testRamanAndLaserInterfaces();
#endif
        return reporter_.printSummary();
    }

    /** 关闭设备并释放SDK资源；允许重复调用。 */
    void shutdown()
    {
        spectrometer_ = nullptr;
        handle_ = 0;
        if (initialized_)
        {
            terra_close_all_devices();
            terra_shutdown();
            initialized_ = false;
        }
    }

  private:
    /** 等待主板电源达到指定状态，每10毫秒轮询一次。 */
    terra_status_t waitForMotherboardPower(bool expected)
    {
        const std::chrono::steady_clock::time_point deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(kPowerReadyTimeoutMs);
        do
        {
            bool enabled = false;
            const terra_status_t status = spectrometer_->getMotherboardPowerState(enabled);
            if (status != TERRA_OK)
            {
                return status;
            }
            if (enabled == expected)
            {
                return TERRA_OK;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(kPowerPollIntervalMs));
        } while (std::chrono::steady_clock::now() < deadline);
        return TERRA_ERR_TIMEOUT;
    }

    /** 按既定流程验证主板电源控制和设备打开状态。 */
    void testDeviceInitialization()
    {
        std::cout << "\n---- 设备初始化类 ----\n";
        if (!reporter_.recordStatus("setMotherboardPower(true) [第一次]", spectrometer_->setMotherboardPower(true)))
        {
            return;
        }
        if (!reporter_.recordStatus("getMotherboardPowerState() [第一次等待开启]", waitForMotherboardPower(true)))
        {
            return;
        }
        if (!reporter_.recordStatus("setMotherboardPower(false)", spectrometer_->setMotherboardPower(false)))
        {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kPowerOffWaitMs));
        reporter_.recordStatus("setMotherboardPower(true) [第二次]", spectrometer_->setMotherboardPower(true));
        reporter_.recordStatus("getMotherboardPowerState() [第二次等待开启]", waitForMotherboardPower(true));
        const bool open = spectrometer_->isOpen();
        reporter_.recordCheck("isOpen()", open, comparisonDetail(true, open));
    }

    /** 验证无需写入设备的信息类接口。 */
    void testDeviceInformation()
    {
        std::cout << "\n---- 设备信息类 ----\n";
        double minimum = 0.0;
        double maximum = 0.0;
        const terra_status_t rangeStatus = spectrometer_->getMinMaxIntegrationTime(minimum, maximum);
        reporter_.recordGet("getMinMaxIntegrationTime()", rangeStatus, std::vector<double>{minimum, maximum});
        double value = 0.0;
        const terra_status_t integrationRatioStatus = spectrometer_->getIntegrationRatio(value);
        const bool integrationRatioValid = integrationRatioStatus == TERRA_OK && std::isfinite(value) && value > 0.0;
        const std::string integrationRatioDetail =
            integrationRatioStatus == TERRA_OK
                ? "expected=finite value greater than 0, actual=" + getValueText(value)
                : "expected status=" + statusText(TERRA_OK) + ", actual status=" + statusText(integrationRatioStatus);
        reporter_.recordGet("getIntegrationRatio()", integrationRatioStatus, value);
        reporter_.recordCheck("getIntegrationRatio()：返回值有效", integrationRatioValid, integrationRatioDetail);
        terra_status_t status = spectrometer_->getMinReadDataTime(value);
        reporter_.recordGet("getMinReadDataTime()", status, value);
        status = spectrometer_->getMaxIntensity(value);
        reporter_.recordGet("getMaxIntensity()", status, value);
        int pixelCount = 0;
        status = spectrometer_->getPixelCount(pixelCount);
        reporter_.recordGet("getPixelCount()", status, pixelCount);
        std::string fpgaVersion;
        status = spectrometer_->getFpgaVersion(fpgaVersion);
        reporter_.recordGet("getFpgaVersion()", status, fpgaVersion);
        const terra_device_type_t deviceType = spectrometer_->deviceType();
        reporter_.recordCheck("deviceType()", deviceType != TERRA_DEV_UNKNOWN,
                              "expected=device type other than TERRA_DEV_UNKNOWN, actual=" + getValueText(static_cast<int>(deviceType)));
        const terra_capability_t capabilities = spectrometer_->capabilities();
        reporter_.recordCheck("capabilities()", capabilities != TERRA_CAP_NONE,
                              "expected=capability other than TERRA_CAP_NONE, actual=" + getValueText(static_cast<int>(capabilities)));
    }

    /** 以统一流程验证有读取接口的持久化读写参数。 */
    template <typename Value, typename Getter, typename Setter, typename Comparator>
    void testReadWritePair(const std::string &name, const Getter &getter, const Setter &setter, const Value &testValue,
                           const Comparator &comparator)
    {
        Value original;
        const terra_status_t readOriginalStatus = getter(original);
        if (!reporter_.recordGet(name + "：读取原值", readOriginalStatus, original))
        {
            return;
        }

        const terra_status_t writeTestStatus = setter(testValue);
        reporter_.recordStatus(name + "：写测试值", writeTestStatus);
        Value readTestValue;
        if (writeTestStatus == TERRA_OK)
        {
            const terra_status_t readTestStatus = getter(readTestValue);
            if (reporter_.recordGet(name + "：读回测试值", readTestStatus, readTestValue) && !comparator(readTestValue, testValue))
            {
                reporter_.recordCheck(name + "：校验测试值", false, comparisonDetail(testValue, readTestValue));
            }
            else if (readTestStatus == TERRA_OK)
            {
                reporter_.recordCheck(name + "：校验测试值", true);
            }
        }

        const terra_status_t restoreStatus = setter(original);
        reporter_.recordStatus(name + "：写回原值", restoreStatus);
        Value restoredValue;
        if (restoreStatus == TERRA_OK)
        {
            const terra_status_t readRestoredStatus = getter(restoredValue);
            if (reporter_.recordGet(name + "：再次读回原值", readRestoredStatus, restoredValue) && !comparator(restoredValue, original))
            {
                reporter_.recordCheck(name + "：校验原值", false, comparisonDetail(original, restoredValue));
            }
            else if (readRestoredStatus == TERRA_OK)
            {
                reporter_.recordCheck(name + "：校验原值", true);
            }
        }
    }

    /** 验证需要保存并还原的设备参数。 */
    void testPersistentParameters()
    {
        std::cout << "\n---- 设备可读写参数类 ----\n";
        testSerialNumber();
        testFirmwareVersion();
        testExcitedWavelength();
        testSlit();
        testMotherboardControlSupport();
        testTriggerAndLampParameters();
        testCalibrationParameters();
        testCcdParameters();
        testUniversalIo();
    }

    /** 验证序列号读写并保证恢复设备原始序列号。 */
    void testSerialNumber()
    {
        std::string original;
        const terra_status_t status = spectrometer_->getSerialNumber(original);
        if (!reporter_.recordGet("getSerialNumber()：读取原值", status, original))
        {
            return;
        }
        testReadWritePair<std::string>("setSerialNumber()/getSerialNumber()",
                                       [this](std::string &value) { return spectrometer_->getSerialNumber(value); },
                                       [this](const std::string &value) { return spectrometer_->setSerialNumber(value); },
                                       makeTestString(original, "RAPITEST"), std::equal_to<std::string>());
    }

    /** 验证固件版本读写并保证恢复设备原始版本号。 */
    void testFirmwareVersion()
    {
        std::string original;
        const terra_status_t status = spectrometer_->getFirmwareVersion(original);
        if (!reporter_.recordGet("getFirmwareVersion()：读取原值", status, original))
        {
            return;
        }
        testReadWritePair<std::string>("setFirmwareVersion()/getFirmwareVersion()",
                                       [this](std::string &value) { return spectrometer_->getFirmwareVersion(value); },
                                       [this](const std::string &value) { return spectrometer_->setFirmwareVersion(value); },
                                       makeTestString(original, "1.0.0"), std::equal_to<std::string>());
    }

    /** 验证激发波长读写并保证恢复设备原始波长。 */
    void testExcitedWavelength()
    {
        std::string original;
        const terra_status_t status = spectrometer_->getExcitedWaveLength(original);
        if (!reporter_.recordGet("getExcitedWaveLength()：读取原值", status, original))
        {
            return;
        }
        testReadWritePair<std::string>("setExcitedWaveLength()/getExcitedWaveLength()",
                                       [this](std::string &value) { return spectrometer_->getExcitedWaveLength(value); },
                                       [this](const std::string &value) { return spectrometer_->setExcitedWaveLength(value); },
                                       "785,830", std::equal_to<std::string>());
    }

    /** 验证狭缝配置读写并保证恢复设备原始配置。 */
    void testSlit()
    {
        std::string original;
        const terra_status_t status = spectrometer_->getSlit(original);
        if (!reporter_.recordGet("getSlit()：读取原值", status, original))
        {
            return;
        }
        testReadWritePair<std::string>("setSlit()/getSlit()", [this](std::string &value) { return spectrometer_->getSlit(value); },
                                       [this](const std::string &value) { return spectrometer_->setSlit(value); },
                                       makeTestString(original, "25um"), std::equal_to<std::string>());
    }

    /** 验证主板控制支持标记读写并保证恢复原始标记。 */
    void testMotherboardControlSupport()
    {
        bool original = false;
        const terra_status_t status = spectrometer_->isSupportMotherboardControl(original);
        if (!reporter_.recordGet("isSupportMotherboardControl()：读取原值", status, original))
        {
            return;
        }
        testReadWritePair<bool>("setSupportMotherboardControl()/isSupportMotherboardControl()",
                                 [this](bool &value) { return spectrometer_->isSupportMotherboardControl(value); },
                                 [this](bool value) { return spectrometer_->setSupportMotherboardControl(value); }, !original,
                                 std::equal_to<bool>());
    }

    /** 验证带读取接口的触发和灯控参数读写并保证恢复。 */
    void testTriggerAndLampParameters()
    {
        double dt = 0.0;
        spectrometer_->setTriggerDelayTime(0.01);
        spectrometer_->getTriggerDelayTime(dt);
        std::cout << "-----getTriggerDelayTime ----" << dt << std::endl;

        double triggerDelay = 0.0;
        if (reporter_.recordGet("getTriggerDelayTime()：读取原值", spectrometer_->getTriggerDelayTime(triggerDelay), triggerDelay))
        {
            testReadWritePair<double>("setTriggerDelayTime()/getTriggerDelayTime()",
                                      [this](double &value) { return spectrometer_->getTriggerDelayTime(value); },
                                      [this](double value) { return spectrometer_->setTriggerDelayTime(value); }, makeTestDouble(triggerDelay),
                                      sameDouble);
        }

        double lampDelay = 0.0;
        if (reporter_.recordGet("getLampDelayTime()：读取原值", spectrometer_->getLampDelayTime(lampDelay), lampDelay))
        {
            testReadWritePair<double>("setLampDelayTime()/getLampDelayTime()",
                                      [this](double &value) { return spectrometer_->getLampDelayTime(value); },
                                      [this](double value) { return spectrometer_->setLampDelayTime(value); }, makeTestDouble(lampDelay),
                                      sameDouble);
        }

        double lampInterval = 0.0;
        if (reporter_.recordGet("getLampInterval()：读取原值", spectrometer_->getLampInterval(lampInterval), lampInterval))
        {
            testReadWritePair<double>("setLampInterval()/getLampInterval()",
                                      [this](double &value) { return spectrometer_->getLampInterval(value); },
                                      [this](double value) { return spectrometer_->setLampInterval(value); }, makeTestDouble(lampInterval),
                                      sameDouble);
        }

        double lampWidth = 0.0;
        if (reporter_.recordGet("getLampWidth()：读取原值", spectrometer_->getLampWidth(lampWidth), lampWidth))
        {
            testReadWritePair<double>("setLampWidth()/getLampWidth()",
                                      [this](double &value) { return spectrometer_->getLampWidth(value); },
                                      [this](double value) { return spectrometer_->setLampWidth(value); }, makeTestDouble(lampWidth),
                                      sameDouble);
        }
    }

    /** 验证校准系数和光谱配置读写并保证全部恢复。 */
    void testCalibrationParameters()
    {
        testDoubleVectorPair("WavelengthCalibrationCoefficient", [this](std::vector<double> &value) {
            return spectrometer_->getWavelengthCalibrationCoefficient(value);
        }, [this](const std::vector<double> &value) { return spectrometer_->setWavelengthCalibrationCoefficient(value); });
        testDoubleVectorPair("NonlinearCalibrationCoefficient", [this](std::vector<double> &value) {
            return spectrometer_->getNonlinearCalibrationCoefficient(value);
        }, [this](const std::vector<double> &value) { return spectrometer_->setNonlinearCalibrationCoefficient(value); });
        testDoubleVectorPair("RamanShiftCalibrationCoefficient", [this](std::vector<double> &value) {
            return spectrometer_->getRamanShiftCalibrationCoefficient(value);
        }, [this](const std::vector<double> &value) { return spectrometer_->setRamanShiftCalibrationCoefficient(value); });
        testIntegerVectorPair("LaserPowerCalibrationCoefficient", [this](std::vector<int> &value) {
            return spectrometer_->getLaserPowerCalibrationCoefficient(value);
        }, [this](const std::vector<int> &value) { return spectrometer_->setLaserPowerCalibrationCoefficient(value); });
        testDoubleVectorPair("YAxisCalibrationCoefficient", [this](std::vector<double> &value) {
            return spectrometer_->getYAxisCalibrationCoefficient(value);
        }, [this](const std::vector<double> &value) { return spectrometer_->setYAxisCalibrationCoefficient(value); });

        int nonlinearOrder = 0;
        if (reporter_.recordGet("getNonlinearCalibrationOrder()：读取原值",
                                spectrometer_->getNonlinearCalibrationOrder(nonlinearOrder), nonlinearOrder))
        {
            testReadWritePair<int>("setNonlinearCalibrationOrder()/getNonlinearCalibrationOrder()",
                                    [this](int &value) { return spectrometer_->getNonlinearCalibrationOrder(value); },
                                    [this](int value) { return spectrometer_->setNonlinearCalibrationOrder(value); },
                                    makeTestInteger(nonlinearOrder, 0, 15), std::equal_to<int>());
        }

        bool inverted = false;
        if (reporter_.recordGet("getSpectrumInversion()：读取原值", spectrometer_->getSpectrumInversion(inverted), inverted))
        {
            testReadWritePair<bool>("setSpectrumInversion()/getSpectrumInversion()",
                                     [this](bool &value) { return spectrometer_->getSpectrumInversion(value); },
                                     [this](bool value) { return spectrometer_->setSpectrumInversion(value); }, !inverted,
                                     std::equal_to<bool>());
        }

        std::vector<int> badPixels;
        if (reporter_.recordGet("getBadPixels()：读取原值", spectrometer_->getBadPixels(badPixels), badPixels))
        {
            // 协议中的0000表示空槽，选择非零像素号验证实际坏像素读写。
            const std::vector<int> testPixels = badPixels == std::vector<int>(1, 1) ? std::vector<int>(1, 2) : std::vector<int>(1, 1);
            testReadWritePair<std::vector<int>>("setBadPixels()/getBadPixels()",
                                                 [this](std::vector<int> &value) { return spectrometer_->getBadPixels(value); },
                                                 [this](const std::vector<int> &value) { return spectrometer_->setBadPixels(value); }, testPixels,
                                                 std::equal_to<std::vector<int>>());
        }
    }

    /** 验证浮点系数向量读写并保证恢复。 */
    template <typename Getter, typename Setter>
    void testDoubleVectorPair(const std::string &name, const Getter &getter, const Setter &setter)
    {
        std::vector<double> original;
        const terra_status_t status = getter(original);
        if (!reporter_.recordGet("get" + name + "()：读取原值", status, original))
        {
            return;
        }
        if (original.empty())
        {
            reporter_.recordCheck("get" + name + "()：原值非空", false,
                                  "expected=non-empty vector, actual=" + getValueText(original));
            return;
        }
        std::vector<double> testValue = original;
        testValue[0] += 0.125;
        testReadWritePair<std::vector<double>>("set" + name + "()/get" + name + "()", getter, setter, testValue, sameDoubleVector);
    }

    /** 验证整数系数向量读写并保证恢复。 */
    template <typename Getter, typename Setter>
    void testIntegerVectorPair(const std::string &name, const Getter &getter, const Setter &setter)
    {
        std::vector<int> original;
        const terra_status_t status = getter(original);
        if (!reporter_.recordGet("get" + name + "()：读取原值", status, original))
        {
            return;
        }
        if (original.empty())
        {
            reporter_.recordCheck("get" + name + "()：原值非空", false,
                                  "expected=non-empty vector, actual=" + getValueText(original));
            return;
        }
        std::vector<int> testValue = original;
        testValue[0] = makeTestInteger(testValue[0], 0, 9999);
        testReadWritePair<std::vector<int>>("set" + name + "()/get" + name + "()", getter, setter, testValue,
                                             std::equal_to<std::vector<int>>());
    }

    /** 验证CCD型号、频率和ADC位数读写并保证恢复。 */
    void testCcdParameters()
    {
        std::string ccdModel;
        if (reporter_.recordGet("getCCDModel()：读取原值", spectrometer_->getCCDModel(ccdModel), ccdModel))
        {
            testReadWritePair<std::string>("setCCDModel()/getCCDModel()",
                                           [this](std::string &value) { return spectrometer_->getCCDModel(value); },
                                           [this](const std::string &value) { return spectrometer_->setCCDModel(value); },
                                           makeTestString(ccdModel, "RAPICCD"), std::equal_to<std::string>());
        }

        std::string frequency;
        if (reporter_.recordGet("getCCDFrequency()：读取原值", spectrometer_->getCCDFrequency(frequency), frequency))
        {
            testReadWritePair<std::string>("setCCDFrequency()/getCCDFrequency()",
                                           [this](std::string &value) { return spectrometer_->getCCDFrequency(value); },
                                           [this](const std::string &value) { return spectrometer_->setCCDFrequency(value); },
                                           makeTestString(frequency, "250K"), std::equal_to<std::string>());
        }

        int adcBits = 0;
        if (reporter_.recordGet("getCCDAdcBits()：读取原值", spectrometer_->getCCDAdcBits(adcBits), adcBits))
        {
            const int testBits = adcBits == 16 ? 18 : 16;
            testReadWritePair<int>("setCCDAdcBits()/getCCDAdcBits()", [this](int &value) {
                return spectrometer_->getCCDAdcBits(value);
            }, [this](int value) { return spectrometer_->setCCDAdcBits(value); }, testBits, std::equal_to<int>());
        }
    }

    /** 验证原始命令透传：发送只读序列号命令，再读取透传响应。 */
    void testUniversalIo()
    {
        const std::vector<uint8_t> getSerialNumberCommand = {0x05, 0x00};
        const terra_status_t writeStatus = spectrometer_->universalWrite(getSerialNumberCommand);
        reporter_.recordStatus("universalWrite()：发送读取序列号命令", writeStatus);
        if (writeStatus == TERRA_OK)
        {
            std::vector<uint8_t> response;
            const terra_status_t readStatus = spectrometer_->universalRead(response);
            if (reporter_.recordStatus("universalRead()：读取序列号响应", readStatus))
            {
                reporter_.recordCheck("universalRead()：响应非空", !response.empty(),
                                      "expected=non-empty response, actual=" + getValueText(response));
            }
        }
    }

    /** 验证检测参数设置、单帧采集与五秒连续采集。 */
    void testAcquisitionParameters()
    {
        std::cout << "\n---- 设备检测参数类（不恢复） ----\n";
        reporter_.recordStatus("setAverageTimes(1)", spectrometer_->setAverageTimes(1));
        reporter_.recordStatus("setTriggerMode(0)", spectrometer_->setTriggerMode(0));

        double minimum = 0.0;
        double maximum = 0.0;
        const terra_status_t rangeStatus = spectrometer_->getMinMaxIntegrationTime(minimum, maximum);
        if (reporter_.recordGet("getMinMaxIntegrationTime()：获取检测积分时间范围", rangeStatus,
                                std::vector<double>{minimum, maximum}))
        {
            const double integrationTime = kAcquisitionIntegrationTimeMs;
            reporter_.recordStatus("setIntegrationTime()", spectrometer_->setIntegrationTime(integrationTime));
            double actualIntegrationTime = 0.0;
            reporter_.recordGet("getIntegrationTime()", spectrometer_->getIntegrationTime(actualIntegrationTime), actualIntegrationTime);
        }
        reporter_.recordStatus("setTriggerDelayEnable(false)", spectrometer_->setTriggerDelayEnable(false));
        reporter_.recordStatus("setLampEnable(false)", spectrometer_->setLampEnable(false));
        reporter_.recordStatus("setCcdTecEnable(false)", spectrometer_->setCcdTecEnable(false));
        reporter_.recordStatus("setCcdTecTemperature(25)", spectrometer_->setCcdTecTemperature(25));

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

        bool spectrumReady = false;
        reporter_.recordGet("isSpectrumReady()", spectrometer_->isSpectrumReady(spectrumReady), spectrumReady);

        std::vector<double> spectrum;
        reporter_.recordGet("getSpectrum()", spectrometer_->getSpectrum(spectrum), spectrum);

        std::atomic<int> callbackCount(0);
        const terra_status_t startStatus = spectrometer_->startSpectrumStreaming([&callbackCount](const std::vector<double> &) { ++callbackCount; });
        reporter_.recordStatus("startSpectrumStreaming()", startStatus);
        if (startStatus == TERRA_OK)
        {
            std::this_thread::sleep_for(std::chrono::seconds(kStreamDurationSeconds));
            reporter_.recordStatus("stopSpectrumStreaming()", spectrometer_->stopSpectrumStreaming());
            const int actualCallbackCount = callbackCount.load();
            reporter_.recordCheck("startSpectrumStreaming()：5秒内收到光谱回调", actualCallbackCount > 0,
                                  "expected=callback count greater than 0, actual=" + getValueText(actualCallbackCount));
        }
    }

#ifdef TERRA_INTERFACE_TEST_RAMAN
    /** 验证B7BP拉曼一体机接口，并在结束时强制关闭集成激光器。 */
    void testRamanAndLaserInterfaces()
    {
        std::cout << "\n---- 拉曼与激光器接口类 ----\n";
        auto *raman = dynamic_cast<terra::driver::IRaman *>(spectrometer_);
        reporter_.recordCheck("IRaman转换", raman != nullptr,
                              "expected=non-null IRaman, actual=" + std::string(raman ? "non-null" : "null"));
        if (!raman)
        {
            return;
        }

        int maxPower = 0;
        reporter_.recordGet("getMaxLaserPower()", raman->getMaxLaserPower(maxPower), maxPower);
        reporter_.recordStatus("setLaserAllEnabled(false)", raman->setLaserAllEnabled(false));
        reporter_.recordStatus("setLaserPowerEnabled(false)", raman->setLaserPowerEnabled(false));
        reporter_.recordStatus("stopLaserEmission()", raman->stopLaserEmission());
        reporter_.recordStatus("setLaserTecEnabled(false)", raman->setLaserTecEnabled(false));
        reporter_.recordStatus("setLaserPower(1)", raman->setLaserPower(1));
        reporter_.recordStatus("setLaserTecTemperature(25)", raman->setLaserTecTemperature(25));
        float tecTemperature = 0.0f;
        reporter_.recordGet("getLaserTecTemperature()", raman->getLaserTecTemperature(tecTemperature), tecTemperature);
        bool laserTecReady = false;
        reporter_.recordGet("isLaserTecReady()", raman->isLaserTecReady(laserTecReady), laserTecReady);
        int actualPower = 0;
        reporter_.recordGet("getLaserPower()", raman->getLaserPower(actualPower), actualPower);
        std::vector<uint8_t> laserStatus;
        reporter_.recordGet("getLaserStatus()", raman->getLaserStatus(laserStatus), laserStatus);

        reporter_.recordStatus("setRamanScanEnabled(true)", raman->setRamanScanEnabled(true));
        reporter_.recordStatus("setRamanScanEnabled(false)", raman->setRamanScanEnabled(false));
        double batteryTemperature = 0.0;
        reporter_.recordGet("getBatteryTemperature()", raman->getBatteryTemperature(batteryTemperature), batteryTemperature);
        std::array<uint8_t, 2> voltage{};
        const terra_status_t voltageStatus = raman->getBatteryVoltage(voltage);
        reporter_.recordGet("getBatteryVoltage()", voltageStatus, std::vector<uint8_t>(voltage.begin(), voltage.end()));
        std::array<uint8_t, 3> batteryInfo{};
        const terra_status_t batteryInfoStatus = raman->getBatteryInfo(batteryInfo);
        reporter_.recordGet("getBatteryInfo()", batteryInfoStatus, std::vector<uint8_t>(batteryInfo.begin(), batteryInfo.end()));
        std::array<uint8_t, 2> pmicStatus{};
        const terra_status_t pmicStatusResult = raman->getPmicRegisterStatus(pmicStatus);
        reporter_.recordGet("getPmicRegisterStatus()", pmicStatusResult, std::vector<uint8_t>(pmicStatus.begin(), pmicStatus.end()));
        bool pmicNormal = false;
        reporter_.recordGet("isPmicCommunicationNormal()", raman->isPmicCommunicationNormal(pmicNormal), pmicNormal);
        bool ccdTecReady = false;
        reporter_.recordGet("isCcdTecReady()", raman->isCcdTecReady(ccdTecReady), ccdTecReady);
        double gap = 0.0;
        reporter_.recordGet("getRamanShiftGap()", raman->getRamanShiftGap(gap), gap);
        reporter_.recordStatus("setRamanShiftGap(0)", raman->setRamanShiftGap(0));
        reporter_.recordStatus("setLaserAllEnabled(false) [测试结束安全关闭]", raman->setLaserAllEnabled(false));
    }
#endif

    // 记录SDK是否已初始化。
    bool initialized_;
    // 保存已扫描RAPI设备的句柄。
    terra_handle_t handle_;
    // 指向ISpectrometer接口，不拥有设备生命周期。
    terra::driver::ISpectrometer *spectrometer_;
    // 保存全部测试步骤的结果。
    TestReporter reporter_;
};

} // namespace

int main()
{
    configureConsoleEncoding();

    RAPIInterfaceTest test;
    const terra_status_t status = test.initialize();
    if (status != TERRA_OK)
    {
        std::cerr << "RAPI interface test initialization failed: " << status << '\n';
        test.shutdown();
        return 1;
    }
    const int result = test.run() == 0 ? 0 : 1;
    test.shutdown();
    return result;
}
