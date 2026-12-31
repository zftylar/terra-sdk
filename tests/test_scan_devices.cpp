/**
 * test_scan_devices.cpp (public API only)
 *
 * 不再包含 src/facade/SdkContext.h
 * 只测试 SDK 对外接口（terra.h）里的扫描/生命周期/API行为
 */

#include <cstring>
#include <gtest/gtest.h>
#include <iomanip>
#include <iostream>

#include "../include/terra/terra_status.h"
#include "../include/terra/terra_types.h"

// ✅ 关键：只包含对外 API
#include "../include/terra/terra.h" // <-- 如果你的对外头文件不是这个路径/名字，请改这里

using std::cerr;
using std::cout;
#include <array>
#include <chrono>
#include <thread>
#include <vector>

#include "../src/drivers/spectrometer/usb/RAPISpectrometer.h"
#include "../src/facade/HandleRegistry.h"

// ─────────────────────────────────────────────────────────────────
// 简单断言（复用你原来的风格；不强依赖 gtest 宏）
// ─────────────────────────────────────────────────────────────────
static int g_failCount = 0;

/**
 * Tests all non-serial-number RAPI spectrometer commands on a scanned device.
 */
static void testRapiSpectrometerCommands(terra_handle_t handle);

/**
 * Tests the RAPI spectrometer commands exclusively through the public C API.
 */
static void testRapiSpectrometerCommandsViaCapi(terra_handle_t handle);

#define TEST_BEGIN(name)                                                                                                                             \
    do                                                                                                                                               \
    {                                                                                                                                                \
        std::cout << "\n[TEST] " << (name) << " ...\n";                                                                                              \
    } while (0)

#define EXPECT_EQ(expr, expected)                                                                                                                    \
    do                                                                                                                                               \
    {                                                                                                                                                \
        auto _val = (expr);                                                                                                                          \
        if (_val != (expected))                                                                                                                      \
        {                                                                                                                                            \
            std::cerr << "  FAIL  " << #expr << "  expected=" << (expected) << "  actual=" << _val << "  (" << __FILE__ << ":" << __LINE__ << ")\n"; \
            g_failCount++;                                                                                                                           \
        }                                                                                                                                            \
        else                                                                                                                                         \
        {                                                                                                                                            \
            std::cout << "  PASS  " << #expr << "\n";                                                                                                \
        }                                                                                                                                            \
    } while (0)

#define EXPECT_TRUE(expr) EXPECT_EQ(!!(expr), true)
#define EXPECT_FALSE(expr) EXPECT_EQ(!!(expr), false)

/**
 * 在命令测试前备份设备校准参数，并在离开测试作用域时自动恢复。
 *
 * 任意一项备份失败时禁止执行写入测试，避免无法恢复设备原始参数。

 */
class DeviceCalibrationGuard
{
  public:
    // 从设备读取全部会被当前测试修改的校准参数。
    explicit DeviceCalibrationGuard(terra_handle_t handle) : driver_(nullptr), nonlinearOrder_(0), complete_(false)
    {
        const std::shared_ptr<terra::core::LogicalDevice> logicalDevice = terra::facade::HandleRegistry::instance().get(handle);
        driver_ = logicalDevice ? dynamic_cast<terra::driver::ISpectrometer *>(logicalDevice->driver()) : nullptr;
        if (!driver_)
        {
            reportFailure("get spectrometer driver for calibration backup", TERRA_ERR_NOT_SUPPORTED);
            return;
        }

        complete_ = backup("wavelength coefficients", driver_->getWavelengthCalibrationCoefficient(wavelengthCoefficients_));
        complete_ = backup("nonlinear coefficients", driver_->getNonlinearCalibrationCoefficient(nonlinearCoefficients_)) && complete_;
        complete_ = backup("nonlinear order", driver_->getNonlinearCalibrationOrder(nonlinearOrder_)) && complete_;
        complete_ = backup("Raman-shift coefficients", driver_->getRamanShiftCalibrationCoefficient(ramanShiftCoefficients_)) && complete_;
        complete_ = backup("Y-axis coefficients", driver_->getYAxisCalibrationCoefficient(yAxisCoefficients_)) && complete_;
        complete_ = backup("laser-power coefficients", driver_->getLaserPowerCalibrationCoefficient(laserPowerCoefficients_)) && complete_;
        complete_ = backup("bad pixels", driver_->getBadPixels(badPixels_)) && complete_;
    }

    // 测试结束时恢复备份成功的全部设备校准参数。
    ~DeviceCalibrationGuard()
    {
        if (!driver_ || !complete_)
        {
            return;
        }

        restore("wavelength coefficients", driver_->setWavelengthCalibrationCoefficient(wavelengthCoefficients_));
        restore("nonlinear coefficients", driver_->setNonlinearCalibrationCoefficient(nonlinearCoefficients_));
        restore("nonlinear order", driver_->setNonlinearCalibrationOrder(nonlinearOrder_));
        restore("Raman-shift coefficients", driver_->setRamanShiftCalibrationCoefficient(ramanShiftCoefficients_));
        restore("Y-axis coefficients", driver_->setYAxisCalibrationCoefficient(yAxisCoefficients_));
        restore("laser-power coefficients", driver_->setLaserPowerCalibrationCoefficient(laserPowerCoefficients_));
        restore("bad pixels", driver_->setBadPixels(badPixels_));
    }

    // 返回全部校准参数是否已经成功备份。
    bool complete() const
    {
        return complete_;
    }

  private:
    // 记录单项备份结果，并输出失败原因。
    bool backup(const char *name, terra_status_t status)
    {
        if (status == TERRA_OK)
        {
            std::cout << "  BACKUP  " << name << "\n";
            return true;
        }
        reportFailure(name, status);
        return false;
    }

    // 检查单项恢复结果，恢复失败会计入测试失败数。
    void restore(const char *name, terra_status_t status)
    {
        if (status == TERRA_OK)
        {
            std::cout << "  RESTORE " << name << "\n";
            return;
        }
        std::cerr << "  FAIL  restore " << name << "  actual=" << status << "\n";
        ++g_failCount;
    }

    // 输出备份失败信息并计入测试失败数。
    void reportFailure(const char *name, terra_status_t status)
    {
        std::cerr << "  FAIL  backup " << name << "  actual=" << status << "\n";
        ++g_failCount;
    }

    // 指向设备的光谱仪接口，不拥有其生命周期。
    terra::driver::ISpectrometer *driver_;
    // 备份设备波长校准系数。
    std::vector<double> wavelengthCoefficients_;
    // 备份设备非线性校准系数。
    std::vector<double> nonlinearCoefficients_;
    // 备份设备非线性校准阶数。
    int nonlinearOrder_;
    // 备份设备拉曼位移校准系数。
    std::vector<double> ramanShiftCoefficients_;
    // 备份设备Y轴校准系数。
    std::vector<double> yAxisCoefficients_;
    // 备份设备激光功率校准系数。
    std::vector<int> laserPowerCoefficients_;
    // 备份设备坏像素位置。
    std::vector<int> badPixels_;
    // 标记所有校准参数是否均已成功备份。
    bool complete_;
};

// ─────────────────────────────────────────────────────────────────
// 设备信息打印
// ─────────────────────────────────────────────────────────────────
static void printDeviceInfo(terra_handle_t h, const terra_device_info_t &info)
{
    std::cout << "  handle          = " << h << "\n"
              << "  serial_number   = " << info.serial_number << "\n"
              << "  firmware_ver    = " << info.firmware_version << "\n"
              << "  device_type     = " << info.type << "\n"
              << "  pixel_count     = " << info.pixel_count << "\n"
              << "  adc_bits        = " << info.adc_bits << "\n";
}

// ─────────────────────────────────────────────────────────────────
// 你需要把下面 terra_* 函数名/签名，改成 terra.h 里的真实声明
// （我先按“常见命名”写一份映射）
// ─────────────────────────────────────────────────────────────────
/*
  可能的映射（请按 terra.h 实际函数名替换）：
    SdkContext::shutdown()      -> terra_shutdown()
    SdkContext::isInitialized() -> terra_is_initialized() 或 terra_initialized()

    SdkContext::connectUsbDevices() -> terra_connect_usb_devices(handles, &count, maxCount)
    SdkContext::getDeviceInfo()-> terra_get_device_info(handle, &info)
    SdkContext::getCapabilities()-> terra_get_capabilities(handle, &caps)

    SdkContext::findBySerial() -> terra_find_by_serial(sn, &handle)
    SdkContext::closeDevice()  -> terra_close_device(handle)
    SdkContext::closeAllDevices()-> terra_close_all_devices()

    SdkContext::connectNetDevice()-> terra_connect_net_device(...)
*/

// ========== TC-01: 自动初始化 ==========
static void tc01_NotInitialized()
{
    TEST_BEGIN("TC-01  USB connection automatically initializes SDK");

    terra_shutdown(); // 即使未 init，也要求幂等/安全（看你 SDK 定义）

    terra_handle_t handles[16] = {};
    int count = 0;
    EXPECT_EQ(terra_connect_usb_devices(handles, &count, 16), TERRA_OK);

    terra_device_info_t info{};
    EXPECT_EQ(terra_get_device_info(1, &info), TERRA_ERR_INVALID_HANDLE);

    terra_capability_t caps{};
    EXPECT_EQ(terra_get_capabilities(1, &caps), TERRA_ERR_INVALID_HANDLE);

    EXPECT_EQ(terra_close_device(1), TERRA_ERR_INVALID_HANDLE);

    terra_handle_t found = 0;
    EXPECT_EQ(terra_find_by_serial("SN0000", &found), TERRA_ERR_DEVICE_NOT_FOUND);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-02: 生命周期 ==========
static void tc02_Lifecycle()
{
    TEST_BEGIN("TC-02  Lifecycle: connect USB → shutdown");

    terra_handle_t handles[16] = {};
    int count = 0;

    EXPECT_EQ(terra_connect_usb_devices(handles, &count, 16), TERRA_OK);
    EXPECT_TRUE(count > 0);
    if (count > 0)
    {
        terra_device_type_t deviceType = TERRA_DEV_UNKNOWN;
        EXPECT_EQ(terra_get_device_type(handles[0], &deviceType), TERRA_OK);
        EXPECT_TRUE(deviceType != TERRA_DEV_UNKNOWN);

        uint16_t vendorId = 0;
        uint16_t productId = 0;
        EXPECT_EQ(terra_get_vid(handles[0], &vendorId), TERRA_OK);
        EXPECT_EQ(terra_get_pid(handles[0], &productId), TERRA_OK);
        EXPECT_TRUE(vendorId != 0);
        EXPECT_TRUE(productId != 0);
        std::cout << "  vid=0x" << std::hex << vendorId << ", pid=0x" << productId << std::dec << "\n";

        // 保护对象先完成参数备份，作用域结束时自动恢复设备原始参数。
        DeviceCalibrationGuard calibrationGuard(handles[0]);
        if (calibrationGuard.complete())
        {
            testRapiSpectrometerCommands(handles[0]);
            testRapiSpectrometerCommandsViaCapi(handles[0]);
        }
        else
        {
            std::cerr << "  SKIP  command writes because calibration backup failed\n";
        }
    }

    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-03: 参数校验 ==========
static void tc03_InvalidParams()
{
    TEST_BEGIN("TC-03  Invalid parameter checks");

    terra_handle_t handles[16] = {};
    int count = 0;

    EXPECT_EQ(terra_connect_usb_devices(nullptr, &count, 16), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_connect_usb_devices(handles, nullptr, 16), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_connect_usb_devices(handles, &count, 0), TERRA_ERR_INVALID_PARAM);

    EXPECT_EQ(terra_get_device_info(1, nullptr), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_get_device_type(1, nullptr), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_get_capabilities(1, nullptr), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_get_vid(1, nullptr), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_get_pid(1, nullptr), TERRA_ERR_INVALID_PARAM);

    terra_handle_t found = 0;
    EXPECT_EQ(terra_find_by_serial(nullptr, &found), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_find_by_serial("SN0000", nullptr), TERRA_ERR_INVALID_PARAM);

    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-04: connectUsbDevices（需要真实硬件/否则 count=0 会跳过） ==========
static void tc04_ScanDevices()
{
    TEST_BEGIN("TC-04  connectUsbDevices — enumerate & register devices");

    constexpr int kMaxDev = 16;
    terra_handle_t handles[kMaxDev] = {};
    int count = 0;

    terra_status_t ret = terra_connect_usb_devices(handles, &count, kMaxDev);
    EXPECT_EQ(ret, TERRA_OK);

    std::cout << "  found " << count << " device(s)\n";

    if (count == 0)
    {
        std::cout << "  [SKIP] No device connected, skipping device tests\n";
        terra_shutdown();
        return;
    }

    for (int i = 0; i < count; ++i)
    {
        std::cout << "  handle[" << i << "] = " << handles[i] << "\n";
        EXPECT_TRUE(handles[i] != 0);
    }

    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-05: getDeviceInfo ==========
static void tc05_GetDeviceInfo()
{
    TEST_BEGIN("TC-05  getDeviceInfo — validate returned fields");

    constexpr int kMaxDev = 16;
    terra_handle_t handles[kMaxDev] = {};
    int count = 0;
    terra_connect_usb_devices(handles, &count, kMaxDev);

    if (count == 0)
    {
        std::cout << "  [SKIP] No device connected\n";
        terra_shutdown();
        return;
    }

    for (int i = 0; i < count; ++i)
    {
        terra_device_info_t info{};
        EXPECT_EQ(terra_get_device_info(handles[i], &info), TERRA_OK);
        printDeviceInfo(handles[i], info);

        EXPECT_TRUE(std::strlen(info.serial_number) > 0);
        EXPECT_TRUE(info.pixel_count > 0);

        uint16_t vendorId = 0;
        uint16_t productId = 0;
        EXPECT_EQ(terra_get_vid(handles[i], &vendorId), TERRA_OK);
        EXPECT_EQ(terra_get_pid(handles[i], &productId), TERRA_OK);
        EXPECT_TRUE(vendorId != 0);
        EXPECT_TRUE(productId != 0);
        std::cout << "  vid=0x" << std::hex << vendorId << ", pid=0x" << productId << std::dec << "\n";
    }

    terra_device_info_t info{};
    EXPECT_EQ(terra_get_device_info(0xFFFF, &info), TERRA_ERR_INVALID_HANDLE);

    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-06: getCapabilities ==========
static void tc06_GetCapabilities()
{
    TEST_BEGIN("TC-06  getCapabilities — validate returned fields");

    constexpr int kMaxDev = 16;
    terra_handle_t handles[kMaxDev] = {};
    int count = 0;
    terra_connect_usb_devices(handles, &count, kMaxDev);

    if (count == 0)
    {
        std::cout << "  [SKIP] No device connected\n";
        terra_shutdown();
        return;
    }

    for (int i = 0; i < count; ++i)
    {
        terra_capability_t caps{};
        EXPECT_EQ(terra_get_capabilities(handles[i], &caps), TERRA_OK);
    }

    terra_capability_t caps{};
    EXPECT_EQ(terra_get_capabilities(0xFFFF, &caps), TERRA_ERR_INVALID_HANDLE);

    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-07: findBySerial ==========
static void tc07_FindBySerial()
{
    TEST_BEGIN("TC-07  findBySerial — find registered device by SN");

    constexpr int kMaxDev = 16;
    terra_handle_t handles[kMaxDev] = {};
    int count = 0;
    terra_connect_usb_devices(handles, &count, kMaxDev);

    if (count == 0)
    {
        std::cout << "  [SKIP] No device connected\n";
        terra_shutdown();
        return;
    }

    for (int i = 0; i < count; ++i)
    {
        terra_device_info_t info{};
        terra_get_device_info(handles[i], &info);

        terra_handle_t found = 0;
        EXPECT_EQ(terra_find_by_serial(info.serial_number, &found), TERRA_OK);
        EXPECT_EQ(found, handles[i]);

        std::cout << "  serial=" << info.serial_number << "  handle=" << found << "\n";
    }

    terra_handle_t notFound = 0;
    EXPECT_EQ(terra_find_by_serial("XXXX_NOT_EXIST", &notFound), TERRA_ERR_DEVICE_NOT_FOUND);

    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-08: closeDevice / closeAllDevices ==========
static void tc08_CloseDevice()
{
    TEST_BEGIN("TC-08  closeDevice & closeAllDevices");

    constexpr int kMaxDev = 16;
    terra_handle_t handles[kMaxDev] = {};
    int count = 0;
    terra_connect_usb_devices(handles, &count, kMaxDev);

    if (count == 0)
    {
        std::cout << "  [SKIP] No device connected\n";
        terra_shutdown();
        return;
    }

    EXPECT_EQ(terra_close_device(handles[0]), TERRA_OK);
    EXPECT_EQ(terra_close_device(handles[0]), TERRA_ERR_INVALID_HANDLE);

    terra_device_info_t info{};
    EXPECT_EQ(terra_get_device_info(handles[0], &info), TERRA_ERR_INVALID_HANDLE);

    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);
    EXPECT_EQ(terra_close_all_devices(), TERRA_OK);

    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

// ========== TC-09: connectNetDevice（你原来期望 NOT_SUPPORTED） ==========
static void tc09_ConnectNetDevice()
{
    TEST_BEGIN("TC-09  connectNetDevice returns TERRA_ERR_NOT_SUPPORTED");

    terra_net_param_t param{};
    terra_handle_t h = 0;

    EXPECT_EQ(terra_connect_net_device(&param, &h), TERRA_ERR_NOT_SUPPORTED);

    EXPECT_EQ(terra_connect_net_device(nullptr, &h), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_connect_net_device(&param, nullptr), TERRA_ERR_INVALID_PARAM);

    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}

int main(int argc, char **argv)
{
    /*tc01_NotInitialized();
    tc02_Lifecycle();
    tc03_InvalidParams();
    tc04_ScanDevices();
    tc05_GetDeviceInfo();
    tc06_GetCapabilities();
    tc07_FindBySerial();
    tc08_CloseDevice();
    tc09_ConnectNetDevice();*/

    ::testing::InitGoogleTest(&argc, argv);

    // gtest discovery/list 阶段只需要“列出用例”，不要跑 tc02 扫描
    if (::testing::GTEST_FLAG(list_tests))
    {
        return 0;
    }

    tc02_Lifecycle();
    return g_failCount == 0 ? 0 : 1;
}

/**
 * Exercises the RAPI USB command methods after public device discovery.
 * Configuration writes use the values shown in the supplied device screenshot.
 */
static void testRapiSpectrometerCommands(terra_handle_t handle)
{
    auto logicalDevice = terra::facade::HandleRegistry::instance().get(handle);
    EXPECT_TRUE(logicalDevice != nullptr);
    if (!logicalDevice)
    {
        return;
    }

    auto *driver = dynamic_cast<terra::driver::RAPISpectrometer *>(logicalDevice->driver());
    EXPECT_TRUE(driver != nullptr);
    if (!driver)
    {
        return;
    }

    std::string text;
    EXPECT_EQ(driver->setFirmwareVersion("3.0.0-1.5.0"), TERRA_OK);
    EXPECT_EQ(driver->getFirmwareVersion(text), TERRA_OK);
    std::cout << "  firmware=" << text << "\n";
    EXPECT_EQ(driver->getFpgaVersion(text), TERRA_OK);
    std::cout << "  fpga=" << text << "\n";

    EXPECT_EQ(driver->setMotherboardPower(true), TERRA_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    bool flag = false;
    EXPECT_EQ(driver->getMotherboardPowerState(flag), TERRA_OK);
    std::cout << "  motherboard_on=" << flag << "\n";

    EXPECT_EQ(driver->setIntegrationTime(100.0), TERRA_OK);
    double numericValue = 0.0;
    EXPECT_EQ(driver->getIntegrationTime(numericValue), TERRA_OK);
    std::cout << "  integration_time=" << numericValue << " ms\n";
    EXPECT_EQ(driver->setAverageTimes(1), TERRA_OK);
    EXPECT_EQ(driver->setTriggerMode(0), TERRA_OK);

    const std::vector<double> wavelengthCoeffs{796.14876870064, -0.0245749195003, 0.00014046377222, -3.728076147E-08};
    EXPECT_EQ(driver->setWavelengthCalibrationCoefficient(wavelengthCoeffs), TERRA_OK);
    std::vector<double> doubleValues;
    EXPECT_EQ(driver->getWavelengthCalibrationCoefficient(doubleValues), TERRA_OK);
    std::cout << "  wavelength_coeff_count=" << doubleValues.size() << "\n";

    const std::vector<double> nonlinearCoeffs{1, 1, 0, 0, 0, 0, 0, 0};
    EXPECT_EQ(driver->setNonlinearCalibrationCoefficient(nonlinearCoeffs), TERRA_OK);
    doubleValues.clear();
    EXPECT_EQ(driver->getNonlinearCalibrationCoefficient(doubleValues), TERRA_OK);
    EXPECT_EQ(driver->setNonlinearCalibrationOrder(7), TERRA_OK);
    int intValue = 0;
    EXPECT_EQ(driver->getNonlinearCalibrationOrder(intValue), TERRA_OK);
    std::cout << "  nonlinear_order=" << intValue << "\n";

    const std::vector<double> ramanCoeffs{55.3285097822381, 5.59729206721932, -0.0041039395084, 1.4327644181E-06};
    EXPECT_EQ(driver->setRamanShiftCalibrationCoefficient(ramanCoeffs), TERRA_OK);
    doubleValues.clear();
    EXPECT_EQ(driver->getRamanShiftCalibrationCoefficient(doubleValues), TERRA_OK);

    const std::vector<double> yAxisCoeffs{1, 0, 0, 0, 0, 0};
    EXPECT_EQ(driver->setYAxisCalibrationCoefficient(yAxisCoeffs), TERRA_OK);
    doubleValues.clear();
    EXPECT_EQ(driver->getYAxisCalibrationCoefficient(doubleValues), TERRA_OK);

    const std::vector<int> laserPowerCoeffs{0, 0, 0, 0};
    EXPECT_EQ(driver->setLaserPowerCalibrationCoefficient(laserPowerCoeffs), TERRA_OK);
    std::vector<int> intValues;
    EXPECT_EQ(driver->getLaserPowerCalibrationCoefficient(intValues), TERRA_OK);

    EXPECT_EQ(driver->setBadPixels({0}), TERRA_OK);
    intValues.clear();
    EXPECT_EQ(driver->getBadPixels(intValues), TERRA_OK);

    std::string excitationWavelengths;
    EXPECT_EQ(driver->setExcitedWaveLength("785,830"), TERRA_OK);
    EXPECT_EQ(driver->getExcitedWaveLength(excitationWavelengths), TERRA_OK);
    std::cout << "  excitation_wavelength=" << excitationWavelengths << " nm\n";

    EXPECT_EQ(driver->setSlit("SLIT25"), TERRA_OK);
    EXPECT_EQ(driver->getSlit(text), TERRA_OK);
    std::cout << "  slit=" << text << "\n";

    EXPECT_EQ(driver->setSupportMotherboardControl(false), TERRA_OK);
    EXPECT_EQ(driver->isSupportMotherboardControl(flag), TERRA_OK);
    std::cout << "  supports_motherboard_control=" << flag << "\n";

    EXPECT_EQ(driver->setTriggerDelayEnable(true), TERRA_OK);
    EXPECT_EQ(driver->setTriggerDelayTime(1.0), TERRA_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(driver->getTriggerDelayTime(numericValue), TERRA_OK);
    EXPECT_EQ(driver->setTriggerDelayEnable(false), TERRA_OK);

    EXPECT_EQ(driver->setLampEnable(true), TERRA_OK);
    EXPECT_EQ(driver->setLampDelayTime(1.0), TERRA_OK);
    EXPECT_EQ(driver->getLampDelayTime(numericValue), TERRA_OK);
    EXPECT_EQ(driver->setLampInterval(1.0), TERRA_OK);
    EXPECT_EQ(driver->getLampInterval(numericValue), TERRA_OK);
    EXPECT_EQ(driver->setLampWidth(1.0), TERRA_OK);
    EXPECT_EQ(driver->getLampWidth(numericValue), TERRA_OK);
    EXPECT_EQ(driver->setLampEnable(false), TERRA_OK);

    EXPECT_EQ(driver->setCcdTecEnable(true), TERRA_OK);
    EXPECT_EQ(driver->setCcdTecTemperature(-10), TERRA_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::vector<uint8_t> byteValues;
    EXPECT_EQ(driver->getCcdTecState(byteValues), TERRA_OK);
    EXPECT_EQ(driver->setCcdTecEnable(false), TERRA_OK);

    EXPECT_EQ(driver->setCCDModel("G11620-512SA"), TERRA_OK);
    EXPECT_EQ(driver->getCCDModel(text), TERRA_OK);
    std::cout << "  ccd_model=" << text << "\n";
    EXPECT_EQ(driver->setCCDFrequency("250K"), TERRA_OK);
    EXPECT_EQ(driver->getCCDFrequency(text), TERRA_OK);
    std::cout << "  ccd_frequency=" << text << "\n";
    EXPECT_EQ(driver->setCCDAdcBits(16), TERRA_OK);
    EXPECT_EQ(driver->getCCDAdcBits(intValue), TERRA_OK);
    std::cout << "  ccd_adc_bits=" << intValue << "\n";

    EXPECT_EQ(driver->setSpectrumInversion(false), TERRA_OK);
    EXPECT_EQ(driver->getSpectrumInversion(flag), TERRA_OK);

    EXPECT_EQ(driver->universalWrite(std::vector<uint8_t>(16, 0)), TERRA_OK);
    byteValues.clear();
    EXPECT_EQ(driver->universalRead(byteValues), TERRA_OK);

    std::vector<double> spectrum;
    EXPECT_EQ(driver->getSpectrum(spectrum), TERRA_OK);
    std::cout << "  spectrum_pixels=" << spectrum.size() << "\n";

    EXPECT_EQ(driver->setMotherboardPower(false), TERRA_OK);
}

/**
 * Exercises the same non-serial-number command set through terra.h only.
 */
static void testRapiSpectrometerCommandsViaCapi(terra_handle_t handle)
{
    TEST_BEGIN("RAPI spectrometer commands through terra.h");

    EXPECT_EQ(terra_spectrometer_set_motherboard_power(handle, 1), TERRA_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    int intValue = 0;
    EXPECT_EQ(terra_spectrometer_get_motherboard_power_state(handle, &intValue), TERRA_OK);
    std::cout << "  motherboard_on=" << intValue << "\n";

    char text[32]{};
    EXPECT_EQ(terra_set_firmware_version(handle, "3.0.0-1.5.0"), TERRA_OK);
    EXPECT_EQ(terra_get_firmware_version(handle, text), TERRA_OK);
    std::cout << "  firmware=" << text << "\n";
    std::memset(text, 0, sizeof(text));
    EXPECT_EQ(terra_get_fpga_version(handle, text), TERRA_OK);
    std::cout << "  fpga=" << text << "\n";

    EXPECT_EQ(terra_set_integration_time(handle, 100.0), TERRA_OK);
    double numericValue = 0.0;
    EXPECT_EQ(terra_get_integration_time(handle, &numericValue), TERRA_OK);
    std::cout << "  integration_time=" << numericValue << " ms\n";
    EXPECT_EQ(terra_spectrometer_set_average_count(handle, 1), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_trigger_mode(handle, 0), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_frame_buffer_count(handle, 1), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_clear_frame_buffer(handle), TERRA_OK);

    terra_device_info_t info{};
    EXPECT_EQ(terra_get_device_info(handle, &info), TERRA_OK);
    std::vector<double> spectrum(static_cast<size_t>(info.pixel_count));
    int spectrumLength = static_cast<int>(spectrum.size());
    EXPECT_EQ(terra_get_spectrum(handle, spectrum.data(), &spectrumLength, nullptr), TERRA_OK);
    std::cout << "  spectrum_pixels=" << spectrumLength << "\n";

    const double wavelengthCoeffs[]{796.14876870064, -0.0245749195003, 0.00014046377222, -3.728076147E-08};
    EXPECT_EQ(terra_calib_set_wavelength(handle, wavelengthCoeffs, 4), TERRA_OK);
    double doubleValues[8]{};
    int valueCount = 8;
    EXPECT_EQ(terra_calib_get_wavelength(handle, doubleValues, &valueCount), TERRA_OK);
    std::cout << "  wavelength_coeff_count=" << valueCount << "\n";

    const double nonlinearCoeffs[]{1, 1, 0, 0, 0, 0, 0, 0};
    EXPECT_EQ(terra_calib_set_nonlinear(handle, nonlinearCoeffs, 8), TERRA_OK);
    valueCount = 8;
    EXPECT_EQ(terra_calib_get_nonlinear(handle, doubleValues, &valueCount), TERRA_OK);
    EXPECT_EQ(terra_calib_set_nonlinear_order(handle, 7), TERRA_OK);
    EXPECT_EQ(terra_calib_get_nonlinear_order(handle, &intValue), TERRA_OK);
    std::cout << "  nonlinear_order=" << intValue << "\n";

    const double ramanCoeffs[]{55.3285097822381, 5.59729206721932, -0.0041039395084, 1.4327644181E-06};
    EXPECT_EQ(terra_calib_set_raman_shift(handle, ramanCoeffs, 4), TERRA_OK);
    valueCount = 8;
    EXPECT_EQ(terra_calib_get_raman_shift(handle, doubleValues, &valueCount), TERRA_OK);

    const double yAxisCoeffs[]{1, 0, 0, 0, 0, 0};
    EXPECT_EQ(terra_calib_set_y_axis(handle, yAxisCoeffs, 6), TERRA_OK);
    valueCount = 8;
    EXPECT_EQ(terra_calib_get_y_axis(handle, doubleValues, &valueCount), TERRA_OK);

    const int32_t laserPowerCoeffs[]{0, 0, 0, 0};
    EXPECT_EQ(terra_set_laser_power_calibration(handle, laserPowerCoeffs, 4), TERRA_OK);
    int32_t intValues[4]{};
    valueCount = 4;
    EXPECT_EQ(terra_get_laser_power_calibration(handle, intValues, &valueCount), TERRA_OK);

    const int32_t badPixels[]{0};
    EXPECT_EQ(terra_calib_set_bad_pixels(handle, badPixels, 1), TERRA_OK);
    valueCount = 4;
    EXPECT_EQ(terra_calib_get_bad_pixels(handle, intValues, &valueCount), TERRA_OK);

    int excitationWavelength = 0;
    EXPECT_EQ(terra_set_excitation_wavelength(handle, "785,830"), TERRA_OK);
    EXPECT_EQ(terra_get_excitation_wavelength(handle, &excitationWavelength), TERRA_OK);
    EXPECT_EQ(excitationWavelength, 785);
    std::cout << "  excitation_wavelength=" << excitationWavelength << " nm\n";

    EXPECT_EQ(terra_spectrometer_set_slit(handle, "SLIT25"), TERRA_OK);
    std::memset(text, 0, sizeof(text));
    EXPECT_EQ(terra_spectrometer_get_slit(handle, text, sizeof(text)), TERRA_OK);
    std::cout << "  slit=" << text << "\n";

    EXPECT_EQ(terra_spectrometer_set_motherboard_control_support(handle, 0), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_get_motherboard_control_support(handle, &intValue), TERRA_OK);
    std::cout << "  supports_motherboard_control=" << intValue << "\n";

    EXPECT_EQ(terra_spectrometer_set_trigger_delay_enabled(handle, 1), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_trigger_delay(handle, 1.0), TERRA_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(terra_spectrometer_get_trigger_delay(handle, &numericValue), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_trigger_delay_enabled(handle, 0), TERRA_OK);

    EXPECT_EQ(terra_spectrometer_set_lamp_enabled(handle, 1), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_lamp_delay(handle, 1.0), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_get_lamp_delay(handle, &numericValue), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_lamp_interval(handle, 1.0), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_get_lamp_interval(handle, &numericValue), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_lamp_width(handle, 1.0), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_get_lamp_width(handle, &numericValue), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_lamp_enabled(handle, 0), TERRA_OK);

    EXPECT_EQ(terra_spectrometer_set_ccd_tec_enabled(handle, 1), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_ccd_tec_temperature(handle, -10), TERRA_OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    uint8_t byteValues[16]{};
    valueCount = 16;
    EXPECT_EQ(terra_spectrometer_get_ccd_tec_state(handle, byteValues, &valueCount), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_set_ccd_tec_enabled(handle, 0), TERRA_OK);

    EXPECT_EQ(terra_spectrometer_set_ccd_model(handle, "G11620-512SA"), TERRA_OK);
    std::memset(text, 0, sizeof(text));
    EXPECT_EQ(terra_spectrometer_get_ccd_model(handle, text, sizeof(text)), TERRA_OK);
    std::cout << "  ccd_model=" << text << "\n";
    EXPECT_EQ(terra_spectrometer_set_ccd_frequency(handle, "250K"), TERRA_OK);
    std::memset(text, 0, sizeof(text));
    EXPECT_EQ(terra_spectrometer_get_ccd_frequency(handle, text, sizeof(text)), TERRA_OK);
    std::cout << "  ccd_frequency=" << text << "\n";
    EXPECT_EQ(terra_spectrometer_set_ccd_adc_bits(handle, 16), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_get_ccd_adc_bits(handle, &intValue), TERRA_OK);
    std::cout << "  ccd_adc_bits=" << intValue << "\n";

    EXPECT_EQ(terra_spectrometer_set_spectrum_inversion(handle, 0), TERRA_OK);
    EXPECT_EQ(terra_spectrometer_get_spectrum_inversion(handle, &intValue), TERRA_OK);

    std::memset(byteValues, 0, sizeof(byteValues));
    EXPECT_EQ(terra_spectrometer_write_user_data(handle, byteValues, 16), TERRA_OK);
    valueCount = 16;
    EXPECT_EQ(terra_spectrometer_read_user_data(handle, byteValues, &valueCount), TERRA_OK);

    EXPECT_EQ(terra_spectrometer_set_motherboard_power(handle, 0), TERRA_OK);
}
