/**
 * @file test_b7bp_raman_acquisition.cpp
 * @brief 使用B7BP拉曼设备分别在400mW和10mW激光功率下采集光谱。
 */

#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

#include "terra/terra.h"
#include "drivers/raman/B7BPRaman.h"
#include "facade/HandleRegistry.h"
#include "core/LogicalDevice.h"

namespace
{
const double kIntegrationTimeMs = 1000.0;
const int kLaserPowerMw = 400;
const int kSecondLaserPowerMw = 5;
const int kMaxUsbDevices = 16;

/**
 * 执行一次B7BP拉曼采集，并在任一步骤失败时关闭激光和设备。
 */
class B7BPRamanAcquisitionTest
{
  public:
    /** 确保设备和激光在测试对象销毁时关闭。 */
    ~B7BPRamanAcquisitionTest()
    {
        shutdown();
    }

    /** 扫描USB设备并确认恰好找到一台B7BP拉曼一体机。 */
    terra_status_t connect()
    {
        terra_handle_t handles[kMaxUsbDevices] = {};
        int deviceCount = 0;
        initialized_ = true;
        const terra_status_t status = terra_connect_usb_devices(handles, &deviceCount, kMaxUsbDevices);
        if (status != TERRA_OK)
        {
            return status;
        }

        for (int index = 0; index < deviceCount; ++index)
        {
            const std::shared_ptr<terra::core::LogicalDevice> device =
                terra::facade::HandleRegistry::instance().get(handles[index]);
            terra::driver::B7BPRaman *candidate =
                device ? dynamic_cast<terra::driver::B7BPRaman *>(device->driver()) : nullptr;
            if (candidate)
            {
                if (raman_)
                {
                    std::cerr << "检测到多台B7BP设备，请仅连接一台后重试\n";
                    return TERRA_ERR_INVALID_PARAM;
                }
                raman_ = candidate;
                handle_ = handles[index];
            }
        }

        if (!raman_)
        {
            std::cerr << "未找到B7BP拉曼设备\n";
            return TERRA_ERR_DEVICE_NOT_FOUND;
        }
        std::cout << "已连接B7BP拉曼设备，句柄=" << handle_ << '\n';
        return TERRA_OK;
    }

    /** 配置采集参数，开启激光，采集光谱并执行安全关闭。 */
    terra_status_t run()
    {
        std::vector<double> wavelengths;
        terra_status_t status = runStep("读取波长轴", raman_->getWavelengths(wavelengths));
        if (status != TERRA_OK)
        {
            return status;
        }
        if (wavelengths.empty())
        {
            std::cerr << "波长轴为空\n";
            return TERRA_ERR_INVALID_RESPONSE;
        }

        std::vector<double> wavenumbers;
        status = runStep("读取波数轴", raman_->getWavenumbers(wavenumbers));
        if (status != TERRA_OK)
        {
            return status;
        }
        if (wavenumbers.empty())
        {
            std::cerr << "波数轴为空\n";
            return TERRA_ERR_INVALID_RESPONSE;
        }

        const std::pair<std::vector<double>::const_iterator, std::vector<double>::const_iterator> wavelengthRange =
            std::minmax_element(wavelengths.begin(), wavelengths.end());
        const std::pair<std::vector<double>::const_iterator, std::vector<double>::const_iterator> wavenumberRange =
            std::minmax_element(wavenumbers.begin(), wavenumbers.end());
        std::cout << "波长点数=" << wavelengths.size() << "，范围=[" << *wavelengthRange.first << ", "
                  << *wavelengthRange.second << "] nm\n";
        std::cout << "波数点数=" << wavenumbers.size() << "，范围=[" << *wavenumberRange.first << ", "
                  << *wavenumberRange.second << "] cm^-1\n";

        std::string fpga;
        raman_->getFpgaVersion(fpga);
        int maximumPowerMw = 0;
        status = raman_->getMaxLaserPower(maximumPowerMw);
        if (status != TERRA_OK || kLaserPowerMw > maximumPowerMw)
        {
            std::cerr << "设备最大激光功率不足400mW，状态码=" << status
                      << "，最大功率=" << maximumPowerMw << "mW\n";
            return status == TERRA_OK ? TERRA_ERR_INVALID_PARAM : status;
        }

        // 先关闭可能遗留的激光状态，再设置本次采集参数。
        status = runStep("关闭原有激光", raman_->setLaserAllEnabled(false));
        if (status != TERRA_OK)
        {
            return status;
        }
        status = runStep("设置积分时间1000ms", raman_->setIntegrationTime(kIntegrationTimeMs));
        if (status != TERRA_OK)
        {
            return status;
        }
        status = runStep("设置平均次数1", raman_->setAverageTimes(1));
        if (status != TERRA_OK)
        {
            return status;
        }
        status = runStep("设置自由运行触发", raman_->setTriggerMode(0));
        if (status != TERRA_OK)
        {
            return status;
        }
        // 在第一次状态检测和采集前开启激光器 TEC 制冷。
        status = runStep("开启激光器TEC制冷", raman_->setLaserTecEnabled(true));
        if (status != TERRA_OK)
        {
            return status;
        }
        status = startLaserAtPower(kLaserPowerMw, "第一轮");
        if (status != TERRA_OK)
        {
            return status;
        }
        status = acquireSpectrum("第一次采集光谱");
        if (status != TERRA_OK)
        {
            return status;
        }

        status = stopLaser("第一次采集后关闭激光");
        if (status != TERRA_OK)
        {
            return status;
        }
        std::cout << "两轮采集间隔3秒\n";
        std::this_thread::sleep_for(std::chrono::seconds(3));

        // 上一轮的总关闭命令可能关闭 TEC，第二轮采集前重新开启。
        status = runStep("重新开启激光器TEC制冷", raman_->setLaserTecEnabled(true));
        if (status != TERRA_OK)
        {
            return status;
        }
        status = startLaserAtPower(kSecondLaserPowerMw, "第二轮");
        if (status != TERRA_OK)
        {
            return status;
        }
        std::this_thread::sleep_for(std::chrono::seconds(3));
        return acquireSpectrum("第二次采集光谱");
    }

    /** 无论采集是否成功，都尝试停止发射并关闭激光和USB设备。 */
    terra_status_t shutdown()
    {
        terra_status_t result = TERRA_OK;
        if (raman_)
        {
            const terra_status_t emissionStatus = runStep("关闭激光发射", raman_->stopLaserEmission());
            if (result == TERRA_OK)
            {
                result = emissionStatus;
            }
            const terra_status_t powerStatus = runStep("关闭激光电源", raman_->setLaserAllEnabled(false));
            if (result == TERRA_OK)
            {
                result = powerStatus;
            }
            raman_ = nullptr;
            handle_ = TERRA_INVALID_HANDLE;
        }
        if (initialized_)
        {
            const terra_status_t closeStatus = runStep("关闭设备", terra_close_all_devices());
            if (result == TERRA_OK)
            {
                result = closeStatus;
            }
            const terra_status_t shutdownStatus = runStep("退出SDK", terra_shutdown());
            if (result == TERRA_OK)
            {
                result = shutdownStatus;
            }
            initialized_ = false;
        }
        return result;
    }

  private:
    /** 设置指定激光功率并开启电源及激光发射。 */
    terra_status_t startLaserAtPower(int powerMw, const char *roundName)
    {
        const std::string powerStep = std::string(roundName) + "设置激光功率" + std::to_string(powerMw) + "mW";
        terra_status_t status = runStep(powerStep.c_str(), raman_->setLaserPower(powerMw));
        if (status != TERRA_OK)
        {
            return status;
        }
        /*status = runStep("开启激光电源", raman_->setLaserAllEnabled(true));
        if (status != TERRA_OK)
        {
            return status;
        }*/
        return runStep("开启激光发射", raman_->startLaserEmission());
    }

    /** 停止激光发射并关闭激光电源。 */
    terra_status_t stopLaser(const char *stepName)
    {
        terra_status_t status = runStep(stepName, raman_->stopLaserEmission());
        if (status != TERRA_OK)
        {
            return status;
        }
        return runStep("关闭激光电源", raman_->setLaserAllEnabled(false));
    }

    /** 采集一次光谱并输出像素数和最大强度。 */
    terra_status_t acquireSpectrum(const char *stepName)
    {
        // 状态值只在查询成功时有效；通信失败时不把默认值误报为未就绪。
        bool tecReady = false;
        const terra_status_t tecStatus = raman_->isLaserTecReady(tecReady);
        std::cout << stepName << "前检测激光器TEC状态：status=" << tecStatus;
        if (tecStatus == TERRA_OK)
        {
            std::cout << "，ready=" << (tecReady ? 1 : 0) << '\n';
        }
        else
        {
            std::cout << "，ready=不可用\n";
            return tecStatus;
        }

        std::vector<double> spectrum;
        terra_status_t status = runStep(stepName, raman_->getSpectrum(spectrum));
        if (status != TERRA_OK)
        {
            return status;
        }
        if (spectrum.empty())
        {
            std::cerr << "采集结果为空\n";
            return TERRA_ERR_INVALID_RESPONSE;
        }

        std::cout << stepName << "：光谱像素数=" << spectrum.size()
                  << "，最大强度=" << *std::max_element(spectrum.begin(), spectrum.end()) << '\n';
        return TERRA_OK;
    }

    /** 输出步骤执行结果并原样返回状态码。 */
    terra_status_t runStep(const char *name, terra_status_t status) const
    {
        std::cout << (status == TERRA_OK ? "[PASS] " : "[FAIL] ")
                  << name << "，status=" << status << '\n';
        return status;
    }

    terra_handle_t handle_ = TERRA_INVALID_HANDLE; // 当前选中的B7BP设备句柄。
    terra::driver::B7BPRaman *raman_ = nullptr;    // 不拥有生命周期的B7BP驱动指针。
    bool initialized_ = false;                     // SDK连接流程是否已开始，用于保证退出时释放资源。
};

} // namespace

int main()
{
#ifdef _WIN32
    SetConsoleCP(CP_UTF8);
    SetConsoleOutputCP(CP_UTF8);
#endif

    B7BPRamanAcquisitionTest test;
    const terra_status_t connectStatus = test.connect();
    const terra_status_t runStatus = connectStatus == TERRA_OK ? test.run() : connectStatus;
    const terra_status_t shutdownStatus = test.shutdown();
    return runStatus == TERRA_OK && shutdownStatus == TERRA_OK ? 0 : 1;
}
