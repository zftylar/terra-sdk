#pragma once
#include <cstring>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>

// ✅ 补上这两个 include，所有类型都有了
#include "../../include/terra/terra_status.h"
#include "../../include/terra/terra_types.h"

namespace terra::facade
{
/**
 * SDK 全局上下文
 * 生命周期管理、设备管理
 */
class SdkContext
{
  public:
    // 自动初始化并连接当前已识别的全部 USB 设备。
    static terra_status_t connectUsbDevices(terra_handle_t *handles, int *count, int maxCount);
    static terra_status_t connectUsbDeviceAt(int bus, int address, const char *serial, terra_handle_t *handle);
    // 按物理端口路径连接，避免不同USB后端的临时地址不一致。
    static terra_status_t connectUsbDeviceByPort(int bus, const uint8_t *ports, int portCount, const char *serial, terra_handle_t *handle);
    // 按业务序列号连接单台 USB 设备，不依赖调用方的 USB 位置编号。
    static terra_status_t connectUsbDeviceBySerial(const char *serial, terra_handle_t *handle);
    // 设置进程级工厂模式；存在连接或连接任务时禁止切换。
    static terra_status_t setFactoryMode(bool enabled);
    static terra_status_t shutdown();
    static bool isInitialized();

    // 网口连接
    static terra_status_t connectNetDevice(const terra_net_param_t *param, terra_handle_t *h);

    /**
     * 自动初始化并连接QCAT TCP设备。
     * @param param TCP连接参数。
     * @param h 输出句柄。
     * @return 连接状态。
     */
    static terra_status_t connectTcpDevice(const terra_net_param_t *param, terra_handle_t *h);

    // 连接串口激光器。
    static terra_status_t connectSerialLaser(const terra_serial_laser_param_t *param, terra_handle_t *h);

    // 根据 SN 查找
    static terra_status_t findBySerial(const char *sn, terra_handle_t *h);

    // 关闭设备
    static terra_status_t closeDevice(terra_handle_t h);
    static terra_status_t closeAllDevices();

    static terra_status_t getDeviceInfo(terra_handle_t h, terra_device_info_t *info);
    static terra_status_t getCapabilities(terra_handle_t h, terra_capability_t *caps);

    // 禁止实例化（纯静态类）
    SdkContext() = delete;
    ~SdkContext() = delete;

  private:
    // 确保 SDK 全局资源已初始化，供各类连接接口内部调用。
    static terra_status_t ensureInitialized();
    // 扫描并打开 USB 设备；调用前必须已完成全局初始化。
    static terra_status_t scanAndOpenUsbDevices(terra_handle_t *handles, int *count, int maxCount,
                                               int bus = -1, int address = -1, const char *serial = nullptr,
                                               const uint8_t *ports = nullptr, int portCount = 0);
    // SDK是否已完成初始化，控制公共接口的可用性。
    static std::atomic<bool> initialized_;
    // SDK持有的libusb默认上下文是否已初始化，关闭所有USB设备后必须成对释放。
    static bool usbInitialized_;
    // 保护SDK全局初始化过程，避免多个连接线程重复初始化全局资源。
    static std::mutex initializationMutex_;
    // 协调正在连接的设备和全局退出，避免 libusb 上下文被提前释放。
    static std::mutex lifecycleMutex_;
    static std::condition_variable lifecycleCondition_;
    static bool shuttingDown_;
    static bool factoryMode_; // 后续 USB 和网口连接是否允许未配置设备。
    static terra_status_t lastShutdownStatus_; // 最近一次全局退出的结果，供并发等待方读取。
    static int activeConnections_;
    // 连接期间持有的生命周期票据，确保退出等待连接结束。
    class ConnectionGuard
    {
      public:
        ConnectionGuard();
        ~ConnectionGuard();
        bool acquired() const;
      private:
        bool acquired_;
    };
    // 串行化USB枚举和打开过程，保证重复连接同一设备时复用原句柄。
    static std::mutex usbConnectionMutex_;
};

} // namespace terra::facade
