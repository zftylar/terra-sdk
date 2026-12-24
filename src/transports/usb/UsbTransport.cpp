// UsbTransport.cpp
#include "UsbTransport.h"
#include "../../utils/Logger.h"
#include "../../utils/SleepTuner.h"
#include <algorithm>
#include <chrono>
#include <climits> // for INT_MAX
#include <iostream>
#include <string>
#include <thread>

namespace terra::transport
{
namespace
{
const uint8_t COMMAND_CHECK_REQUEST = 0xE0;
const size_t COMMAND_CHECK_LENGTH = 3;
const int COMMAND_WRITE_RETRY_COUNT = 3;
const int COMMAND_RETRY_INTERVAL_MS = 10;
} // namespace

// 将 libusb 错误码转换为 terra_status_t，同时记录错误日志
static terra_status_t libusb_to_status(int code, const char *op_name, const char *extra = nullptr)
{
    if (code == LIBUSB_SUCCESS)
    {
        return TERRA_OK;
    }

    // 构建错误描述
    std::string err_msg = op_name;
    err_msg += " failed: ";
    err_msg += libusb_error_name(code);
    err_msg += " (";
    err_msg += libusb_strerror(code);
    err_msg += ")";
    if (extra)
    {
        err_msg += " ";
        err_msg += extra;
    }

    // 记录错误日志
    logging::error("USBTransport", err_msg);

    switch (code)
    {
    case LIBUSB_ERROR_TIMEOUT:
        return TERRA_ERR_TIMEOUT;
    case LIBUSB_ERROR_PIPE:
    case LIBUSB_ERROR_OVERFLOW:
    case LIBUSB_ERROR_IO:
        return TERRA_ERR_DEVICE_IO;
    case LIBUSB_ERROR_NO_DEVICE:
        return TERRA_ERR_DEVICE_NOT_FOUND;
    case LIBUSB_ERROR_BUSY:
        return TERRA_ERR_BUSY;
    case LIBUSB_ERROR_INVALID_PARAM:
        return TERRA_ERR_INVALID_PARAM;
    default:
        return TERRA_ERR_INTERNAL;
    }
}

// 通过 EP0 执行厂商自定义 IN 控制传输，调用方负责串行化设备访问。
static terra_status_t control_transfer_impl(libusb_device_handle *handle, uint8_t request, std::vector<uint8_t> &response, unsigned int timeout_ms)
{
    const uint8_t request_type = LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE;
    const uint16_t length = static_cast<uint16_t>(response.size());
    unsigned char *buffer = length > 0 ? response.data() : nullptr;
    const int result = libusb_control_transfer(handle, request_type, request, 0, 0, buffer, length, timeout_ms);
    if (result < 0)
    {
        return libusb_to_status(result, "control IN");
    }
    response.resize(static_cast<size_t>(result));
    return TERRA_OK;
}

// 辅助批量传输（写或读）
static terra_status_t bulk_transfer_impl(libusb_device_handle *handle, uint8_t endpoint, const std::vector<uint8_t> *data_out,
                                         std::vector<uint8_t> *data_in, int expected, int &actual, unsigned int timeout_ms)
{
    if (!handle)
    {
        logging::error("USBTransport", "bulk_transfer_impl: invalid handle");
        return TERRA_ERR_INVALID_HANDLE;
    }

    int transferred = 0;
    int r = 0;

    if (data_out != nullptr && !data_out->empty())
    {
        // safe cast from size_t to int
        if (data_out->size() > static_cast<size_t>(INT_MAX))
        {
            logging::error("USBTransport", "bulk write: size too large");
            return TERRA_ERR_INVALID_PARAM;
        }
        r = libusb_bulk_transfer(handle, endpoint, const_cast<unsigned char *>(data_out->data()), static_cast<int>(data_out->size()), &transferred,
                                 timeout_ms);
        if (r != LIBUSB_SUCCESS)
        {
            actual = transferred;
            return libusb_to_status(r, "bulk write");
        }
        if (transferred != static_cast<int>(data_out->size()))
        {
            logging::error("USBTransport", "bulk write short transfer: sent " + std::to_string(transferred) + "/" + std::to_string(data_out->size()));
            return TERRA_ERR_DEVICE_IO;
        }
        actual = transferred;
        return TERRA_OK;
    }
    else if (data_in != nullptr && expected > 0)
    {
        if (expected < 0)
        {
            logging::error("USBTransport", "bulk read: negative expected");
            return TERRA_ERR_INVALID_PARAM;
        }
        data_in->resize(expected);
        r = libusb_bulk_transfer(handle, endpoint, data_in->data(), expected, &transferred, timeout_ms);
        if (r != LIBUSB_SUCCESS)
        {
            actual = (transferred > 0) ? transferred : 0;
            if (r == LIBUSB_ERROR_TIMEOUT && transferred == expected)
            {
                data_in->resize(static_cast<size_t>(expected));
                return TERRA_OK;
            }
            // Preserve a partial EP2 segment so the device driver can aggregate it.
            if (r == LIBUSB_ERROR_TIMEOUT && transferred > 0)
            {
                data_in->resize(static_cast<size_t>(transferred));
                return TERRA_OK;
            }
            return libusb_to_status(r, "bulk read");
        }
        actual = transferred;
        if (transferred < expected)
        {
            data_in->resize(transferred);
            logging::info("USBTransport", "bulk read short read: got " + std::to_string(transferred) + "/" + std::to_string(expected));
        }
        return TERRA_OK;
    }
    else
    {
        actual = 0;
        return TERRA_OK;
    }
}

// ==================== UsbTransport 实现 ====================

UsbTransport::UsbTransport(libusb_device_handle *handle, uint8_t ep_int_out, uint8_t ep_int_in, uint8_t ep_bulk_in, uint32_t default_timeout_ms)
    : handle_(handle), ep_int_out_(ep_int_out), ep_int_in_(ep_int_in), ep_bulk_in_(ep_bulk_in), default_timeout_ms_(default_timeout_ms),
      is_open_(handle != nullptr)
{
    if (handle_)
    {
        logging::info("USBTransport", "UsbTransport constructed, endpoints: OUT=0x" + std::to_string(ep_int_out) + " IN(EP1)=0x" +
                                          std::to_string(ep_int_in) + " IN(EP2)=0x" + std::to_string(ep_bulk_in));
    }
    else
    {
        logging::error("USBTransport", "UsbTransport constructed with null handle");
    }
}

UsbTransport::~UsbTransport()
{
    // close();
}

terra_status_t UsbTransport::open()
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!handle_)
    {
        logging::error("USBTransport", "open: handle is null");
        return TERRA_ERR_DEVICE_OPEN_FAIL;
    }
    is_open_ = true;
    logging::info("USBTransport", "device opened");
    return TERRA_OK;
}

terra_status_t UsbTransport::close()
{
    libusb_device_handle *h = nullptr;

    {
        std::lock_guard<std::recursive_mutex> lock(mutex_);
        if (handle_)
        {
            logging::info("USBTransport", "closing device");
            h = handle_;
            handle_ = nullptr;
        }
        is_open_ = false;
    }

    if (h)
    {
        // 扫描阶段已声明接口0，关闭句柄前必须显式释放，避免长时间批量读取后
        // Windows/libusb 在 libusb_close 中等待接口资源而无法退出。
        // Release interface before closing the device handle.
        const int releaseResult = libusb_release_interface(h, 0);
        if (releaseResult != LIBUSB_SUCCESS && releaseResult != LIBUSB_ERROR_NOT_FOUND)
        {
            logging::error("USBTransport", "release interface failed: " + std::string(libusb_error_name(releaseResult)));
        }
        libusb_close(h);
    }
    return TERRA_OK;
}

bool UsbTransport::isOpen() const
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return is_open_ && handle_ != nullptr;
}

void UsbTransport::sleepLocal(int sleep_ms)
{
#if defined(_WIN32)
    static terra::utils::SleepTuner tuner;
    tuner.sleepMs(sleep_ms);
#else
    const struct timespec ts = {sleep_ms / 1000, (sleep_ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
#endif
}

terra_status_t UsbTransport::write(const std::vector<uint8_t> &data, int sleep_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_); // 确保这行存在

    if (!handle_ || !is_open_)
    {
        logging::error("USBTransport", "write: device not open");
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (data.empty())
    {
        logging::error("USBTransport", "write: command is empty");
        return TERRA_ERR_INVALID_PARAM;
    }

    terra_status_t last_status = TERRA_ERR_DEVICE_IO;
    for (int retry = 0; retry < COMMAND_WRITE_RETRY_COUNT; ++retry)
    {
        int actual = 0;
        last_status = bulk_transfer_impl(handle_, ep_int_out_, &data, nullptr, 0, actual, default_timeout_ms_);
        if (last_status != TERRA_OK)
        {
            logging::error("USBTransport", "write attempt " + std::to_string(retry + 1) + " failed, size=" + std::to_string(data.size()));
            continue;
        }

        // E0 返回设备最近收到的命令，用于确认本次 EP1 发送成功。
        std::vector<uint8_t> device_command(COMMAND_CHECK_LENGTH, 0);
        last_status = control_transfer_impl(handle_, COMMAND_CHECK_REQUEST, device_command, default_timeout_ms_);
        if (last_status != TERRA_OK || device_command.empty())
        {
            if (last_status == TERRA_OK)
            {
                last_status = TERRA_ERR_DEVICE_IO;
            }
            logging::error("USBTransport", "write attempt " + std::to_string(retry + 1) + " validation failed: E0 returned no command");
            continue;
        }

        const size_t compare_length = (std::min)(COMMAND_CHECK_LENGTH, (std::min)(data.size(), device_command.size()));
        if (std::equal(data.begin(), data.begin() + compare_length, device_command.begin()))
        {
            return TERRA_OK;
        }

        last_status = TERRA_ERR_DEVICE_IO;
        logging::error("USBTransport", "write attempt " + std::to_string(retry + 1) + " validation mismatch");
    }

    logging::error("USBTransport", "write failed after 3 send/validation attempts");
    return last_status;
}

terra_status_t UsbTransport::writeNoVerify(const std::vector<uint8_t> &data, int sleep_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!handle_ || !is_open_)
    {
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (data.empty())
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    int actual = 0;
    const terra_status_t status = bulk_transfer_impl(handle_, ep_int_out_, &data, nullptr, 0, actual, default_timeout_ms_);
    if (status == TERRA_OK && sleep_ms > 0)
    {
        sleepLocal(sleep_ms);
    }
    return status;
}

terra_status_t UsbTransport::read(std::vector<uint8_t> &buf, int expected, int &actual, int timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_); // 确保这行存在

    if (!handle_ || !is_open_)
    {
        logging::error("USBTransport", "read: device not open");
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (expected <= 0)
    {
        actual = 0;
        return TERRA_OK;
    }

    constexpr size_t EP1_MAX_BYTES = 18;
    uint8_t endpoint = (static_cast<size_t>(expected) <= EP1_MAX_BYTES) ? ep_int_in_ : ep_bulk_in_;

    unsigned int tout = (timeout_ms > 0) ? static_cast<unsigned>(timeout_ms) : default_timeout_ms_;
    auto st = bulk_transfer_impl(handle_, endpoint, nullptr, &buf, expected, actual, tout);

    if (st != TERRA_OK)
    {
        logging::error("USBTransport", "read failed, expected=" + std::to_string(expected) + " endpoint=0x" + std::to_string(endpoint));
    }
    return st;
}

terra_status_t UsbTransport::transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response, int expectedResponseLen, int timeout_ms)
{
    // 写入命令和读取对应响应必须属于同一个事务。
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    auto st = write(request, 10);
    if (st != TERRA_OK)
    {
        logging::error("USBTransport", "transfer: write phase failed");
        return st;
    }
    int actual = 0;
    st = read(response, expectedResponseLen, actual, timeout_ms);
    if (st == TERRA_ERR_TIMEOUT && actual > 0)
    {
        logging::info("USBTransport", "transfer: partial read after timeout, got " + std::to_string(actual) + " bytes");
        response.resize(actual);
        return TERRA_OK;
    }
    if (st != TERRA_OK)
    {
        logging::error("USBTransport", "transfer: read phase failed");
    }
    return st;
}

// IUsbTransport 接口
terra_status_t UsbTransport::bulkRead(uint8_t endpoint, std::vector<uint8_t> &buf, int expected, int &actual, int timeout_ms)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!handle_ || !is_open_)
    {
        logging::error("USBTransport", "bulkRead: device not open");
        return TERRA_ERR_DEVICE_CLOSED;
    }
    if (expected <= 0)
    {
        actual = 0;
        return TERRA_OK;
    }
    unsigned int tout = (timeout_ms > 0) ? static_cast<unsigned>(timeout_ms) : default_timeout_ms_;
    auto st = bulk_transfer_impl(handle_, endpoint, nullptr, &buf, expected, actual, tout);
    if (st != TERRA_OK)
    {
        logging::error("USBTransport", "bulkRead endpoint=0x" + std::to_string(endpoint) + " failed, expected=" + std::to_string(expected));
    }
    return st;
}

terra_status_t UsbTransport::controlTransfer(uint8_t bRequest, std::vector<uint8_t> &response, int timeout_ms)
{
    // 分离互斥锁等待与 USB 控制传输耗时，仅记录超过 10 ms 的慢调用。
    const auto timingStart = std::chrono::steady_clock::now();
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto timingLocked = std::chrono::steady_clock::now();
    if (!handle_ || !is_open_)
    {
        logging::error("USBTransport", "controlTransfer: device not open");
        return TERRA_ERR_DEVICE_CLOSED;
    }

    unsigned int tout = (timeout_ms > 0) ? static_cast<unsigned>(timeout_ms) : default_timeout_ms_;
    const auto timingStatus = control_transfer_impl(handle_, bRequest, response, tout);
    const auto timingEnd = std::chrono::steady_clock::now();
    const double lockMs = std::chrono::duration<double, std::milli>(timingLocked - timingStart).count();
    const double transferMs = std::chrono::duration<double, std::milli>(timingEnd - timingLocked).count();
    if (lockMs + transferMs > 10.0)
    {
        logging::warn("USBTiming", "control request=" + std::to_string(static_cast<unsigned>(bRequest))
                      + ", lock_ms=" + std::to_string(lockMs) + ", transfer_ms=" + std::to_string(transferMs)
                      + ", status=" + std::to_string(timingStatus));
    }
    return timingStatus;
}

void UsbTransport::getSerialNumber(std::string &sn)
{
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    sn = "";
    if (!handle_ || !is_open_)
    {
        logging::error("USBTransport", "getSerialNumber: device not open");
        return;
    }
    // 发送命令：0x05, 0x00
    std::vector<uint8_t> cmd = {0x05, 0x00};
    auto st = write(cmd, 10);
    if (st != TERRA_OK)
    {
        logging::error("USBTransport", "getSerialNumber: write command failed");
        return;
    }

    // 读取序列号，预期最多 16 字节（设备实际返回可能小于 16）
    std::vector<uint8_t> response;
    int actual = 0;
    constexpr int MAX_SN_LEN = 16;
    st = read(response, MAX_SN_LEN, actual, default_timeout_ms_);
    if (st != TERRA_OK && st != TERRA_ERR_TIMEOUT)
    { // 允许超时但部分数据
        logging::error("USBTransport", "getSerialNumber: read failed");
        return;
    }

    if (actual == 0)
    {
        logging::error("USBTransport", "getSerialNumber: no data received");
        return;
    }
    // USB 序列号以零字节结束，尾部填充不属于设备标识。
    const auto end = std::find(response.begin(), response.end(), 0);
    sn.assign(response.begin(), end);
}

} // namespace terra::transport
