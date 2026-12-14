// UsbTransport.h
#pragma once
#if defined(_WIN32)
#include "../../../libs/include/libusb.h"
#else
#include <libusb-1.0/libusb.h>
#endif
#include "IUsbTransport.hpp"
#include <mutex>

namespace terra::transport
{
class UsbTransport : public IUsbTransport
{
  public:
    explicit UsbTransport(libusb_device_handle *handle, uint8_t ep_int_out = 0x01, uint8_t ep_int_in = 0x81, uint8_t ep_bulk_in = 0x82,
                          uint32_t default_timeout_ms = 2000);
    ~UsbTransport() override;

    // ITransport
    terra_status_t open() override; // 可能直接认为已打开
    terra_status_t close() override;
    bool isOpen() const override;
    void sleepLocal(int sleep_ms);
    terra_status_t write(const std::vector<uint8_t> &data, int sleep_ms) override;
    terra_status_t read(std::vector<uint8_t> &buf, int expected, int &actual, int timeout_ms = 0) override;
    terra_status_t transfer(const std::vector<uint8_t> &request, std::vector<uint8_t> &response, int expectedResponseLen,
                            int timeout_ms = 0) override;

    // IUsbTransport
    /** 不执行EP0校验，直接写入USB命令。 */
    terra_status_t writeNoVerify(const std::vector<uint8_t> &data, int sleep_ms = 0) override;
    terra_status_t bulkRead(uint8_t endpoint, std::vector<uint8_t> &buf, int expected, int &actual, int timeout_ms) override;
    terra_status_t controlTransfer(uint8_t bRequest, std::vector<uint8_t> &response, int timeout_ms) override;

    void getSerialNumber(std::string &sn) override;

  private:
    libusb_device_handle *handle_;
    uint8_t ep_int_out_;
    uint8_t ep_int_in_;
    uint8_t ep_bulk_in_;
    uint32_t default_timeout_ms_;
    bool is_open_;
    mutable std::recursive_mutex mutex_; // 保护完整USB事务和句柄生命周期。

    terra_status_t bulkTransfer(uint8_t endpoint, const std::vector<uint8_t> &data_out, std::vector<uint8_t> &data_in, int expected, int &actual,
                                int timeout_ms);
};

} // namespace terra::transport
