#include "../include/terra/terra.h"
#include <gtest/gtest.h>

class CApiTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        terra_handle_t handles[16] = {};
        int count = 0;
        EXPECT_EQ(terra_connect_usb_devices(handles, &count, 16), TERRA_OK);
    }

    void TearDown() override
    {
        terra_close_all_devices();
        terra_shutdown();
    }
};

TEST_F(CApiTest, Version)
{
    const char *ver = terra_version();
    EXPECT_NE(ver, nullptr);
    EXPECT_STREQ(ver, TERRA_VERSION_STR);
}

TEST_F(CApiTest, ScanDevices)
{
    terra_handle_t handles[16];
    int count = 0;
    auto st = terra_connect_usb_devices(handles, &count, 16);

    // 可能没有设备，但调用不应崩溃
    EXPECT_TRUE(st == TERRA_OK || count == 0);
}

TEST_F(CApiTest, InvalidHandle)
{
    terra_device_info_t info;
    auto st = terra_get_device_info(TERRA_INVALID_HANDLE, &info);
    EXPECT_EQ(st, TERRA_ERR_INVALID_HANDLE);
}

TEST_F(CApiTest, ErrorString)
{
    char buf[256];
    terra_get_error_string(TERRA_ERR_DEVICE_NOT_FOUND, buf, sizeof(buf));
    EXPECT_STRNE(buf, "");
}

// 按序列号连接的参数校验不依赖实际硬件。
TEST(UsbSerialConnection, InvalidArguments)
{
    terra_handle_t handle = TERRA_INVALID_HANDLE;
    EXPECT_EQ(terra_connect_usb_device_by_serial(nullptr, &handle), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_connect_usb_device_by_serial("", &handle), TERRA_ERR_INVALID_PARAM);
    EXPECT_EQ(terra_connect_usb_device_by_serial("RAPI-TEST", nullptr), TERRA_ERR_INVALID_PARAM);
}

// 不存在的序列号不得返回任意已连接设备；失败必须清空输出句柄。
TEST(UsbSerialConnection, MissingSerialDoesNotSelectAnotherDevice)
{
    terra_handle_t handle = 12345;
    EXPECT_EQ(terra_connect_usb_device_by_serial("TERRA-TEST-NO-SUCH-DEVICE-9F7A", &handle), TERRA_ERR_DEVICE_NOT_FOUND);
    EXPECT_EQ(handle, TERRA_INVALID_HANDLE);
    EXPECT_EQ(terra_shutdown(), TERRA_OK);
}
