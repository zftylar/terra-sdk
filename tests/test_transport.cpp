#include "../src/transports/usb/UsbTransport.h"
#include <gtest/gtest.h>

using namespace terra::transport;

class UsbTransportTest : public ::testing::Test
{
  protected:
    // Mock USB device（如果无真实设备）
};

TEST_F(UsbTransportTest, EnumerateDevices)
{
    // 仅测试枚举不崩溃
    // auto devices = UsbTransport::enumerate(0x1234);
    // 由于无真实硬件，可能为空，但不应崩溃
    // EXPECT_TRUE(devices.size() >= 0);
}

TEST_F(UsbTransportTest, OpenCloseCycle)
{
    //  UsbDeviceId id{ 0x1234, 0x5001, 0, 0 };
    // UsbTransport transport(id);

    // 打开设备（可能失败如果无硬件）
    /*    auto st = transport.open();
        if (st != TERRA_OK) {
            // 硬件不可用
            EXPECT_NE(st, TERRA_OK);
            return;
        }

        EXPECT_TRUE(transport.isOpen());
        EXPECT_EQ(transport.close(), TERRA_OK);
        EXPECT_FALSE(transport.isOpen());*/
}