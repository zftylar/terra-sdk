#include "UsbMotherboardPowerInitializer.h"

#include "../../cmd/cmd_spectrometer.h"

#include <chrono>
#include <thread>
#include <vector>
#include <iostream>
#include <iomanip>

namespace terra
{
namespace driver
{
namespace
{
const int kPowerOnSettleTimeMs = 500;
const int kPowerStatePollIntervalMs = 100;
const int kPowerOnTimeoutMs = 2000;
const int kPowerOnAttemptCount = 2;
}

terra_status_t UsbMotherboardPowerInitializer::initialize(const std::shared_ptr<transport::IUsbTransport> &transport)
{
    if (!transport)
    {
        return TERRA_ERR_INVALID_PARAM;
    }

    for (int attempt = 0; attempt < kPowerOnAttemptCount; ++attempt)
    {
        if (attempt > 0)
        {
            const terra_status_t powerOffStatus = transport->writeNoVerify(SpectrometerCmd::cmd_set_motherboard_power_off);
            if (powerOffStatus != TERRA_OK)
            {
                return powerOffStatus;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(kPowerOnSettleTimeMs));
        }

        const terra_status_t powerOnStatus = transport->writeNoVerify(SpectrometerCmd::cmd_set_motherboard_power_on);
        if (powerOnStatus != TERRA_OK)
        {
            return powerOnStatus;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kPowerOnSettleTimeMs));

        const terra_status_t waitStatus = waitForPowerOn(transport, kPowerOnTimeoutMs);
        if (waitStatus == TERRA_OK)
        {
            return TERRA_OK;
        }
    }

    return TERRA_ERR_TIMEOUT;
}

terra_status_t UsbMotherboardPowerInitializer::getPowerState(const std::shared_ptr<transport::IUsbTransport> &transport, bool &enabled)
{
    enabled = false;
    std::vector<uint8_t> response(10);
    const terra_status_t status = transport->controlTransfer(SpectrometerCmd::cmd_check_motherboard_status[0], response);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (response.size() < 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    /*std::cerr << "getPowerState-response[4]: 0x"
               << std::hex << std::uppercase
               << std::setw(2) << std::setfill('0')
               << static_cast<int>(response[4])
               << std::dec << '\n';*/
    enabled = response[4] == 0xAA;
    return TERRA_OK;
}

terra_status_t UsbMotherboardPowerInitializer::waitForPowerOn(const std::shared_ptr<transport::IUsbTransport> &transport, int timeoutMs)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < deadline)
    {
        bool enabled = false;
        const terra_status_t status = getPowerState(transport, enabled);
        if (status == TERRA_OK && enabled)
        {
            return TERRA_OK;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(kPowerStatePollIntervalMs));
    }

    return TERRA_ERR_TIMEOUT;
}

} // namespace driver
} // namespace terra
