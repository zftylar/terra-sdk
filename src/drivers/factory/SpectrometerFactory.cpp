// src/drivers/spectrometer/SpectrometerFactory.cpp
#include "SpectrometerFactory.h"

// ── 各型号驱动（仅头文件，无独立 .cpp）────────────────────────────────────────
#include "../spectrometer/usb/GODPSpectrometer.h"
#include "../spectrometer/usb/QMHSSpectrometer.h"
#include "../spectrometer/usb/RAPISpectrometer.h"
#include "../spectrometer/usb/TREHSpectrometer.h"
#include "../spectrometer/usb/TRESSpectrometer.h"
#include "../spectrometer/usb/GODZSpectrometer.h"
#include "../spectrometer/usb/UnknownSpectrometer.h" // USB保底驱动
#include "../raman/B7BPRaman.h"

// ── Transport / Profile ───────────────────────────────────────────────────────
#include "../../core/ModelProfile.h"
#include "../../transports/usb/UsbTransport.h"
#include "../../utils/Logger.h"

namespace terra::driver
{
std::shared_ptr<IDevice> SpectrometerFactory::create(const services::ScannedUsbDevice &item)
{
    // ── Step 1：提取型号前缀（SN 前4字符）────────────────────────────────
    const std::string &sn = item.profile.serialNumber;
    if (sn.size() < 4 && !item.configurationOnly)
    {
        logging::info("SpectrometerFactory", "SN too short to determine model: [" + sn + "]");
        return nullptr;
    }
    const std::string prefix = item.profile.modelName;

    // ── Step 2：装配公共依赖（Transport / Profile）────────────────────────
    auto transport = std::make_shared<transport::UsbTransport>(item.handle, item.ep_out, item.ep_int_in, item.ep_bulk_in, item.timeout_ms);

    auto profile = std::make_shared<core::ModelProfile>(item.profile);

    // ── Step 3：按型号前缀选择 Driver 子类────────────────────────────────
    std::shared_ptr<IDevice> driver;

    if (item.configurationOnly)
    {
        driver = std::make_shared<UnknownSpectrometer>(profile, transport, true);
    }
    else if (prefix == "RAPI")
    {
        driver = std::make_shared<RAPISpectrometer>(profile, transport);
    }
    else if (prefix == "B7BP")
    {
        // B7BP为光谱仪与集成激光器共用同一USB连接和同一命令工作线程的拉曼一体机驱动。
        driver = std::make_shared<B7BPRaman>(profile, transport);
    }
    else if (prefix == "QMHS")
    {
        driver = std::make_shared<QMHSSpectrometer>(profile, transport);
    }
    else if (prefix == "TRES")
    {
        driver = std::make_shared<TRESSpectrometer>(profile, transport);
    }
    else if (prefix == "GODP")
    {
        driver = std::make_shared<GODPSpectrometer>(profile, transport);
    }
    else if (prefix == "TREH")
    {
        driver = std::make_shared<TREHSpectrometer>(profile, transport);
    }else if (prefix == "GODZ")
    {
        driver = std::make_shared<GODZSpectrometer>(profile, transport);
    }
    else
    {
        // 未知型号：保底通用驱动，不崩溃，打印警告
        logging::info("SpectrometerFactory", "Unknown model prefix [" + prefix + "] for SN=" + sn + ", fallback to UnknownSpectrometer");
        driver = std::make_shared<UnknownSpectrometer>(profile, transport);
    }

    logging::info("SpectrometerFactory", "Created [" + prefix + "] driver for SN=" + sn);
    return driver;
}
} // namespace terra::driver
