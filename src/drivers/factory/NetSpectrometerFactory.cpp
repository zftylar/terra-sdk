#include "../../core/DeviceModelConfigData.h"
#include "NetSpectrometerFactory.h"
#include "QcatSpectrometerFactory.h"
#include "../spectrometer/network/QCATSpectrometer1402.h"
#include "../spectrometer/network/QCATSpectrometer7031.h"
#include "../spectrometer/network/QCATSpectrometer1201.h"
#include "../spectrometer/network/QCATSpectrometer17112.h"
#include "../spectrometer/network/QCATSpectrometer12601.h"
#include "../spectrometer/network/QCATSpectrometer13496.h"
#include "../spectrometer/network/QCATSpectrometer11620.h"
#include "../../core/ModelProfile.h"
#include "../../utils/Logger.h"
#include "../../transports/network/UdpTransport.h"
#include "../cmd/cmd_spectrometer.h"
// QCAM驱动头文件定义会影响工厂中new表达式使用的对象大小，必须保持与驱动实现同步编译。
#include "../spectrometer/network/QCAMSpectrometer11620.h"
#include "../spectrometer/network/QCAMSpectrometer17112.h"
#include "../spectrometer/network/QCAMSpectrometer1201.h"
#include "../spectrometer/network/QCAMSpectrometer12601.h"
#include "../spectrometer/network/QCAMSpectrometer13496.h"
#include "../spectrometer/network/QCAMSpectrometer7031.h"
#include <algorithm>
#include <cstring>

namespace terra
{
namespace driver
{
namespace
{
terra_status_t readAscii(const std::shared_ptr<transport::IUdpTransport> &t, const std::vector<uint8_t> &c, std::string &v)
{
    std::vector<uint8_t> p(18, 0);
    std::copy(c.begin(), c.end(), p.begin());
    terra_status_t s = t->drainReceiveBuffer();
    if (s != TERRA_OK)
    {
        return s;
    }
    s = t->send(p);
    if (s != TERRA_OK)
    {
        return s;
    }
    std::vector<uint8_t> r;
    s = t->receive(r, 2000);
    if (s != TERRA_OK)
    {
        return s;
    }
    while (!r.empty() && (r.back() == 0 || r.back() == ' ' || r.back() == '\r' || r.back() == '\n'))
    {
        r.pop_back();
    }
    v.assign(r.begin(), r.end());
    return v.empty() ? TERRA_ERR_INVALID_RESPONSE : TERRA_OK;
}
} // namespace

terra_status_t NetSpectrometerFactory::prepareTcp(const terra_net_param_t &parameter,
                                               std::shared_ptr<transport::ITcpTransport> &transport, core::ModelProfile &profile)
{
    return QcatSpectrometerFactory::prepare(parameter, transport, profile);
}

terra_status_t NetSpectrometerFactory::createTcp(const terra_net_param_t &parameter, std::shared_ptr<IDevice> &device, bool factoryMode)
{
    device.reset();
    std::shared_ptr<transport::ITcpTransport> tcp;
    core::ModelProfile profile;
    const terra_status_t status = QcatSpectrometerFactory::prepare(parameter, tcp, profile, factoryMode);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (profile.modelName == "QCAT-1201")
    {
        device.reset(new QCATSpectrometer1201(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    else
    if (profile.modelName == "QCAT-17112")
    {
        device.reset(new QCATSpectrometer17112(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    else
    if (profile.modelName == "QCAT-12601")
    {
        device.reset(new QCATSpectrometer12601(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    else
    if (profile.modelName == "QCAT-13496")
    {
        device.reset(new QCATSpectrometer13496(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    else
    if (profile.modelName == "QCAT-11620")
    {
        device.reset(new QCATSpectrometer11620(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    else
    if (profile.modelName == "QCAT-7031")
    {
        device.reset(new QCATSpectrometer7031(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    else
    {
    device.reset(new QCATSpectrometer1402(std::make_shared<core::ModelProfile>(profile), tcp, profile.modelName));
    }
    return TERRA_OK;
}

terra_status_t NetSpectrometerFactory::create(const terra_net_param_t &p, std::shared_ptr<IDevice> &d, bool factoryMode)
{
    d.reset();
    if (!std::memchr(p.remote_ip, 0, sizeof(p.remote_ip)) || !std::memchr(p.local_ip, 0, sizeof(p.local_ip)))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    // 未指定本机网卡时连接QCAT TCP，指定本机网卡时沿用QCAM UDP。
    if (p.local_ip[0] == '\0')
    {
        return createTcp(p, d, factoryMode);
    }
    if (p.remote_ip[0] == '\0' || p.local_ip[0] == '\0' || p.remote_port < 1 || p.remote_port > 65535)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::shared_ptr<transport::IUdpTransport> t(new transport::UdpTransport(p.remote_ip, p.remote_port, p.local_ip));
    terra_status_t s = t->open();
    if (s != TERRA_OK)
    {
        return s;
    }
    std::string sn;
    s = readAscii(t, SpectrometerCmd::cmd_get_serial_number, sn);
    if (factoryMode && s == TERRA_ERR_INVALID_RESPONSE)
    {
        sn.clear();
        s = TERRA_OK;
    }
    if (s != TERRA_OK)
    {
        t->close();
        return s;
    }
    if (!factoryMode && sn.compare(0, 4, "QCAM") != 0)
    {
        t->close();
        return TERRA_ERR_NOT_SUPPORTED;
    }
    std::string model;
    s = readAscii(t, SpectrometerCmd::cmd_get_ccd_model, model);
    if (s == TERRA_ERR_INVALID_RESPONSE)
    {
        // 设备未回报有效 CCD 型号时按默认 11620 配置继续，避免初始化阶段直接失败。
        model.clear();
        logging::warn("QCAM", "no CCD model reported, fallback to default 11620 profile, remote=" + std::string(p.remote_ip));
        s = TERRA_OK;
    }
    if (s != TERRA_OK)
    {
        t->close();
        return s;
    }
    bool recognized = false; // 普通模式未识别的 CCD 型号回退到默认 11620 配置，与 legacy 路径保持一致。
    for (const auto &config : core::QCAM_CCD_CONFIGS)
    {
        recognized = recognized || model.find(config.ccdModelKeyword) != std::string::npos;
    }
    if (!recognized)
    {
        logging::warn("QCAM", "unrecognized CCD model \"" + model + "\", fallback to default 11620 profile, remote=" +
            std::string(p.remote_ip));
    }
    // QCAM序列号不能区分CCD子型号，优先使用设备返回的CCD型号；未知型号回退至默认11620配置。
    std::optional<core::ModelProfile> pv = core::getQcamModelProfile(factoryMode ? "QCAM" : sn, model);
    if (!pv)
    {
        t->close();
        return TERRA_ERR_NOT_SUPPORTED;
    }
    std::shared_ptr<core::ModelProfile> profile(new core::ModelProfile(*pv));
    profile->serialNumber = sn;
    profile->factoryConnection = factoryMode;
    if (profile->modelName == "QCAM-17112")
    {
        d.reset(new QCAMSpectrometer17112(profile, t, model));
    }
    else if (profile->modelName == "QCAM-1201")
    {
        d.reset(new QCAMSpectrometer1201(profile, t, model));
    }
    else if (profile->modelName == "QCAM-12601")
    {
        d.reset(new QCAMSpectrometer12601(profile, t, model));
    }
    else if (profile->modelName == "QCAM-7031")
    {
        d.reset(new QCAMSpectrometer7031(profile, t, model));
    }
    else if (profile->modelName == "QCAM-13496")
    {
        d.reset(new QCAMSpectrometer13496(profile, t, model));
    }
    else
    {
        // 未知CCD型号的profile已回退到默认11620配置，同步使用11620驱动保持设备可连接。
        d.reset(new QCAMSpectrometer11620(profile, t, model));
    }
    return TERRA_OK;
}
} // namespace driver
} // namespace terra
