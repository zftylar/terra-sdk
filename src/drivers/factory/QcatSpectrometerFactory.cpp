#include "QcatSpectrometerFactory.h"
#include "../../transports/network/TcpTransport.h"
#include "../../utils/Logger.h"
#include <algorithm>
#include <cstring>
#include <chrono>

namespace terra
{
namespace driver
{
namespace
{
const size_t REQUEST_BYTES = 18; // 协议固定请求长度。
const size_t RESPONSE_BYTES = 16; // 身份字符串固定回复长度。
const int QUERY_TIMEOUT_MS = 2000; // 身份查询完整回复超时。

// 查询有界字符串，先识别控制错误，再按对应长度读取剩余字节。
terra_status_t queryIdentity(transport::ITcpTransport &tcp, uint8_t subcommand, std::string &value)
{
    std::vector<uint8_t> request(REQUEST_BYTES, 0);
    request[0] = 0x05;
    request[1] = subcommand;
    terra_status_t status = tcp.send(request);
    if (status != TERRA_OK)
    {
        return status;
    }
    std::vector<uint8_t> header;
    const auto start = std::chrono::steady_clock::now();
    status = tcp.receiveExact(header, 5, QUERY_TIMEOUT_MS, QUERY_TIMEOUT_MS, QUERY_TIMEOUT_MS);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (header.size() != 5)
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    const bool error = header[0] == 0xFF && header[1] == 0xFF;
    const size_t responseBytes = RESPONSE_BYTES;
    std::vector<uint8_t> tail;
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    if (elapsed >= QUERY_TIMEOUT_MS)
    {
        return TERRA_ERR_TIMEOUT;
    }
    const int remaining = QUERY_TIMEOUT_MS - static_cast<int>(elapsed);
    status = tcp.receiveExact(tail, responseBytes - header.size(), remaining, remaining, remaining);
    if (status != TERRA_OK)
    {
        return status;
    }
    if (tail.size() != responseBytes - header.size())
    {
        return TERRA_ERR_INVALID_RESPONSE;
    }
    if (error)
    {
        if (header[2] != 0x05 || header[3] != subcommand)
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        header.insert(header.end(), tail.begin(), tail.end());
        if (std::all_of(header.begin() + 4, header.end(), [](uint8_t value) { return value == 0xFF; }))
        {
            return TERRA_ERR_NOT_SUPPORTED;
        }
        switch (header[4])
        {
        case 0x01:
            return TERRA_ERR_NOT_SUPPORTED;
        case 0x02:
            return TERRA_ERR_INVALID_PARAM;
        case 0x03:
            return TERRA_ERR_BUSY;
        case 0x04:
            return TERRA_ERR_DEVICE_IO;
        default:
            return TERRA_ERR_INVALID_RESPONSE;
        }
    }
    header.insert(header.end(), tail.begin(), tail.end());
    value.assign(header.begin(), std::find(header.begin(), header.end(), 0));
    return TERRA_OK;
}
}

terra_status_t QcatSpectrometerFactory::probe(const std::shared_ptr<transport::ITcpTransport> &tcp, core::ModelProfile &profile, bool factoryMode)
{
    profile = core::ModelProfile();
    if (!tcp)
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    const auto start = std::chrono::steady_clock::now();
    const char *stage = "open"; // 记录工厂探测当前阶段，失败时定位建连或身份查询问题。
    terra_status_t status = tcp->open();
    std::string serial;
    if (status == TERRA_OK)
    {
        stage = "query_serial_05_00";
        status = queryIdentity(*tcp, 0x00, serial);
    }
    // 空白身份只在工厂模式下用于参数配置；不把通信错误当作未写入参数。
    if (factoryMode && status == TERRA_ERR_NOT_SUPPORTED)
    {
        status = TERRA_OK;
        serial.clear();
    }
    if (factoryMode && status == TERRA_OK)
    {
        std::string ccd;
        const terra_status_t ccdStatus = queryIdentity(*tcp, 0x24, ccd);
        if (!tcp->isOpen() || (ccdStatus != TERRA_OK && ccdStatus != TERRA_ERR_NOT_SUPPORTED
            && ccdStatus != TERRA_ERR_INVALID_RESPONSE))
        {
            tcp->close();
            return ccdStatus == TERRA_OK ? TERRA_ERR_DEVICE_CLOSED : ccdStatus;
        }
        // 临时前缀仅用于配置表匹配，设备实际序列号保持原值。
        if (!core::getQcatModelProfile("QCAT", ccd, profile))
        {
            // 未配置型号时使用基础 QCAT 布局尝试采集，实际数据不匹配由采集流程报告。
            core::getQcatModelProfile("QCAT", "1402", profile);
            logging::warn("QcatSpectrometerFactory", "Factory CCD unknown, using QCAT-1402 acquisition defaults");
        }
        profile.serialNumber = serial;
        profile.factoryConnection = true;
        return TERRA_OK;
    }
    if (status == TERRA_OK && serial.compare(0, 4, "QCAT") != 0)
    {
        stage = "validate_serial";
        status = TERRA_ERR_NOT_SUPPORTED;
    }
    if (status == TERRA_OK && !core::getQcatModelProfile(serial, std::string(), profile))
    {
        std::string ccd;
        stage = "query_ccd_05_24";
        const terra_status_t ccdStatus = queryIdentity(*tcp, 0x24, ccd);
        if (!tcp->isOpen() || ccdStatus == TERRA_ERR_TIMEOUT || ccdStatus == TERRA_ERR_DEVICE_IO)
        {
            status = ccdStatus == TERRA_OK ? TERRA_ERR_DEVICE_CLOSED : ccdStatus;
        }
        else if (ccdStatus != TERRA_OK || !core::getQcatModelProfile(serial, ccd, profile))
        {
            logging::warn("QcatSpectrometerFactory", "CCD identification failed: serial=" + serial + ", ccd=" + ccd
                          + ", query_status=" + std::to_string(ccdStatus));
            // 多型号设备必须依据完整 CCD 字符串中的数字关键字识别，禁止误回退为 1402。
            status = ccdStatus != TERRA_OK ? ccdStatus : TERRA_ERR_NOT_SUPPORTED;
        }
        else
        {
            logging::info("QcatSpectrometerFactory", "CCD identified: serial=" + serial + ", ccd=" + ccd
                          + ", model=" + profile.modelName);
        }
    }
    if (status != TERRA_OK)
    {
        logging::warn("QcatSpectrometerFactory", "Probe failed: stage=" + std::string(stage) + ", serial=" + serial
                      + ", status=" + std::to_string(status) + ", elapsed_ms="
                      + std::to_string(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()));
        tcp->close();
        profile = core::ModelProfile();
    }
    return status;
}

terra_status_t QcatSpectrometerFactory::prepare(const terra_net_param_t &parameter,
                                              std::shared_ptr<transport::ITcpTransport> &tcp, core::ModelProfile &profile, bool factoryMode)
{
    tcp.reset();
    profile = core::ModelProfile();
    if (!std::memchr(parameter.remote_ip, 0, sizeof(parameter.remote_ip)) ||
        !std::memchr(parameter.local_ip, 0, sizeof(parameter.local_ip)))
    {
        return TERRA_ERR_INVALID_PARAM;
    }
    std::shared_ptr<transport::ITcpTransport> candidate(
        new transport::TcpTransport(parameter.remote_ip, parameter.remote_port, parameter.local_ip));
    const terra_status_t status = probe(candidate, profile, factoryMode);
    if (status != TERRA_OK)
    {
        logging::warn("QcatSpectrometerFactory", "Prepare failed: remote=" + std::string(parameter.remote_ip) + ':'
                      + std::to_string(parameter.remote_port) + ", local=" + parameter.local_ip + ", status=" + std::to_string(status));
    }
    if (status == TERRA_OK)
    {
        tcp = candidate;
    }
    return status;
}
}
}
