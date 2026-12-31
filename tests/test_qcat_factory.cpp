#include "../src/drivers/factory/QcatSpectrometerFactory.h"
#include <algorithm>
#include <iostream>
#include <stdexcept>

// 模拟TCP身份查询，检查固定请求及顺序读取。
class IdentityTransport : public terra::transport::ITcpTransport
{
  public:
    bool opened = false; // 模拟连接状态。
    std::string serial = "QCAT360801"; // 模拟序列号。
    std::string ccd = "GLR1402BSI-M"; // 模拟CCD型号。
    std::vector<uint8_t> reply; // 当前回复字节流。
    size_t offset = 0; // 已消费回复字节数。
    int error = 0; // 注入错误码，零表示正常。
    /** 打开模拟连接。 */
    terra_status_t open() override
    {
        opened = true;
        return TERRA_OK;
    }

    /** 关闭模拟连接。 */
    terra_status_t close() override
    {
        opened = false;
        return TERRA_OK;
    }

    /** 返回模拟连接状态。 */
    bool isOpen() const override
    {
        return opened;
    }

    /** 校验请求并生成固定长度回复。 */
    terra_status_t send(const std::vector<uint8_t> &data, int) override
    {
        if (data.size() != 18 || data[0] != 5 || !std::all_of(data.begin() + 2, data.end(), [](uint8_t v) { return v == 0; }))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        const std::string text = data[1] == 0 ? serial : ccd;
        reply.assign(16, 0);
        std::copy(text.begin(), text.end(), reply.begin());
        if (error)
        {
            reply.assign(16, error == 1 ? 0xFF : 0);
            reply[0] = 255;
            reply[1] = 255;
            reply[2] = 5;
            reply[3] = data[1];
            reply[4] = static_cast<uint8_t>(error == 1 ? 0xFF : error);
        }
        offset = 0;
        return TERRA_OK;
    }

    /** 按请求长度消费模拟回复。 */
    terra_status_t receiveExact(std::vector<uint8_t> &data, size_t count, int, int, int) override
    {
        if (offset + count > reply.size())
        {
            return TERRA_ERR_INVALID_RESPONSE;
        }
        data.assign(reply.begin() + offset, reply.begin() + offset + count);
        offset += count;
        return TERRA_OK;
    }
};

// 检查型号配置、错误映射和失败关闭，避免依赖实机。
int main()
{
    using terra::driver::QcatSpectrometerFactory;
    auto tcp = std::make_shared<IdentityTransport>();
    terra::core::ModelProfile profile;
    const auto check = [](bool ok)
    {
        if (!ok)
        {
            throw std::runtime_error("QCAT factory assertion failed");
        }
    };
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_OK);
    check(tcp->isOpen() && profile.modelName == "QCAT-1402" && profile.pixelCount == 2112);
    check(profile.integrationRatio == 30000 && profile.maxIntensity == 65535);
    check(profile.maxIntegrationTimeMs <= 4294967295.0 / profile.integrationRatio);
    tcp->ccd = "1201";
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_OK);
    check(profile.modelName == "QCAT-1201" && profile.pixelCount == 1080);
    tcp->ccd = "7031";
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_OK);
    check(profile.modelName == "QCAT-7031" && profile.pixelCount == 1044);
    check(profile.integrationRatio == 300 && profile.minIntegrationTimeMs == 4.8 && profile.maxIntegrationTimeMs == 12000000.0);
    check(profile.minReadDataTime == 4.8 && profile.maxIntensity == 262143);
    for (const std::string &keyword : {"11620", "17112", "1201", "12601", "13496", "7031", "1402"})
    {
        tcp->ccd = "CCD" + keyword + "-M";
        check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_OK);
        check(profile.modelName == "QCAT-" + keyword);
        check(QcatSpectrometerFactory::probe(tcp, profile, true) == TERRA_OK);
        check(profile.factoryConnection && profile.modelName == "QCAT-" + keyword && profile.pixelCount > 0);
    }
    tcp->ccd = "unknown";
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_ERR_NOT_SUPPORTED);
    check(!tcp->isOpen() && profile.modelName.empty());
    tcp->serial.clear();
    check(QcatSpectrometerFactory::probe(tcp, profile, true) == TERRA_OK);
    check(profile.factoryConnection && profile.serialNumber.empty() && tcp->isOpen());
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_ERR_NOT_SUPPORTED);
    tcp->serial = "QCAT360801";
    tcp->ccd.clear();
    check(QcatSpectrometerFactory::probe(tcp, profile, true) == TERRA_OK && profile.factoryConnection);
    tcp->serial = "QCAM360801";
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_ERR_NOT_SUPPORTED);
    tcp->serial = "QCAT123456789012";
    tcp->ccd = "GLR1402BSI-M";
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_OK && profile.serialNumber.size() == 16);
    tcp->error = 1;
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_ERR_NOT_SUPPORTED && !tcp->isOpen());
    tcp->error = 3;
    check(QcatSpectrometerFactory::probe(tcp, profile) == TERRA_ERR_BUSY && !tcp->isOpen());
    terra_net_param_t parameter = {};
    std::fill(parameter.remote_ip, parameter.remote_ip + sizeof(parameter.remote_ip), 'x');
    std::shared_ptr<terra::transport::ITcpTransport> output = tcp;
    check(QcatSpectrometerFactory::prepare(parameter, output, profile) == TERRA_ERR_INVALID_PARAM && !output);
    std::cout << "QCAT factory tests passed\n";
}
