#include "ModelProfile.h"
#include "DeviceModelConfigData.h"

namespace terra::core
{
std::optional<ModelProfile> getModelProfileBySerialNumber(const std::string &serialNumber)
{
    if (serialNumber.length() < 4)
    {
        return std::nullopt; // 序列号太短，无法提取型号
    }

    std::string modelName = serialNumber.substr(0, 4);
    if (modelName == "QCAM")
    {
        return getQcamModelProfile(serialNumber, "");
    }

    ModelProfile profile;
    profile.serialNumber = serialNumber;
    profile.vendorId = 0; // 静态表无此信息，需外部补充
    profile.productId = 0;
    profile.modelName = modelName;

    // 1. 在光谱仪配置表中查找
    for (const auto &config : SPECTROMETER_MODEL_CONFIGS)
    {
        if (modelName == config.modelName)
        {
            profile.deviceType = TerraDeviceType::SPECTROMETER;
            profile.pixelCount = config.pixelCount;
            profile.integrationRatio = config.integrationRatio;
            profile.minIntegrationTimeMs = config.minIntegrationTimeMs;
            profile.maxIntegrationTimeMs = config.maxIntegrationTimeMs;
            profile.minReadDataTime = config.minReadDataTimeMs;
            profile.maxIntensity = config.maxIntensity;
            return profile;
        }
    }

    // 2. 在激光器配置表中查找
    for (const auto &config : LASER_MODEL_CONFIGS)
    {
        if (modelName == config.modelName)
        {
            profile.deviceType = TerraDeviceType::LASER;
            profile.excitedWaveNumber = config.excitationWavelengthNm;
            profile.maxLaserPower = config.maxLaserPowerMw;
            // 激光器没有积分时间和像素等字段，设置默认值
            profile.pixelCount = 0;
            profile.minIntegrationTimeMs = 0.0;
            profile.maxIntegrationTimeMs = 0.0;
            profile.integrationRatio = 0.0;
            profile.maxIntensity = 0.0;
            return profile;
        }
    }

    // 3. 在拉曼配置表中查找
    for (const auto &config : RAMAN_MODEL_CONFIGS)
    {
        if (modelName == config.modelName)
        {
            profile.deviceType = TerraDeviceType::RAMAN;
            profile.excitedWaveNumber = config.excitationWavelengthNm;
            profile.pixelCount = config.pixelCount;
            profile.integrationRatio = config.integrationRatio;
            profile.minIntegrationTimeMs = config.minIntegrationTimeMs;
            profile.maxIntegrationTimeMs = config.maxIntegrationTimeMs;
            profile.minReadDataTime = config.minReadDataTimeMs;
            profile.maxIntensity = config.maxIntensity;
            profile.maxLaserPower = config.maxLaserPowerMw;
            return profile;
        }
    }

    // 未找到匹配型号
    return std::nullopt;
}

std::optional<ModelProfile> getQcamModelProfile(const std::string &serialNumber, const std::string &ccdModel)
{
    if (serialNumber.length() < 4 || serialNumber.substr(0, 4) != "QCAM")
    {
        return std::nullopt;
    }

    const QcamCcdConfig *selectedConfig = nullptr;
    for (const auto &config : QCAM_CCD_CONFIGS)
    {
        if (ccdModel.find(config.ccdModelKeyword) != std::string::npos)
        {
            selectedConfig = &config;
            break;
        }
    }

    if (!selectedConfig)
    {
        // 设备未返回可识别CCD型号时，使用配置表中显式声明的11620默认配置。
        for (const auto &config : QCAM_CCD_CONFIGS)
        {
            if (config.isDefault)
            {
                selectedConfig = &config;
                break;
            }
        }
    }

    if (!selectedConfig)
    {
        return std::nullopt;
    }

    ModelProfile profile;
    profile.serialNumber = serialNumber;
    profile.deviceType = TerraDeviceType::SPECTROMETER;
    profile.modelName = selectedConfig->modelName;
    profile.pixelCount = selectedConfig->pixelCount;
    profile.integrationRatio = selectedConfig->integrationRatio;
    profile.minIntegrationTimeMs = selectedConfig->minIntegrationTimeMs;
    profile.maxIntegrationTimeMs = selectedConfig->maxIntegrationTimeMs;
    profile.minReadDataTime = selectedConfig->minReadDataTimeMs;
    profile.maxIntensity = selectedConfig->maxIntensity;
    return profile;
}

bool getQcatModelProfile(const std::string &serialNumber, const std::string &ccdModel, ModelProfile &profile)
{
    profile = ModelProfile();
    if (serialNumber.compare(0, 4, "QCAT") != 0)
    {
        return false;
    }
    for (const auto &config : QCAT_CCD_CONFIGS)
    {
        // 未写入 CCD 型号时，只有唯一的 QCAT 型号配置才能用于建立工厂设备对象。
        if ((ccdModel.empty() && QCAT_CCD_CONFIGS.size() == 1) || ccdModel.find(config.ccdModelKeyword) != std::string::npos)
        {
            profile.serialNumber = serialNumber;
            profile.modelName = config.modelName;
            profile.deviceType = TerraDeviceType::SPECTROMETER;
            profile.pixelCount = config.pixelCount;
            profile.integrationRatio = config.integrationRatio;
            profile.minIntegrationTimeMs = config.minIntegrationTimeMs;
            profile.maxIntegrationTimeMs = config.maxIntegrationTimeMs;
            profile.minReadDataTime = config.minReadDataTimeMs;
            profile.maxIntensity = config.maxIntensity;
            return true;
        }
    }
    return false;
}

ModelProfileRegistry &ModelProfileRegistry::instance()
{
    static ModelProfileRegistry reg;
    return reg;
}

ModelProfile *ModelProfileRegistry::getProfile(const std::string &serialNumber)
{
    auto it = profiles.find(serialNumber);
    return it != profiles.end() ? it->second.get() : nullptr;
}

void ModelProfileRegistry::registerProfile(const ModelProfile &profile)
{
    profiles[profile.serialNumber] = std::make_unique<ModelProfile>(profile);
}

} // namespace terra::core
