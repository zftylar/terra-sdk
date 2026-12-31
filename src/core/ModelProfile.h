#pragma once
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace terra::core
{
// 设备类型枚举
enum class TerraDeviceType : uint8_t
{
    SPECTROMETER = 0,
    LASER = 1,
    RAMAN = 2,
    UNKNOWN = 3
};

// 设备配置结构体
struct ModelProfile
{
    bool factoryConnection = false; // 工厂连接允许身份参数缺失；采集仍按型号和实际设备配置执行。
    std::string serialNumber;
    std::string modelName;
    std::string manufacturer;
    std::string product;
    std::string version;

    TerraDeviceType deviceType = TerraDeviceType::UNKNOWN; // ✅ 默认值

    uint16_t vendorId = 0;
    uint16_t productId = 0;

    // 光谱 / 拉曼参数
    int pixelCount = 0;
    double minIntegrationTimeMs = 0.0;
    double maxIntegrationTimeMs = 0.0;
    double integrationRatio = 0.0;
    double maxIntensity = 0.0;
    double minReadDataTime = 0.0;

    // 激光器参数
    int maxLaserPower = 0;
    int excitedWaveNumber = 0;
};

// 根据序列号获取设备配置（成功返回 ModelProfile，失败返回 nullopt）
std::optional<ModelProfile> getModelProfileBySerialNumber(const std::string &serialNumber);

// 根据QCAM序列号和设备返回的CCD型号获取子型号配置；未知CCD型号使用默认11620配置。
std::optional<ModelProfile> getQcamModelProfile(const std::string &serialNumber, const std::string &ccdModel);

/**
 * 根据QCAT序列号和CCD型号查询配置；未知CCD不进行默认回退。
 * @param serialNumber 以QCAT开头的设备序列号。
 * @param ccdModel 设备返回的CCD型号。
 * @param profile 输出匹配的配置，失败时清空。
 * @return 是否找到匹配配置。
 */
bool getQcatModelProfile(const std::string &serialNumber, const std::string &ccdModel, ModelProfile &profile);

/**
 * 型号库管理器
 */
class ModelProfileRegistry
{
  public:
    static ModelProfileRegistry &instance();

    ModelProfile *getProfile(const std::string &serialNumber);

    void registerProfile(const ModelProfile &profile);

  private:
    std::map<std::string, std::unique_ptr<ModelProfile>> profiles;
};

} // namespace terra::core
