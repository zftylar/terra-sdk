#pragma once

#include <array>

/*
 * 设备型号配置目录。
 *
 * 配置与传输层无关，USB和网口设备均从此处获取型号参数。
 */

namespace terra::core
{
/** 激光器型号配置。 */
struct LaserModelConfig
{
    const char *modelName;         // 序列号中的四字符型号名称
    int excitationWavelengthNm;    // 激发波长，单位纳米
    int maxLaserPowerMw;           // 最大激光功率，单位毫瓦
};

/** 光谱仪型号配置。 */
struct SpectrometerModelConfig
{
    const char *modelName;             // 序列号中的四字符型号名称
    int pixelCount;                    // 光谱像素数
    double integrationRatio;           // 每毫秒对应的设备时钟数
    double minIntegrationTimeMs;       // 最小积分时间，单位毫秒
    double maxIntegrationTimeMs;       // 最大积分时间，单位毫秒
    double minReadDataTimeMs;          // 最小读出时间，单位毫秒
    double maxIntensity;               // 最大AD值
};

/** 拉曼型号配置。 */
struct RamanModelConfig
{
    const char *modelName;             // 序列号中的四字符型号名称
    int excitationWavelengthNm;        // 激发波长，单位纳米
    int pixelCount;                    // 光谱像素数
    double integrationRatio;           // 每毫秒对应的设备时钟数
    double minIntegrationTimeMs;       // 最小积分时间，单位毫秒
    double maxIntegrationTimeMs;       // 最大积分时间，单位毫秒
    double minReadDataTimeMs;          // 最小读出时间，单位毫秒
    double maxIntensity;               // 最大AD值
    int maxLaserPowerMw;               // 最大激光功率，单位毫瓦
};

/** QCAM CCD子型号配置。 */
struct QcamCcdConfig
{
    const char *modelName;             // QCAM子型号名称
    const char *ccdModelKeyword;       // 设备返回CCD型号中用于匹配的关键字
    int pixelCount;                    // 光谱像素数
    double integrationRatio;           // 每毫秒对应的设备时钟数
    double minIntegrationTimeMs;       // 最小积分时间，单位毫秒
    double maxIntegrationTimeMs;       // 最大积分时间，单位毫秒
    double minReadDataTimeMs;          // 最小读出时间，单位毫秒
    double maxIntensity;               // 最大AD值
    bool isDefault;                    // CCD型号未知时是否作为默认配置
};

// 激光器列表 [型号代号，激发波数, 最大激光功率]
static constexpr std::array<LaserModelConfig, 9> LASER_MODEL_CONFIGS = {{
    {"TB40", 405, 100},
    {"TB48", 488, 100},
    {"TB53", 532, 100},
    {"TB63", 633, 500},
    {"TB78", 785, 500},
    {"TB83", 830, 500},
    {"TB10", 1064, 500},
    {"TBA6", 1064, 500},
    {"TB15", 1542, 100},
}};

// 光谱仪列表 [型号代号，像素个数, 每毫秒时钟数，最小积分时间，最大积分时间，最小读出时间（一次完整光谱时间），最大counts]
static constexpr std::array<SpectrometerModelConfig, 23> SPECTROMETER_MODEL_CONFIGS = {{
    {"RAPC", 2048, 2400.0, 1.0, 12000000.0, 1.0, 65535.0},
    {"SPIN", 2048, 250.0, 10.0, 12000000.0, 10.0, 65535.0},
    {"RAPI", 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0},
    {"RAPS", 2048, 250.0, 10.0, 12000000.0, 10.0, 65535.0},
    {"RAPT", 2048, 250.0, 10.0, 12000000.0, 10.0, 65535.0},
    {"RAPN", 512, 1200.0, 0.005, 12000000.0, 0.25, 65535.0},
    {"TREC", 2048, 2400.0, 1.0, 12000000.0, 1.0, 65535.0},
    {"TREI", 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0},
    {"TREH", 2048, 2400.0, 0.0225, 12000000.0, 0.87, 65535.0},
    {"TRES", 2048, 250.0, 10.0, 12000000.0, 10.0, 65535.0},
    {"TRET", 1024, 213.3333, 7.0, 12000000.0, 7.0, 65535.0},
    {"TREN", 512, 1200.0, 0.005, 12000000.0, 0.25, 65535.0},
    {"MOSS", 2048, 250.0, 10.0, 12000000.0, 10.0, 65535.0},
    {"MOST", 1024, 213.3333, 7.0, 12000000.0, 7.0, 65535.0},
    {"MOSN", 512, 1200.0, 0.005, 12000000.0, 0.25, 65535.0},
    {"GODZ", 1042, 213.3333, 7.0, 12000000.0, 7.0, 65535.0},
    {"HINA", 1042, 213.3333, 7.0, 12000000.0, 7.0, 65535.0},
    {"RAP4", 4096, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0},
    {"HINN", 512, 1200.0, 0.005, 12000000.0, 0.25, 65535.0},
    {"HIN2", 256, 1200.0, 0.005, 12000000.0, 0.25, 65535.0},
    {"GODP", 1044, 250.0, 7.0, 12000000.0, 7.0, 262143.0},
    {"TRE4", 4096, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0},
    {"QMHS", 512, 2400.0, 0.0025, 12000000.0, 0.125, 65535.0},
}};

// QCAM网口设备按CCD型号选择的采集参数；11620为设备未提供有效CCD型号时的默认配置,使用UDP连接，SDK属于UDP Client。
static constexpr std::array<QcamCcdConfig, 6> QCAM_CCD_CONFIGS = {{
    {"QCAM-11620", "11620", 512, 500.0, 0.0225, 12000000.0, 0.8925, 920000.0, true},
    {"QCAM-17112", "17112", 1152, 25000.0, 0.006, 12000000.0, 0.0156, 4095.0, false},
    {"QCAM-1201", "1201", 1080, 30000.0, 0.00323, 12000000.0, 0.02677, 4095.0, false},
    {"QCAM-12601", "12601", 1044, 1600.0, 0.875, 12000000.0, 0.875, 262143.0, false},
    {"QCAM-13496", "13496", 4096, 4800.0, 0.01125, 12000000.0, 0.873, 65535.0, false},
    {"QCAM-7031", "7031", 1044, 300.0, 4.8, 12000000.0, 4.8, 262143.0, false},
}};

// QCAT网口设备按CCD型号选择的采集参数；使用TCP连接，SDK属于TCP Client
static constexpr std::array<QcamCcdConfig, 2> QCAT_CCD_CONFIGS = {{
    {"QCAT-1402", "1402", 2112, 30000.0, 0.01823, 143165.0, 0.0317, 65535.0, false},
    {"QCAT-1201", "1201", 1080, 30000.0, 0.00323, 143165.0, 0.02677, 4095.0, false},
}};

// 拉曼列表 [型号代号，激发波长，像素个数，积分时间时钟数，最小积分时间，最大积分时间，最小读出时间（一次完整光谱时间），最大强度值，最大激光功率]
static constexpr std::array<RamanModelConfig, 8> RAMAN_MODEL_CONFIGS = {{
    {"V7BP", 785, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 500},
    {"B5AP", 532, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 100},
    {"B5BP", 532, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 100},
    {"B5CP", 532, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 100},
    {"B7AP", 785, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 500},
    {"B7BP", 785, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 500},
    {"B7CP", 785, 2048, 2400.0, 0.0225, 12000000.0, 0.8925, 65535.0, 500},
    {"BAAP", 1064, 512, 1200.0, 0.005, 12000000.0, 0.25, 65535.0, 500},
}};

} // namespace terra::core
