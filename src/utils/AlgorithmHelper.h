#pragma once

#include "../../include/terra/terra_status.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

/*
 * 算法辅助工具
 * 包含：固件版本检查、波长计算、校正系数命令负载格式化等功能
 * #include "AlgorithmHelper.h"

using namespace terra::utils;

int main() {
    // 检查固件支持
    bool supported = AlgorithmHelper::checkSupportedBoarderControl("240.1-1.0");

    // 计算波长
    std::vector<double> coeffs = {1.5, 0.2, 0.01};
    double wavelength = AlgorithmHelper::getWavelengthFromCoeffs(5.0, coeffs);

    return 0;
}
 */

namespace terra
{
namespace utils
{
class AlgorithmHelper
{
  public:
    /**
     * 检查固件版本是否支持边界控制
     * 版本格式：mainBoard.x-firmware.y 或 YYYY-MM-DD
     *
     * @param firmwareVersion 固件版本字符串
     *        示例："240.1-1.0" 或 "2024-04-27"
     * @return mainBoard >= 240时返回true，否则返回false
     *
     * 使用示例：
     *   bool supported = AlgorithmHelper::checkSupportedBoarderControl("240.1-1.0");
     */
    static bool checkSupportedBoarderControl(const std::string &firmwareVersion);

    /**
     * 根据多项式系数计算波长
     * 计算公式：wavelength = c0 + c1*n + c2*n^2 + ... + cn*n^n
     *
     * @param n 输入参数（自变量）
     * @param coeffs 多项式系数向量，按从低到高次幂排列
     *        示例：coeffs[0]=c0, coeffs[1]=c1, coeffs[2]=c2, ...
     * @return 计算得到的波长值
     *
     * 使用示例：
     *   std::vector<double> coeffs = {1.5, 0.2, 0.01};
     *   double wavelength = AlgorithmHelper::getWavelengthFromCoeffs(5.0, coeffs);
     *   // 结果：1.5 + 0.2*5 + 0.01*25 = 2.75
     */
    static double getWavelengthFromCoeffs(double n, const std::vector<double> &coeffs);

    // 将浮点校正系数格式化为不超过设备命令负载上限的ASCII文本。
    static terra_status_t formatCoefficientPayload(double value, size_t maxPayloadBytes, std::string &payload);

    /**
     * 解析设备返回的CCD频率文本。
     *
     * 协议格式为数值后跟 K，例如“25000K”。
     *
     * @param frequencyText 设备返回的CCD频率文本。
     * @param integrationRatio 成功时写入解析出的积分时间换算比例。
     * @return 格式合法且比例大于零时返回true。
     */
    static bool parseCcdFrequency(const std::string &frequencyText, double &integrationRatio);

    /**
     * @brief 解析多缓存光谱仪原始帧末尾的 24 字节帧信息。
     *
     * 原始帧尾按设备传输字序重排，解析后格式为
     * LQOPTICS20 + 4 字节积分时间计数 + 4 字节帧索引 + 26QCAM。
     *
     * @param rawFrame [in] 原始帧首地址。
     * @param frameBytes [in] 原始帧总字节数。
     * @param integrationTicks [out] 大端积分时间计数值。
     * @param frameIndex [out] 大端设备帧索引。
     * @return 帧尾标识和长度均合法时返回 true。
     */
    static bool parseBufferedFrameTail(const uint8_t *rawFrame, size_t frameBytes, uint32_t &integrationTicks,
                                       uint32_t &frameIndex);
};

} // namespace utils
} // namespace terra
