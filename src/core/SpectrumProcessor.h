#pragma once
#include "../../include/terra/terra_types.h"
#include "../../include/terra/terra_status.h"
#include <algorithm>
#include <cmath>
#include <mutex>
#include <numeric>
#include <string>
#include <vector>

namespace terra
{
namespace core
{
// 每个连接独立持有的软件处理器；配置复制后整帧处理不再访问设备。
class SpectrumProcessor
{
  public:
    struct Snapshot
    {
        uint32_t flags = 0; // 本次请求步骤。
        std::vector<double> background; // 当前设备输出方向下的背景。
        std::vector<double> nonlinear; // 非线性多项式系数，低阶在前。
        std::vector<int> strayPoints; // 一起始杂散光点位。
        bool backgroundInverted = false; // 设置背景时的方向。
        bool inverted = false; // 当前方向。
        std::string serial; // 暗电流算法使用的设备型号。
    };

    // 原子更新背景和开关，空指针只改变开关。
    terra_status_t setBackground(const double *data, int length, bool enabled, bool inverted, int pixels)
    {
        if ((data == nullptr && length != 0) || (data != nullptr && (length <= 0 || length != pixels)))
        {
            return TERRA_ERR_INVALID_PARAM;
        }
        std::vector<double> background;
        if (data)
        {
            background.assign(data, data + length);
            if (!finite(background))
            {
                return TERRA_ERR_INVALID_PARAM;
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (data)
        {
            state_.background.swap(background);
            state_.backgroundInverted = inverted;
        }
        state_.flags = enabled ? state_.flags | TERRA_PROCESS_BACKGROUND : state_.flags & ~TERRA_PROCESS_BACKGROUND;
        return TERRA_OK;
    }

    // 修改处理开关，不提前要求用户已经设置背景。
    void setEnabled(uint32_t flag, bool enabled)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_.flags = enabled ? state_.flags | flag : state_.flags & ~flag;
    }

    // 显式清空软件背景，保留所有开关；设置积分时间不调用此方法。
    void clearBackground()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        state_.background.clear();
    }

    // 获取当前处理配置副本，用于单帧或整批一致性。
    Snapshot snapshot() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return state_;
    }

    // 检查背景、步骤依赖和算法参数，不修改任何光谱。
    static terra_status_t validate(const Snapshot &s, int pixels, terra_spectrum_processing_info_t &info)
    {
        info = {};
        info.requested_flags = s.flags;
        uint32_t stage = TERRA_PROCESS_NONE;
        terra_status_t status = TERRA_OK;
        if ((s.flags & (TERRA_PROCESS_NONLINEAR | TERRA_PROCESS_STRAY_LIGHT)) && !(s.flags & TERRA_PROCESS_BACKGROUND))
        {
            stage = s.flags & TERRA_PROCESS_NONLINEAR ? TERRA_PROCESS_NONLINEAR : TERRA_PROCESS_STRAY_LIGHT;
            status = TERRA_ERR_PROCESSING_DEPENDENCY;
        }
        else if ((s.flags & TERRA_PROCESS_BACKGROUND) && s.background.empty())
        {
            stage = TERRA_PROCESS_BACKGROUND;
            status = TERRA_ERR_BACKGROUND_REQUIRED;
        }
        else if ((s.flags & TERRA_PROCESS_BACKGROUND)
                 && (s.background.size() != static_cast<size_t>(pixels) || s.inverted != s.backgroundInverted))
        {
            stage = TERRA_PROCESS_BACKGROUND;
            status = TERRA_ERR_BACKGROUND_MISMATCH;
        }
        else if ((s.flags & TERRA_PROCESS_NONLINEAR) && (s.nonlinear.empty() || !finite(s.nonlinear)
                 || std::all_of(s.nonlinear.begin(), s.nonlinear.end(), [](double v) { return v == 0; })))
        {
            stage = TERRA_PROCESS_NONLINEAR;
            status = TERRA_ERR_PROCESSING_PARAMETERS;
        }
        else if ((s.flags & TERRA_PROCESS_DARK_CURRENT) && pixels < 20)
        {
            stage = TERRA_PROCESS_DARK_CURRENT;
            status = TERRA_ERR_PROCESSING_PARAMETERS;
        }
        else if (s.flags & TERRA_PROCESS_STRAY_LIGHT)
        {
            if (s.strayPoints.size() > 4
                || std::any_of(s.strayPoints.begin(), s.strayPoints.end(), [pixels](int p) { return p < 1 || p > pixels; }))
            {
                stage = TERRA_PROCESS_STRAY_LIGHT;
                status = TERRA_ERR_PROCESSING_PARAMETERS;
            }
        }
        info.failed_stage = stage;
        info.processing_status = status;
        return status;
    }

    // 每阶段成功后才提交，失败则保留失败前的数据和已执行标志。
    static void process(const Snapshot &s, std::vector<double> &spectrum, terra_spectrum_processing_info_t &info)
    {
        info = {};
        info.requested_flags = s.flags;
        for (uint32_t stage = TERRA_PROCESS_BACKGROUND; stage <= TERRA_PROCESS_STRAY_LIGHT; stage <<= 1)
        {
            if (!(s.flags & stage))
            {
                continue;
            }
            // 全0000解码为空点位，表示设备无需杂散光校正，不标记为已执行。
            if (stage == TERRA_PROCESS_STRAY_LIGHT && s.strayPoints.empty())
            {
                continue;
            }
            std::vector<double> next = spectrum;
            if (stage == TERRA_PROCESS_BACKGROUND)
            {
                for (size_t i = 0; i < next.size(); ++i)
                {
                    next[i] -= s.background[i];
                }
            }
            else if (stage == TERRA_PROCESS_NONLINEAR)
            {
                for (double &value : next)
                {
                    double denominator = 0;
                    for (auto coefficient = s.nonlinear.rbegin(); coefficient != s.nonlinear.rend(); ++coefficient)
                    {
                        denominator = denominator * value + *coefficient;
                    }
                    if (!std::isfinite(denominator) || denominator == 0)
                    {
                        info.failed_stage = stage;
                        info.processing_status = TERRA_ERR_PROCESSING_PARAMETERS;
                        return;
                    }
                    value /= denominator;
                }
            }
            else if (stage == TERRA_PROCESS_DARK_CURRENT)
            {
                if (s.serial.find("GODP") != std::string::npos)
                {
                    const double first = std::accumulate(next.begin(), next.begin() + 4, 0.0) / 4.0;
                    const double last = std::accumulate(next.end() - 10, next.end(), 0.0) / 10.0;
                    for (size_t i = 0; i < next.size(); ++i)
                    {
                        // 沿用旧 GODP 首4尾10点线性基线；保留浮点及负值。
                        next[i] -= first + (last - first) * (static_cast<double>(i) + 1.0 - 2.0)
                            / (static_cast<double>(next.size()) - 5.0 - 2.0);
                    }
                }
                else
                {
                    std::vector<double> sorted = next;
                    std::sort(sorted.begin(), sorted.end());
                    const double baseline = std::accumulate(sorted.begin(), sorted.begin() + 20, 0.0) / 20.0;
                    for (double &value : next)
                    {
                        value -= baseline;
                    }
                }
            }
            else
            {
                double baseline = 0;
                for (int point : s.strayPoints)
                {
                    baseline += spectrum[static_cast<size_t>(point - 1)];
                }
                baseline /= static_cast<double>(s.strayPoints.size());
                for (double &value : next)
                {
                    value -= baseline;
                }
            }
            if (!finite(next))
            {
                info.failed_stage = stage;
                info.processing_status = TERRA_ERR_PROCESSING_PARAMETERS;
                return;
            }
            spectrum.swap(next);
            info.applied_flags |= stage;
        }
    }

  private:
    // 检查输入数据是否全为有限值。
    static bool finite(const std::vector<double> &values)
    {
        return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
    }

    mutable std::mutex mutex_; // 保护当前连接的软件配置。
    Snapshot state_; // 三项校正、背景数据及扣除开关。
};
}
}
