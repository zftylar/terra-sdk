/**
 * @file SingleFrameSpectrometerExample.h
 * @brief 面向 SDK 用户的单帧光谱仪采集与帧率统计示例。
 *
 * 本示例只依赖公开头文件 terra.hpp，不访问 SDK 内部驱动、传输层或协议层。
 * 用户可以将本类作为自己应用中“设备业务类”的起点，再根据实际需求增加
 * 校正参数、触发、TEC 或连续采集等功能。
 */
#pragma once

#include <terra/terra.hpp>

/** 单帧光谱采集的吞吐统计结果。 */
struct ThroughputResult
{
    /** 测量窗口内成功返回且数据非空的光谱帧数。 */
    int frames = 0;

    /** 从开始计时到最后一次采集返回的实际耗时，单位为毫秒。 */
    double elapsedMs = 0.0;

    /** 平均采集帧率，计算公式为 frames / (elapsedMs / 1000)。 */
    double fps = 0.0;

    /** 每个成功光谱帧的平均耗时，单位为毫秒/帧。 */
    double averageFrameMs = 0.0;
};

/**
 * 单帧光谱仪用户示例类。
 *
 * 推荐使用顺序：
 *
 * 1. 通过 terra::Sdk::scan() 获取设备；
 * 2. 调用 terra_spectrometer_supports_frame_buffer() 确认设备不支持多帧缓存；
 * 3. 将 terra::Device 移动到本类构造函数；
 * 4. 调用 initialize() 完成上电、采集配置和预热；
 * 5. 调用 measureFrameRate() 或扩展自己的采集业务；
 * 6. 调用 close()。即使遗漏，terra::Device 析构时仍会关闭设备句柄。
 *
 * @note 本类拥有传入的设备句柄，因此禁止复制。
 * @note 本类不是线程安全类，不应从多个线程同时操作同一个实例。
 */
class SingleFrameSpectrometerExample
{
  public:
    /**
     * 接管由 terra::Sdk::scan() 返回的单帧光谱仪设备。
     *
     * @param device 已打开且有效的设备对象。调用方必须使用 std::move(device)
     *               转移所有权，转移后不得继续使用原 device。
     */
    explicit SingleFrameSpectrometerExample(terra::Device device);

    /** 禁止复制，避免同一设备句柄被两个对象重复关闭。 */
    SingleFrameSpectrometerExample(const SingleFrameSpectrometerExample &) = delete;
    /** 禁止复制赋值，设备所有权只能移动。 */
    SingleFrameSpectrometerExample &operator=(const SingleFrameSpectrometerExample &) = delete;

    /**
     * 初始化光谱仪并采集一帧预热数据。
     *
     * 初始化步骤包括：设置积分时间、按设备能力开启主板电源并采集预热帧。单帧设备
     * 不设置设备端多帧缓存；平均次数、触发和 TEC 等型号差异参数由用户按需设置。
     * 预热帧用于消除首次分配和设备首次采集对后续帧率统计的影响。
     *
     * @param integrationTimeMs 积分时间，单位毫秒，必须大于 0；默认 2.5 ms。
     * @return 成功返回 TERRA_OK，否则返回首次失败的 SDK 错误状态。
     */
    terra::Status initialize(double integrationTimeMs = 2.5);

    /**
     * 在指定时间窗口内循环采集单帧光谱并计算平均帧率。
     *
     * 计时使用 std::chrono::steady_clock，不受系统时间调整影响。每次成功返回且
     * 光谱数据非空时计为一帧。最后一次采集可能略微超过目标截止时间，因此实际
     * 耗时通常会比 durationMs 稍长。
     *
     * @param durationMs 目标测量时间，单位毫秒，必须大于 0。
     * @return 成功时包含帧数、实际耗时、平均 FPS 和平均单帧耗时；参数错误或
     *         采集准备错误时返回对应 SDK 状态。
     */
    terra::Result<ThroughputResult> measureFrameRate(int durationMs);

    /**
     * 关闭主板电源并释放设备句柄。
     *
     * 可以重复调用。若主板断电失败，仍会继续关闭设备句柄，并优先返回断电错误。
     *
     * @return 主板断电或设备关闭过程中出现的第一个错误；全部成功返回 TERRA_OK。
     */
    terra::Status close();

  private:
    /**
     * 通过公开的 terra::Device::spectrum() 获取一帧光谱。
     *
     * @return 成功时返回由 std::vector<double> 管理的像素数据。
     */
    terra::Result<std::vector<double>> acquireSpectrum() const;

    /** 当前示例独占的 SDK 设备对象，负责句柄的 RAII 释放。 */
    terra::Device device_;

    // 记录是否已经成功开启主板电源，关闭时据此决定是否发送断电命令。
    bool motherboardPowered_ = false;
};
