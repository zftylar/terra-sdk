#include <terra/terra.h>
#include "drivers/spectrometer/usb/GODPSpectrometer.h"
#include "facade/HandleRegistry.h"
#include "drivers/interfaces/IBufferedSpectrometer.hpp"
#include <cassert>
#include <iostream>

// 完全模拟采集和参数，不连接 USB、不发射激光。
class ProcessingDevice : public terra::driver::GODPSpectrometer
{
  public:
    // 基础类保留队列，仅覆盖测试使用的设备操作。
    ProcessingDevice() : GODPSpectrometer(std::make_shared<terra::core::ModelProfile>(), nullptr)
    {
    }

    // 启动公共接口所需的设备命令队列。
    terra_status_t open() override
    {
        return deviceOperationExecutor().start();
    }

    // 释放测试队列。
    terra_status_t close() override
    {
        deviceOperationExecutor().shutdown();
        return TERRA_OK;
    }

    // 模拟固定像素布局。
    terra_status_t getPixelCount(int &pixels) const override
    {
        pixels = 20;
        return TERRA_OK;
    }

    // 模拟方向查询。
    terra_status_t getSpectrumInversion(bool &value) override
    {
        value = false;
        return TERRA_OK;
    }

    // 模拟身份，选择默认暗电流算法。
    terra_status_t getSerialNumber(std::string &value) override
    {
        value = "RAPI-TEST";
        return TERRA_OK;
    }

    // 模拟不需要坏点修复。
    terra_status_t getBadPixels(std::vector<int> &points) override
    {
        points.clear();
        return TERRA_OK;
    }

    // 模拟积分时间设置成功。
    terra_status_t setIntegrationTime(double) override
    {
        return TERRA_OK;
    }

    // 提供非线性分母恒为2的系数。
    terra_status_t getNonlinearCalibrationCoefficient(std::vector<double> &values) override
    {
        values = {2.0};
        return TERRA_OK;
    }

    // 提供两个一起始杂散光锚点。
    terra_status_t getStrayLightPoints(std::vector<int> &values) override
    {
        values = {1, 2};
        return TERRA_OK;
    }

    // 采集一条递增光谱，统计实际采集次数。
    terra_status_t getSpectrum(std::vector<double> &values) override
    {
        ++reads;
        values.resize(20);
        for (int i = 0; i < 20; ++i)
        {
            values[i] = 20.0 + i;
        }
        return TERRA_OK;
    }

    // 两帧采用同样的原始数据。
    terra_status_t getSpectraFromFrameBuffer(std::vector<std::vector<double>> &values, bool) override
    {
        values.resize(2);
        getSpectrum(values[0]);
        return getSpectrum(values[1]);
    }

    // 模拟带帧信息的两帧数据。
    terra_status_t getSpectraInfoFromFrameBuffer(std::vector<terra::driver::SpectrumFrameInfo> &frames, bool) override
    {
        frames.resize(2);
        for (size_t i = 0; i < frames.size(); ++i)
        {
            getSpectrum(frames[i].spectrum);
            frames[i].frameIndex = static_cast<uint32_t>(i);
            frames[i].integrationTimeMs = 10;
        }
        return TERRA_OK;
    }

    // 模拟一次连续回调，无额外线程。
    terra_status_t startSpectrumStreaming(const SpectrumCallback &callback) override
    {
        std::vector<double> values;
        getSpectrum(values);
        callback(values);
        return TERRA_OK;
    }

    int reads = 0; // 统计前置校验是否阻止了实际采集。
};

// 检查回调元数据及结果。
void onProcessedSpectrum(terra_handle_t, const double *data, int32_t length,
                         const terra_spectrum_processing_info_t *info, void *context)
{
    assert(length == 20 && data[0] == -0.25 && info->applied_flags == 11 && info->processing_status == 0);
    ++*static_cast<int *>(context);
}

// 验证单次、多帧、帧信息和连续回调使用统一流水线，及修改积分时间后继续使用原背景。
int main()
{
    auto driver = std::make_shared<ProcessingDevice>();
    auto device = std::make_shared<terra::core::LogicalDevice>(driver);
    assert(device->open() == TERRA_OK);
    const auto handle = terra::facade::HandleRegistry::instance().allocate(device);
    double spectrum[40] = {};
    int pixels = 20;
    terra_spectrum_processing_info_t info = {};
    assert(terra_get_spectrum(handle, spectrum, &pixels, &info) == TERRA_OK && info.applied_flags == 0 && spectrum[0] == 20);
    assert(terra_spectrum_set_background(handle, nullptr, 0, 1) == TERRA_OK);
    const int before = driver->reads;
    assert(terra_get_spectrum(handle, spectrum, &pixels, &info) == TERRA_ERR_BACKGROUND_REQUIRED);
    assert(driver->reads == before && info.failed_stage == TERRA_PROCESS_BACKGROUND);
    double background[20];
    std::fill(background, background + 20, 10.0);
    assert(terra_spectrum_set_background(handle, background, 20, 1) == TERRA_OK);
    assert(terra_spectrum_set_nonlinear_enabled(handle, 1) == TERRA_OK);
    assert(terra_spectrum_set_stray_light_enabled(handle, 1) == TERRA_OK);
    assert(terra_get_spectrum(handle, spectrum, &pixels, &info) == TERRA_OK);
    assert(spectrum[0] == -0.25 && info.applied_flags == 11);
    terra_spectrum_processing_info_t infos[2] = {};
    int frames = 2;
    assert(terra_get_spectra_from_frame_buffer(handle, spectrum, &frames, &pixels, 1, infos) == TERRA_OK);
    assert(frames == 2 && spectrum[20] == -0.25 && infos[1].applied_flags == 11);
    terra_spectrum_frame_info_t metadata[2] = {};
    frames = 2;
    assert(terra_get_spectra_info_from_frame_buffer(handle, spectrum, metadata, &frames, &pixels, 1, infos) == TERRA_OK);
    assert(metadata[1].frame_index == 1 && infos[1].applied_flags == 11);
    int callbacks = 0;
    assert(terra_start_spectrum_streaming(handle, onProcessedSpectrum, &callbacks) == TERRA_OK && callbacks == 1);
    assert(terra_set_integration_time(handle, 10) == TERRA_OK);
    assert(terra_get_spectrum(handle, spectrum, &pixels, &info) == TERRA_OK);
    assert(spectrum[0] == -0.25 && info.applied_flags == 11 && info.processing_status == TERRA_OK);
    // 再次修改积分时间，不重新设置背景，处理结果仍使用原来的背景和开关。
    assert(terra_set_integration_time(handle, 20) == TERRA_OK);
    assert(terra_get_spectrum(handle, spectrum, &pixels, &info) == TERRA_OK);
    assert(spectrum[0] == -0.25 && info.applied_flags == 11 && info.processing_status == TERRA_OK);
    assert(device->close() == TERRA_OK);
    terra::facade::HandleRegistry::instance().release(handle);
    terra_shutdown();
    std::cout << "PASS spectrum processing C API and callback metadata" << std::endl;
}




