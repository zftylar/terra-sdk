#include "core/SpectrumProcessor.h"
#include "utils/StrayLightPoints.h"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
using terra::core::SpectrumProcessor;

// 验证依赖组合、逐阶段回退、负值、背景失效和点位编码，不连接设备。
int main()
{
    SpectrumProcessor processor;
    double background[20];
    std::fill(background, background + 20, 10.0);
    assert(processor.setBackground(background, 20, true, false, 20) == TERRA_OK);
    processor.setEnabled(TERRA_PROCESS_NONLINEAR, true);
    processor.setEnabled(TERRA_PROCESS_DARK_CURRENT, true);
    processor.setEnabled(TERRA_PROCESS_STRAY_LIGHT, true);
    auto state = processor.snapshot();
    state.nonlinear = {2.0};
    state.strayPoints = {1, 20};
    terra_spectrum_processing_info_t info = {};
    for (uint32_t flags = 0; flags < 16; ++flags)
    {
        state.flags = flags;
        const bool dependent = flags & (TERRA_PROCESS_NONLINEAR | TERRA_PROCESS_STRAY_LIGHT);
        const bool valid = !dependent || (flags & TERRA_PROCESS_BACKGROUND);
        assert((SpectrumProcessor::validate(state, 20, info) == TERRA_OK) == valid);
        if (valid)
        {
            std::vector<double> spectrum(20, 30.0);
            SpectrumProcessor::process(state, spectrum, info);
            assert(info.processing_status == TERRA_OK && info.applied_flags == flags);
        }
    }
    state.flags = TERRA_PROCESS_BACKGROUND | TERRA_PROCESS_NONLINEAR | TERRA_PROCESS_STRAY_LIGHT;
    state.nonlinear = {1.0, 1.0};
    std::vector<double> spectrum(20, 11.0);
    spectrum[19] = 9.0; // 扣背景后为-1，分母为0；前19点已计算但不得部分提交。
    SpectrumProcessor::process(state, spectrum, info);
    assert(info.failed_stage == TERRA_PROCESS_NONLINEAR && info.applied_flags == TERRA_PROCESS_BACKGROUND);
    assert(spectrum.front() == 1.0 && spectrum.back() == -1.0);
    processor.clearBackground();
    state = processor.snapshot();
    assert(state.flags & TERRA_PROCESS_BACKGROUND);
    assert(SpectrumProcessor::validate(state, 20, info) == TERRA_ERR_BACKGROUND_REQUIRED);
    assert(processor.setBackground(background, 20, false, false, 20) == TERRA_OK);
    assert(processor.setBackground(nullptr, 0, true, false, 0) == TERRA_OK);
    state = processor.snapshot();
    state.inverted = true;
    assert(SpectrumProcessor::validate(state, 20, info) == TERRA_ERR_BACKGROUND_MISMATCH);
    assert(processor.setBackground(background, 19, true, false, 20) == TERRA_ERR_INVALID_PARAM);
    state = {};
    state.flags = TERRA_PROCESS_DARK_CURRENT;
    spectrum.assign(20, -5);
    spectrum.back() = -10;
    SpectrumProcessor::process(state, spectrum, info);
    assert(spectrum.back() < 0 && info.applied_flags == TERRA_PROCESS_DARK_CURRENT);
    state = {};
    state.flags = TERRA_PROCESS_BACKGROUND | TERRA_PROCESS_STRAY_LIGHT;
    state.background.assign(20, 0);
    state.strayPoints = {1, 2};
    spectrum.assign(20, 10);
    spectrum[0] = 2;
    spectrum[1] = 4;
    SpectrumProcessor::process(state, spectrum, info);
    assert(spectrum[0] == -1 && spectrum[2] == 7 && info.applied_flags == state.flags);
    // 全0000表示无需杂散光校正：保留请求标志，不标记已执行，保留前序结果。
    state.strayPoints.clear();
    spectrum.assign(20, 10);
    state.background.assign(20, 2);
    assert(SpectrumProcessor::validate(state, 20, info) == TERRA_OK);
    SpectrumProcessor::process(state, spectrum, info);
    assert(spectrum.front() == 8 && spectrum.back() == 8);
    assert(info.requested_flags == state.flags && info.applied_flags == TERRA_PROCESS_BACKGROUND);
    assert(info.failed_stage == TERRA_PROCESS_NONE && info.processing_status == TERRA_OK);
    state.strayPoints = {21};
    assert(SpectrumProcessor::validate(state, 20, info) == TERRA_ERR_PROCESSING_PARAMETERS);
    std::string text;
    std::vector<int> points;
    assert(terra::utils::encodeStrayLightPoints({501, 1, 9999}, text) == TERRA_OK && text == "0501000199990000");
    assert(terra::utils::decodeStrayLightPoints(text, points) == TERRA_OK && points == std::vector<int>({501, 1, 9999}));
    assert(terra::utils::decodeStrayLightPoints("0000000000000000", points) == TERRA_OK && points.empty());
    assert(terra::utils::decodeStrayLightPoints("0501oops", points) == TERRA_ERR_INVALID_RESPONSE);
    assert(terra::utils::encodeStrayLightPoints({0}, text) == TERRA_ERR_INVALID_PARAM);
    std::cout << "PASS spectrum processing dependencies, rollback, negative values, background and stray points" << std::endl;
}
