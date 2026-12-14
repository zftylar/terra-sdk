/**
 * @file test_cpp_api_compile.cpp
 * @brief Compile-only coverage for the public terra.hpp wrapper.
 */
#include <terra/terra.hpp>

#include <type_traits>

static_assert(!std::is_copy_constructible<terra::Device>::value, "Device must not duplicate an owning device handle");
static_assert(std::is_move_constructible<terra::Device>::value, "Device must support ownership transfer");
static_assert(!std::is_copy_constructible<terra::Sdk>::value, "Sdk must have one process-level owner");
static_assert(std::is_move_constructible<terra::Sdk>::value, "Sdk must support Result<Sdk> return values");

/** Instantiates representative wrapper calls without executing them. */
void compilePublicCppApi(terra::Device &device)
{
    terra::AcquisitionConfig config;
    (void)device.configure(config);
    (void)device.info();
    (void)device.deviceType();
    (void)device.capabilities();
    (void)device.vendorId();
    (void)device.productId();
    (void)device.spectrum();
    (void)device.pixelCount();
    (void)device.maxIntensity();
    (void)device.minReadDataTimeMs();
    (void)device.integrationRatio();
    (void)device.maxLaserPowerMw();
    (void)device.setExcitedWaveLength("785,830");
    (void)device.getExcitedWaveLength();
    (void)device.setLaserPowerCalibration(std::vector<int32_t>{1200, 2400, 3600, 4800});
    (void)device.laserPowerCalibration();
    (void)device.motherboardPowerState();
    (void)device.getCCDTECTemperature();
    (void)device.wavelengthCalibration();
    (void)device.nonlinearCalibration();
    (void)device.ramanShiftCalibration();
    (void)device.yAxisCalibration();
}
