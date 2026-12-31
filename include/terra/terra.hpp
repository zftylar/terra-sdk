/**
 * @file terra.hpp
 * @brief Header-only C++17 convenience wrapper for the stable terra.h C ABI.
 */
#pragma once

#include "terra.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace terra
{
/** Wraps a terra_status_t returned by the C API. */
class Status
{
  public:
    Status() = default;
    Status(terra_status_t code) : code_(code)
    {
    }

    /** Returns true when the operation succeeded. */
    bool ok() const noexcept
    {
        return code_ >= TERRA_OK;
    }
    /** Supports direct success checks such as if (status). */
    explicit operator bool() const noexcept
    {
        return ok();
    }
    /** Returns the original C API status code. */
    terra_status_t code() const noexcept
    {
        return code_;
    }
    /** Returns the SDK error description. */
    std::string message() const
    {
        std::array<char, 128> buffer{};
        terra_get_error_string(code_, buffer.data(), static_cast<int>(buffer.size()));
        return buffer.data();
    }

  private:
    terra_status_t code_ = TERRA_OK;
};

/** Holds either a C++ value or a terra_status_t failure. */
template <typename T> class Result
{
  public:
    /** Creates a successful result. */
    static Result success(T value)
    {
        return Result(Status{}, std::move(value));
    }
    /** Creates a failed result. */
    static Result failure(terra_status_t code)
    {
        return Result(Status{code}, std::nullopt);
    }

    /** Returns true when a value is available. */
    bool ok() const noexcept
    {
        return status_.ok();
    }
    /** Supports direct success checks such as if (result). */
    explicit operator bool() const noexcept
    {
        return ok();
    }
    /** Returns operation status. */
    const Status &status() const noexcept
    {
        return status_;
    }
    /** Returns the contained value. Call only after ok(). */
    T &value()
    {
        return *value_;
    }
    /** Returns the contained value. Call only after ok(). */
    const T &value() const
    {
        return *value_;
    }

  private:
    Result(Status status, std::optional<T> value) : status_(status), value_(std::move(value))
    {
    }

    Status status_;
    std::optional<T> value_;
};

/** C++采集设置，优先映射到terra.h中的原子参数事务。 */
struct AcquisitionConfig
{
    double integrationTimeMs = 100.0;
    int averageCount = 1;
    terra_trigger_mode_t triggerMode = TERRA_TRIGGER_FREE;
    int frameBufferCount = 0;
    bool triggerDelayEnabled = false;
    double triggerDelayMs = 0.0;
};

/** Frame-buffer state returned by the spectrometer. */
struct FrameBufferStatus
{
    bool complete = false;
    int frameCount = 0;
};

/** Move-only RAII wrapper around one terra_handle_t. */
class Device
{
  public:
    /** Takes ownership of an open C API device handle. */
    explicit Device(terra_handle_t handle = 0) noexcept : handle_(handle)
    {
    }
    ~Device()
    {
        close();
    }

    Device(const Device &) = delete;
    Device &operator=(const Device &) = delete;

    Device(Device &&other) noexcept : handle_(other.release()), pixelCount_(std::exchange(other.pixelCount_, 0))
    {
    }
    Device &operator=(Device &&other) noexcept
    {
        if (this != &other)
        {
            close();
            handle_ = other.release();
            pixelCount_ = std::exchange(other.pixelCount_, 0);
        }
        return *this;
    }

    /** Returns the underlying C API handle without transferring ownership. */
    terra_handle_t handle() const noexcept
    {
        return handle_;
    }
    /** Returns true when this object owns a device handle. */
    bool valid() const noexcept
    {
        return handle_ != 0;
    }

    /** Closes the device handle. Safe to call more than once. */
    Status close() noexcept
    {
        if (!valid())
        {
            return {};
        }
        const auto handle = release();
        return terra_close_device(handle);
    }

    /** Returns device metadata. */
    Result<terra_device_info_t> info() const
    {
        terra_device_info_t value{};
        const auto status = terra_get_device_info(handle_, &value);
        if (status == TERRA_OK && value.pixel_count > 0)
        {
            pixelCount_ = value.pixel_count;
        }
        return status == TERRA_OK ? Result<terra_device_info_t>::success(value) : Result<terra_device_info_t>::failure(status);
    }

    /** 获取设备类型，不会向设备发送通信命令。 */
    Result<terra_device_type_t> deviceType() const
    {
        terra_device_type_t value = TERRA_DEV_UNKNOWN;
        const auto status = terra_get_device_type(handle_, &value);
        return status == TERRA_OK ? Result<terra_device_type_t>::success(value) : Result<terra_device_type_t>::failure(status);
    }

    /** Returns device capabilities. */
    Result<terra_capability_t> capabilities() const
    {
        terra_capability_t value = TERRA_CAP_NONE;
        const auto status = terra_get_capabilities(handle_, &value);
        return status == TERRA_OK ? Result<terra_capability_t>::success(value) : Result<terra_capability_t>::failure(status);
    }

    /** 获取 USB 厂商 ID（VID）。 */
    Result<uint16_t> vendorId() const
    {
        uint16_t value = 0;
        const auto status = terra_get_vid(handle_, &value);
        return status == TERRA_OK ? Result<uint16_t>::success(value) : Result<uint16_t>::failure(status);
    }

    /** 获取 USB 产品 ID（PID）。 */
    Result<uint16_t> productId() const
    {
        uint16_t value = 0;
        const auto status = terra_get_pid(handle_, &value);
        return status == TERRA_OK ? Result<uint16_t>::success(value) : Result<uint16_t>::failure(status);
    }

    /** 按顺序应用采集设置；连续采集时各设置会在安全采集边界排队执行。 */
    Status configure(const AcquisitionConfig &config) const
    {
        terra_status_t status = terra_set_integration_time(handle_, config.integrationTimeMs);
        bool pending = status == TERRA_STATUS_PENDING;
        if (status < TERRA_OK)
        {
            return status;
        }

        status = terra_spectrometer_set_average_count(handle_, config.averageCount);
        pending = pending || status == TERRA_STATUS_PENDING;
        if (status < TERRA_OK)
        {
            return status;
        }

        status = terra_spectrometer_set_trigger_mode(handle_, config.triggerMode);
        pending = pending || status == TERRA_STATUS_PENDING;
        if (status < TERRA_OK)
        {
            return status;
        }

        if (config.frameBufferCount > 0)
        {
            status = terra_spectrometer_set_frame_buffer_count(handle_, config.frameBufferCount);
            pending = pending || status == TERRA_STATUS_PENDING;
            if (status < TERRA_OK)
            {
                return status;
            }
        }

        status = terra_spectrometer_set_trigger_delay(handle_, config.triggerDelayMs);
        pending = pending || status == TERRA_STATUS_PENDING;
        if (status < TERRA_OK)
        {
            return status;
        }

        status = terra_spectrometer_set_trigger_delay_enabled(handle_, config.triggerDelayEnabled ? 1 : 0);
        pending = pending || status == TERRA_STATUS_PENDING;
        if (status < TERRA_OK)
        {
            return status;
        }

        return pending ? TERRA_STATUS_PENDING : TERRA_OK;
    }

    /** Sets spectrometer motherboard power. */
    Status setMotherboardPower(bool enabled) const
    {
        return terra_spectrometer_set_motherboard_power(handle_, enabled ? 1 : 0);
    }

    /** Reads spectrometer motherboard power state. */
    Result<bool> motherboardPowerState() const
    {
        int value = 0;
        const auto status = terra_spectrometer_get_motherboard_power_state(handle_, &value);
        return status == TERRA_OK ? Result<bool>::success(value != 0) : Result<bool>::failure(status);
    }

    /** Acquires one spectrum and owns the returned storage. */
    Result<std::vector<double>> spectrum(terra_spectrum_processing_info_t *processingInfo = nullptr) const
    {
        if (pixelCount_ <= 0)
        {
            const auto deviceInfo = info();
            if (!deviceInfo)
            {
                return Result<std::vector<double>>::failure(deviceInfo.status().code());
            }
        }
        const int capacity = pixelCount_;
        if (capacity <= 0)
        {
            return Result<std::vector<double>>::failure(TERRA_ERR_INVALID_RESPONSE);
        }
        std::vector<double> values(static_cast<size_t>(capacity));
        int length = capacity;
        const auto status = terra_get_spectrum(handle_, values.data(), &length, processingInfo);
        if (status != TERRA_OK)
        {
            return Result<std::vector<double>>::failure(status);
        }
        values.resize(static_cast<size_t>(length));
        return Result<std::vector<double>>::success(std::move(values));
    }

    /** 获取光谱仪像素数。 */
    Result<int> pixelCount() const
    {
        int value = 0;
        const auto status = terra_spectrometer_get_pixel_count(handle_, &value);
        if (status == TERRA_OK)
        {
            pixelCount_ = value;
        }
        return status == TERRA_OK ? Result<int>::success(value) : Result<int>::failure(status);
    }

    /** 获取型号配置的最大有效强度。 */
    Result<double> maxIntensity() const
    {
        double value = 0.0;
        const auto status = terra_spectrometer_get_max_intensity(handle_, &value);
        return status == TERRA_OK ? Result<double>::success(value) : Result<double>::failure(status);
    }

    /** 获取型号配置的最小读出时间，单位毫秒。 */
    Result<double> minReadDataTimeMs() const
    {
        double value = 0.0;
        const auto status = terra_spectrometer_get_min_read_data_time_ms(handle_, &value);
        return status == TERRA_OK ? Result<double>::success(value) : Result<double>::failure(status);
    }

    /** 获取每毫秒对应的设备积分时钟计数。 */
    Result<double> integrationRatio() const
    {
        double value = 0.0;
        const auto status = terra_spectrometer_get_integration_ratio(handle_, &value);
        return status == TERRA_OK ? Result<double>::success(value) : Result<double>::failure(status);
    }

    /** 获取型号配置的最大激光功率，单位毫瓦。 */
    Result<int> maxLaserPowerMw() const
    {
        int value = 0;
        const auto status = terra_laser_get_max_laser_power_mw(handle_, &value);
        return status == TERRA_OK ? Result<int>::success(value) : Result<int>::failure(status);
    }

    /** Clears the device frame buffer. */
    Status clearFrameBuffer() const
    {
        return terra_spectrometer_clear_frame_buffer(handle_);
    }

    /** Checks frame-buffer completion and frame count. */
    Result<FrameBufferStatus> checkFrameBuffer() const
    {
        int complete = 0;
        FrameBufferStatus value;
        const auto status = terra_spectrometer_check_frame_buffer(handle_, &complete, &value.frameCount);
        value.complete = complete != 0;
        return status == TERRA_OK ? Result<FrameBufferStatus>::success(value) : Result<FrameBufferStatus>::failure(status);
    }

    /** 非阻塞查询当前采集批次的光谱是否可读取。 */
    Result<bool> isSpectrumReady() const
    {
        int ready = 0;
        const auto status = terra_spectrometer_is_spectrum_ready(handle_, &ready);
        return status == TERRA_OK ? Result<bool>::success(ready != 0) : Result<bool>::failure(status);
    }

    /** 查询设备是否支持设备端多帧缓存。 */
    Result<bool> supportsFrameBuffer() const
    {
        int supported = 0;
        const auto status = terra_spectrometer_supports_frame_buffer(handle_, &supported);
        return status == TERRA_OK ? Result<bool>::success(supported != 0) : Result<bool>::failure(status);
    }

    /** 设置设备保存的一个或多个激发波长，多个值以英文逗号分隔。 */
    Status setExcitedWaveLength(const std::string &wavelengths) const
    {
        return terra_set_excitation_wavelength(handle_, wavelengths.c_str());
    }

    /** 读取激发波长；设备返回多个波长时仅返回第一个。 */
    Result<int> getExcitedWaveLength() const
    {
        int value = 0;
        const auto status = terra_get_excitation_wavelength(handle_, &value);
        return status == TERRA_OK ? Result<int>::success(value) : Result<int>::failure(status);
    }

    /** 设置四个激光功率校正系数。 */
    Status setLaserPowerCalibration(const std::vector<int32_t> &coefficients) const
    {
        return terra_set_laser_power_calibration(
            handle_, coefficients.empty() ? nullptr : coefficients.data(), static_cast<int>(coefficients.size()));
    }

    /** 获取激光功率校正系数。 */
    Result<std::vector<int32_t>> laserPowerCalibration() const
    {
        std::vector<int32_t> coefficients(4);
        int count = static_cast<int>(coefficients.size());
        const auto status = terra_get_laser_power_calibration(handle_, coefficients.data(), &count);
        if (status != TERRA_OK)
        {
            return Result<std::vector<int32_t>>::failure(status);
        }

        coefficients.resize(static_cast<size_t>(count));
        return Result<std::vector<int32_t>>::success(std::move(coefficients));
    }

    /** 设置四个激光功率标尺锚点，单位毫瓦。 */
    Status setLaserPowerCalibrationAnchors(const std::vector<int32_t> &anchorsMw) const
    {
        return terra_set_laser_power_calibration_anchors(
            handle_, anchorsMw.empty() ? nullptr : anchorsMw.data(), static_cast<int>(anchorsMw.size()));
    }

    /** 获取激光功率标尺锚点，单位毫瓦。 */
    Result<std::vector<int32_t>> laserPowerCalibrationAnchors() const
    {
        std::vector<int32_t> anchors(4);
        int count = static_cast<int>(anchors.size());
        const auto status = terra_get_laser_power_calibration_anchors(handle_, anchors.data(), &count);
        if (status != TERRA_OK)
        {
            return Result<std::vector<int32_t>>::failure(status);
        }

        anchors.resize(static_cast<size_t>(count));
        return Result<std::vector<int32_t>>::success(std::move(anchors));
    }

    /** 开启激光快门。 */
    Status setLaserShutterOn() const
    {
        return terra_laser_set_shutter_on(handle_);
    }

    /** 关闭激光快门。 */
    Status setLaserShutterOff() const
    {
        return terra_laser_set_shutter_off(handle_);
    }

    /** Sets the spectrometer slit description. */
    Status setSlit(const std::string &slit) const
    {
        return terra_spectrometer_set_slit(handle_, slit.c_str());
    }

    /** Reads the spectrometer slit description. */
    Result<std::string> slit() const
    {
        std::array<char, 64> value{};
        const auto status = terra_spectrometer_get_slit(handle_, value.data(), static_cast<int>(value.size()));
        return status == TERRA_OK ? Result<std::string>::success(value.data()) : Result<std::string>::failure(status);
    }

    /** Enables or disables the detector TEC. */
    Status setCcdTecEnabled(bool enabled) const
    {
        return terra_spectrometer_set_ccd_tec_enabled(handle_, enabled ? 1 : 0);
    }

    /** Sets detector TEC target temperature in degrees Celsius. */
    Status setCcdTecTemperature(int celsius) const
    {
        return terra_spectrometer_set_ccd_tec_temperature(handle_, celsius);
    }

    /** Reads the raw 16-byte detector TEC state. */
    Result<std::vector<uint8_t>> ccdTecState() const
    {
        std::vector<uint8_t> value(16);
        int length = static_cast<int>(value.size());
        const auto status = terra_spectrometer_get_ccd_tec_state(handle_, value.data(), &length);
        if (status != TERRA_OK)
        {
            return Result<std::vector<uint8_t>>::failure(status);
        }
        value.resize(static_cast<size_t>(length));
        return Result<std::vector<uint8_t>>::success(std::move(value));
    }

    /** 获取 CCD TEC 当前温度，单位为摄氏度。 */
    Result<float> getCCDTECTemperature() const
    {
        float value = 0.0F;
        const auto status = terra_spectrometer_get_ccd_tec_temperature(handle_, &value);
        return status == TERRA_OK ? Result<float>::success(value) : Result<float>::failure(status);
    }

    /** Sets CCD model text. */
    Status setCcdModel(const std::string &model) const
    {
        return terra_spectrometer_set_ccd_model(handle_, model.c_str());
    }

    /** Reads CCD model text. */
    Result<std::string> ccdModel() const
    {
        return readText(terra_spectrometer_get_ccd_model);
    }

    /** Sets CCD clock-frequency text. */
    Status setCcdFrequency(const std::string &frequency) const
    {
        return terra_spectrometer_set_ccd_frequency(handle_, frequency.c_str());
    }

    /** Reads CCD clock-frequency text. */
    Result<std::string> ccdFrequency() const
    {
        return readText(terra_spectrometer_get_ccd_frequency);
    }

    /** Sets CCD ADC resolution. */
    Status setCcdAdcBits(int bits) const
    {
        return terra_spectrometer_set_ccd_adc_bits(handle_, bits);
    }

    /** Reads CCD ADC resolution. */
    Result<int> ccdAdcBits() const
    {
        int value = 0;
        const auto status = terra_spectrometer_get_ccd_adc_bits(handle_, &value);
        return status == TERRA_OK ? Result<int>::success(value) : Result<int>::failure(status);
    }

    /** Enables or disables spectrum inversion. */
    Status setSpectrumInverted(bool inverted) const
    {
        return terra_spectrometer_set_spectrum_inversion(handle_, inverted ? 1 : 0);
    }

    /** Reads spectrum-inversion state. */
    Result<bool> spectrumInverted() const
    {
        int value = 0;
        const auto status = terra_spectrometer_get_spectrum_inversion(handle_, &value);
        return status == TERRA_OK ? Result<bool>::success(value != 0) : Result<bool>::failure(status);
    }

    /** Sets wavelength calibration coefficients. */
    Status setWavelengthCalibration(const std::vector<double> &values) const
    {
        return terra_calib_set_wavelength(handle_, values.data(), static_cast<int>(values.size()));
    }

    /** Reads wavelength calibration coefficients. */
    Result<std::vector<double>> wavelengthCalibration() const
    {
        return readDoubleCoefficients(terra_calib_get_wavelength, 8);
    }

    /**
     * @brief 读取指定组的四个波长校准系数。
     * @param groupId 组号 0、1、2。
     */
    Result<std::vector<double>> getWavelengthCalicoeffByGroup(int groupId) const
    {
        std::vector<double> values(4);
        int count = 4;
        const auto status = terra_calib_get_wavelength_by_group(handle_, groupId, values.data(), &count);
        return status == TERRA_OK ? Result<std::vector<double>>::success(values) : Result<std::vector<double>>::failure(status);
    }

    /**
     * @brief 写入指定组的四个波长校准系数。
     * @param groupId 组号 0、1、2。
     * @param values 四个系数。
     */
    Status setWavelengthCalicoeffByGroup(int groupId, const std::vector<double> &values) const
    {
        return terra_calib_set_wavelength_by_group(handle_, groupId, values.data(), static_cast<int>(values.size()));
    }

    /**
     * @brief 切换当前连接的波长系数组，不写入设备。
     * @param groupId 组号 0、1、2。
     */
    Status setActiveWavelengthCalicoeff(int groupId) const
    {
        return terra_calib_set_active_wavelength_group(handle_, groupId);
    }

    /** Sets nonlinear calibration coefficients. */
    Status setNonlinearCalibration(const std::vector<double> &values) const
    {
        return terra_calib_set_nonlinear(handle_, values.data(), static_cast<int>(values.size()));
    }

    /** Reads nonlinear calibration coefficients. */
    Result<std::vector<double>> nonlinearCalibration() const
    {
        return readDoubleCoefficients(terra_calib_get_nonlinear, 8);
    }

    /** Sets Raman-shift calibration coefficients. */
    Status setRamanShiftCalibration(const std::vector<double> &values) const
    {
        return terra_calib_set_raman_shift(handle_, values.data(), static_cast<int>(values.size()));
    }

    /** Reads Raman-shift calibration coefficients. */
    Result<std::vector<double>> ramanShiftCalibration() const
    {
        return readDoubleCoefficients(terra_calib_get_raman_shift, 8);
    }

    /** Sets Y-axis calibration coefficients. */
    Status setYAxisCalibration(const std::vector<double> &values) const
    {
        return terra_calib_set_y_axis(handle_, values.data(), static_cast<int>(values.size()));
    }

    /** Reads Y-axis calibration coefficients. */
    Result<std::vector<double>> yAxisCalibration() const
    {
        return readDoubleCoefficients(terra_calib_get_y_axis, 8);
    }

  private:
    using TextGetter = terra_status_t (*)(terra_handle_t, char *, int);
    using DoubleGetter = terra_status_t (*)(terra_handle_t, double *, int *);

    /** Transfers ownership of the handle out of this object. */
    terra_handle_t release() noexcept
    {
        return std::exchange(handle_, 0);
    }

    /** Converts a C string output function to Result<std::string>. */
    Result<std::string> readText(TextGetter getter) const
    {
        std::array<char, 64> value{};
        const auto status = getter(handle_, value.data(), static_cast<int>(value.size()));
        return status == TERRA_OK ? Result<std::string>::success(value.data()) : Result<std::string>::failure(status);
    }

    /** Converts a C coefficient output function to Result<vector<double>>. */
    Result<std::vector<double>> readDoubleCoefficients(DoubleGetter getter, int capacity) const
    {
        std::vector<double> values(static_cast<size_t>(capacity));
        int length = capacity;
        const auto status = getter(handle_, values.data(), &length);
        if (status != TERRA_OK)
        {
            return Result<std::vector<double>>::failure(status);
        }
        values.resize(static_cast<size_t>(length));
        return Result<std::vector<double>>::success(std::move(values));
    }

    terra_handle_t handle_ = 0;
    /** Cached device pixel count avoids metadata I/O on every acquisition. */
    mutable int pixelCount_ = 0;
};

/** Process-level SDK RAII owner. Device connections initialize the SDK lazily. */
class Sdk
{
  public:
    /** Creates an SDK resource owner. SDK initialization occurs when connecting a device. */
    static Result<Sdk> create()
    {
        return Result<Sdk>::success(Sdk{});
    }

    ~Sdk()
    {
        shutdown();
    }
    Sdk(const Sdk &) = delete;
    Sdk &operator=(const Sdk &) = delete;
    Sdk(Sdk &&other) noexcept : active_(std::exchange(other.active_, false))
    {
    }
    Sdk &operator=(Sdk &&other) noexcept
    {
        if (this != &other)
        {
            shutdown();
            active_ = std::exchange(other.active_, false);
        }
        return *this;
    }

    /** Connects USB devices and returns move-only RAII device objects. */
    Result<std::vector<Device>> connectUsbDevices(int capacity = 16) const
    {
        if (capacity <= 0)
        {
            return Result<std::vector<Device>>::failure(TERRA_ERR_INVALID_PARAM);
        }
        std::vector<terra_handle_t> handles(static_cast<size_t>(capacity));
        int count = 0;
        const auto status = terra_connect_usb_devices(handles.data(), &count, capacity);
        if (status != TERRA_OK)
        {
            return Result<std::vector<Device>>::failure(status);
        }
        std::vector<Device> devices;
        devices.reserve(static_cast<size_t>(count));
        for (int i = 0; i < count; ++i)
        {
            devices.emplace_back(handles[static_cast<size_t>(i)]);
        }
        return Result<std::vector<Device>>::success(std::move(devices));
    }

    /**
     * @brief 连接一台串口激光器。
     *
     * @param connection [in] 串口连接参数。
     * @return 成功时返回持有激光器句柄的 Device。
     */
    Result<Device> connectSerialLaser(const terra_serial_laser_param_t &connection) const
    {
        terra_handle_t handle = TERRA_INVALID_HANDLE;
        const terra_status_t status = terra_connect_serial_laser(&connection, &handle);
        return status == TERRA_OK ? Result<Device>::success(Device(handle)) : Result<Device>::failure(status);
    }

    /** Shuts down the process-level SDK. Safe to call more than once. */
    Status shutdown() noexcept
    {
        if (!active_)
        {
            return {};
        }
        active_ = false;
        return terra_shutdown();
    }

  private:
    Sdk() = default;
    bool active_ = true;
};

} // namespace terra
