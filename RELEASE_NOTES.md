# Terra SDK 版本说明

本文件记录 Terra SDK 的发布版本、用户可见变更、兼容性影响和验证范围。构建与开发流程见
`doc/SDK_DEVELOPMENT.md`，C API 详细说明见 `doc/SDK_API.md`。

## 1.1.5

- 版本：`1.1.5`
- 发布日期：2026-12-31
- 发布包：`TerraSDK-1.1.5-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 新增：`terra_calib_get_stray_light_points`。
- 新增：`terra_calib_set_stray_light_points`。
- 签名变更：`terra_get_fresh_spectrum`。
  - 旧：`terra_status_t terra_get_fresh_spectrum(terra_handle_t handle, double *buf, int *length)`
  - 新：`terra_status_t terra_get_fresh_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info)`
- 新增：`terra_get_laser_power_calibration_anchors`。
- 签名变更：`terra_get_spectra_from_frame_buffer`。
  - 旧：`terra_status_t terra_get_spectra_from_frame_buffer(terra_handle_t handle, double *buf, int *frame_count, int *pixels, int auto_check)`
  - 新：`terra_status_t terra_get_spectra_from_frame_buffer(terra_handle_t handle, double *buf, int *frame_count, int *pixels, int auto_check, terra_spectrum_processing_info_t *processing_info)`
- 签名变更：`terra_get_spectra_info_from_frame_buffer`。
  - 旧：`terra_status_t terra_get_spectra_info_from_frame_buffer(terra_handle_t handle, double *spectra, terra_spectrum_frame_info_t *frame_infos, int *frame_count, int *pixels, int auto_check)`
  - 新：`terra_status_t terra_get_spectra_info_from_frame_buffer(terra_handle_t handle, double *spectra, terra_spectrum_frame_info_t *frame_infos, int *frame_count, int *pixels, int auto_check, terra_spectrum_processing_info_t *processing_info)`
- 签名变更：`terra_get_spectrum`。
  - 旧：`terra_status_t terra_get_spectrum(terra_handle_t handle, double *buf, int *length)`
  - 新：`terra_status_t terra_get_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info)`
- 新增：`terra_laser_set_shutter_off`。
- 新增：`terra_laser_set_shutter_on`。
- 新增：`terra_set_laser_power_calibration_anchors`。
- 新增：`terra_spectrum_set_background`。
- 新增：`terra_spectrum_set_dark_current_enabled`。
- 新增：`terra_spectrum_set_nonlinear_enabled`。
- 新增：`terra_spectrum_set_stray_light_enabled`。
- 公共类型或状态定义变更：`terra_types.h`、`terra_status.h`；请人工核对兼容性。
- 版本标识：`1.1.3` → `1.1.5`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

## 1.1.4

- 版本：`1.1.4`
- 发布日期：2026-12-31
- 发布包：`TerraSDK-1.1.4-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 新增：`terra_calib_get_stray_light_points`。
- 新增：`terra_calib_set_stray_light_points`。
- 签名变更：`terra_get_fresh_spectrum`。
  - 旧：`terra_status_t terra_get_fresh_spectrum(terra_handle_t handle, double *buf, int *length)`
  - 新：`terra_status_t terra_get_fresh_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info)`
- 新增：`terra_get_laser_power_calibration_anchors`。
- 签名变更：`terra_get_spectra_from_frame_buffer`。
  - 旧：`terra_status_t terra_get_spectra_from_frame_buffer(terra_handle_t handle, double *buf, int *frame_count, int *pixels, int auto_check)`
  - 新：`terra_status_t terra_get_spectra_from_frame_buffer(terra_handle_t handle, double *buf, int *frame_count, int *pixels, int auto_check, terra_spectrum_processing_info_t *processing_info)`
- 签名变更：`terra_get_spectra_info_from_frame_buffer`。
  - 旧：`terra_status_t terra_get_spectra_info_from_frame_buffer(terra_handle_t handle, double *spectra, terra_spectrum_frame_info_t *frame_infos, int *frame_count, int *pixels, int auto_check)`
  - 新：`terra_status_t terra_get_spectra_info_from_frame_buffer(terra_handle_t handle, double *spectra, terra_spectrum_frame_info_t *frame_infos, int *frame_count, int *pixels, int auto_check, terra_spectrum_processing_info_t *processing_info)`
- 签名变更：`terra_get_spectrum`。
  - 旧：`terra_status_t terra_get_spectrum(terra_handle_t handle, double *buf, int *length)`
  - 新：`terra_status_t terra_get_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info)`
- 新增：`terra_laser_set_shutter_off`。
- 新增：`terra_laser_set_shutter_on`。
- 新增：`terra_set_laser_power_calibration_anchors`。
- 新增：`terra_spectrum_set_background`。
- 新增：`terra_spectrum_set_dark_current_enabled`。
- 新增：`terra_spectrum_set_nonlinear_enabled`。
- 新增：`terra_spectrum_set_stray_light_enabled`。
- 公共类型或状态定义变更：`terra_types.h`、`terra_status.h`；请人工核对兼容性。
- 版本标识：`1.1.3` → `1.1.4`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

## 1.1.3

- 版本：`1.1.3`
- 发布日期：2026-12-30
- 发布包：`TerraSDK-1.1.3-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.1.2` → `1.1.3`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

## 1.1.2

- 版本：`1.1.2`
- 发布日期：2026-12-22
- 发布包：`TerraSDK-1.1.2-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.1.1` → `1.1.2`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

## 1.1.1

- 版本：`1.1.1`
- 发布日期：2026-12-18
- 发布包：`TerraSDK-1.1.1-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 新增：`terra_discover_devices`。
- 公共类型或状态定义变更：`terra_types.h`；请人工核对兼容性。
- 版本标识：`1.1.0` → `1.1.1`。
- 行为变化及兼容性：支持QCAT 1402和1201，设备发现

## 1.1.0

- 版本：`1.1.0`
- 发布日期：2026-12-14
- 发布包：`TerraSDK-1.1.0-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 新增：`terra_connect_tcp_device`。
- 版本标识：`1.0.9` → `1.1.0`。
- 行为变化及兼容性：支持QCAT

## 1.0.9

- 版本：`1.0.9`
- 发布日期：2026-12-10
- 发布包：`TerraSDK-1.0.9-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.8` → `1.0.9`。
- 行为变化及兼容性：拉曼支持pwm接口

## 1.0.8

- 版本：`1.0.8`
- 发布日期：2026-12-01
- 发布包：`TerraSDK-1.0.8-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.7` → `1.0.8`。
- 行为变化及兼容性：修改外触发

## 1.0.7

- 版本：`1.0.7`
- 发布日期：2026-12-01
- 发布包：`TerraSDK-1.0.7-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.6` → `1.0.7`。
- 行为变化及兼容性：修改外触发

## 1.0.6

- 版本：`1.0.6`
- 发布日期：2026-11-27
- 发布包：`TerraSDK-1.0.6-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 新增：`terra_connect_usb_device_by_serial`。
- 版本标识：`1.0.5` → `1.0.6`。
- 行为变化及兼容性：修复后重发

## 1.0.5

- 版本：`1.0.5`
- 发布日期：2026-11-27
- 发布包：`TerraSDK-1.0.5-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.4` → `1.0.5`。
- 行为变化及兼容性：发布1.0.5

## 1.0.4

- 版本：`1.0.4`
- 发布日期：2026-11-18
- 发布包：`TerraSDK-1.0.4-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.3` → `1.0.4`。
- 行为变化及兼容性：支持QMHS 256像素，并修改了发09前不check的bug

## 1.0.3

- 版本：`1.0.3`
- 发布日期：2026-11-17
- 发布包：`TerraSDK-1.0.3-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.2` → `1.0.3`。
- 行为变化及兼容性：第一次一键发布- V1.0.3

## 1.0.2

- 版本：`1.0.2`
- 发布日期：2026-11-17
- 发布包：`TerraSDK-1.0.2-win-x64.zip`。
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- API 声明与类型变化基于上一版发布包进行比较；行为和兼容性说明以人工填写为准。
- 验证范围、设备型号及已知限制：未自动判定，发布前请人工核对。

### API 及行为变化

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.1` → `1.0.2`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

## 1.0.1

- 版本：`1.0.1`
- 发布日期：2026-11-16
- 包含 Windows x64 Release 动态库、静态库、公开头文件、文档和示例。
- 基于 1.0.0 发布包公开头文件对比，C API 声明和类型无新增、删除或签名变化；`terra_version()` 返回 `1.0.1`。
- 更新 `docs/SDK_API.md`，列出公开接口及版本变更记录。
- 已知限制：B7BP 的 D3/E1 设备控制读取在相关设备上返回 `LIBUSB_ERROR_PIPE`，原因尚待实机排查。

## 1.0.0（历史记录）

- 版本：`1.0.0`
- 状态：待正式发布
- 版本号来源：根目录 `CMakeLists.txt` 和 `include/terra/terra_version.h`
- 发布日期：正式发布时填写

> 当前仓库尚未发现正式发布 tag；以下内容是基于当前实现和可查提交整理的 1.0.0 发布说明，
> 不代表该版本已经对外发布。发布时应补充发布日期、构建产物校验值和最终验证结果。

### 新增能力

- 支持 USB 和网口光谱仪，涵盖 RAPI、GODZ、TRES、TREH、QMHS、GODP 及 QCAM 系列设备。
- 支持 USB 拉曼设备、拉曼模块及在线拉曼组合采集流程。
- 支持串口激光器连接，以及激光发射、功率、驱动和 TEC 控制。
- 提供设备端多帧缓存配置、状态查询、缓存读取和连续采谱接口。
- 提供激发波长、光谱轴、设备信息、校准参数、CCD/主板控制等公共能力；支持范围按设备型号和能力查询结果确定。
- 提供 C API 和 C++17 包装 API，并包含 USB/网口设备发现、设备句柄管理和错误状态接口。
- 增加用户示例，包括单帧采集、串口激光器控制和多帧缓存设备测试。多帧示例默认连接 QCAM，也可选择 QMHS/GODP。

### 接口调整与兼容性

- 激发波长读写统一使用 `terra_set_excitation_wavelength()` 和
  `terra_get_excitation_wavelength()`；获取接口返回首个激发波长，类型为 `int`。
- 激光功率校正系数读写统一使用 `terra_set_laser_power_calibration()` 和
  `terra_get_laser_power_calibration()`。
- 设备专用的旧激发波长和激光功率校正系数接口已从公开 C API 移除。调用方需迁移到统一接口并重新编译：
  - `terra_laser_set_excitation_wavelength()`、`terra_spectrometer_set_excitation_wavelength()` 改用 `terra_set_excitation_wavelength()`；对应 get 接口改用 `terra_get_excitation_wavelength()`。
  - `terra_laser_set_power_calibration_coefficients()`、`terra_spectrometer_set_laser_power_calibration()` 改用 `terra_set_laser_power_calibration()`；对应 get 接口改用 `terra_get_laser_power_calibration()`。
- 激光器状态接口可同时返回解析后的状态结构和设备返回的 16 字节原始状态数据。
- 多帧读取接口以连续 `double` 缓冲区表示帧集合，按 `frame * pixels + pixel` 展平；调用方需按接口要求提供容量。

### 修复与行为调整

- QCAM 系列在缓存帧数变化后采用缓存切换处理，检查新配置和缓存帧数，降低读取到旧配置缓存的风险。
- 光谱仪和拉曼设备在多次平均后输出整数强度值，不保留小数部分。
- 补充并统一多个光谱仪/拉曼型号的网口参数、ZYNQ 固件版本、拉曼位移 gap 等接口实现；不支持的设备返回相应状态码。

### 验证范围

- 2026-10-16：Windows x64 Debug 下构建多帧缓存示例成功；已连接 QCAM 实测单批读取 10 帧、512 像素，连续采集 10 秒收到 721 帧回调，停止采集并释放设备成功。
- QMHS/GODP USB 示例路径已包含在构建中，但本次未对这两种设备进行实机验证。
- 其他型号和固件版本的兼容性应以发布前硬件矩阵测试记录为准；未实测的型号不得视为已验证。

## 后续版本记录规则

每个发布版本新增一个小节，按版本号倒序排列，并记录以下信息：

1. 版本号、发布状态和正式发布日期；未发布版本明确标记为“待发布”。
2. 新增功能、修复和行为变化，避免只记录内部重构或提交摘要。
3. 公开 API/ABI 变化及迁移方式；删除或改变已发布 ABI 时明确标记为不兼容变更。
4. 验证平台、设备型号、固件版本、测试结果，以及未覆盖范围和已知风险。
5. 发布完成后记录发布包名称及 SHA-256 校验值。

建议版本级别遵循语义化版本：兼容性修复递增 PATCH，向后兼容的新能力递增 MINOR，破坏已发布 ABI 的变更递增 MAJOR。发布前应同步检查
`CMakeLists.txt`、`include/terra/terra_version.h`、安装包命名和本文件中的版本号。
