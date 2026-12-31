# Terra SDK 1.1.5 C API 接口文档

本文档依据 `include/terra/terra.h`、`terra_types.h`、`terra_status.h` 和 `terra_version.h` 生成。

## 使用约定

- 引入头文件：`#include <terra/terra.h>`；Windows 动态库用户链接 `terra.lib`，运行时加载 `terra.dll`。
- 除 `terra_version`、`terra_set_log_level` 和 `terra_get_error_string` 外，接口返回 `terra_status_t`；`TERRA_OK` 为成功。
- 时间通常以毫秒、温度以摄氏度表示；具体单位和数组容量按各接口参数说明。
- 设备句柄关闭后不可使用；光谱回调中的数据指针只在当前回调期间有效。
- 同一设备操作的具体线程行为和功能支持以型号实现及接口返回值为准；队列满可能返回 `TERRA_ERR_BUSY`。
- QCAM、GODP、QMHS、TREH 支持队列满时丢弃最早待回调帧和连续采集状态查询；其他型号应检查返回状态。

## 公共类型与状态

- `terra_handle_t`：设备句柄；`TERRA_INVALID_HANDLE` 为无效句柄。
- `terra_device_info_t`：设备型号、序列号、固件、像素数及积分时间范围等。
- `terra_net_param_t` / `terra_serial_laser_param_t`：网口 / 串口连接参数。
- `terra_net_discovery_info_t`：QCAM 和 QCAT 局域网发现结果。
- `terra_acq_param_t`：采集配置；`terra_spectrum_frame_info_t`：帧积分时间和帧索引。
- `terra_spectrum_stream_status_t`：运行状态 `running`、终止错误 `last_error` 和队列满丢帧数 `dropped_frames`。
- `terra_laser_status_t`：激光器返回的 TEC、PID、电流和电源状态字段。
- 主要错误：`TERRA_ERR_INVALID_HANDLE`、`TERRA_ERR_INVALID_PARAM`、`TERRA_ERR_NOT_SUPPORTED`、`TERRA_ERR_TIMEOUT`、`TERRA_ERR_BUSY`、`TERRA_ERR_INVALID_RESPONSE`、`TERRA_ERR_DEVICE_CLOSED`、`TERRA_ERR_DEVICE_IO` 和 `TERRA_ERR_STREAM_ACTIVE`；完整定义见 `terra_status.h`。

## 接口列表

### SDK 生命周期与日志

#### `terra_shutdown`

```c
TERRA_API terra_status_t terra_shutdown(void);
```

关闭 SDK 并释放资源。本方法会自动停止并关闭全部已连接设备；调用前无需调用 terra_close_all_devices()
- 返回：TERRA_OK 表示成功。
- 返回：光谱回调中调用时返回 TERRA_ERR_BUSY，请在其他线程关闭。

#### `terra_set_factory_mode`

```c
TERRA_API terra_status_t terra_set_factory_mode(int enabled);
```

设置进程级工厂模式，默认关闭；成功关闭 SDK 后恢复普通模式。
- 参数 `enabled`：0 为普通模式，1 为工厂模式，允许连接未配置的 USB 设备。
- 返回：存在已连接设备、连接任务或退出任务时返回 TERRA_ERR_BUSY。

#### `terra_version`

```c
TERRA_API const char *terra_version(void);
```

获取 SDK 版本字符串。
- 返回：SDK 内部维护的只读字符串。

#### `terra_set_log_level`

```c
TERRA_API void terra_set_log_level(int level);
```

设置日志级别。
- 参数 `level`：[in] 0=关闭，1=ERROR，2=WARN，3=INFO，4=DEBUG。
- 注意：默认级别为 WARN；日志异步写入当前工作目录下的 logs/terra.log。
- 注意：单个日志文件最大 10 MiB，SDK 自动保留最近 5 个历史日志文件。

#### `terra_get_error_string`

```c
TERRA_API void terra_get_error_string(terra_status_t code, char *buf, int buf_len);
```

将状态码转换为文本。
- 参数 `code`：[in] 状态码。
- 参数 `buf`：[out] 输出缓冲区。
- 参数 `buf_len`：[in] 缓冲区字节容量。

### 设备发现、连接与关闭

#### `terra_connect_usb_devices`

```c
TERRA_API terra_status_t terra_connect_usb_devices(terra_handle_t *handles, int *count, int max_count);
```

初始化 SDK 并扫描、打开当前所有已识别的 USB 设备。
SDK 内部完成日志、USB 后端和型号配置的初始化。
建议调用方为 handles 提供 16 个元素，以满足当前最多 8 台集成式光谱仪的连接场景。
对已打开的同一序列号 USB 设备，重复调用时返回原有句柄，不会重复打开设备。
- 参数 `handles`：[out] 句柄数组。
- 参数 `count`：[out] 实际设备数。
- 参数 `max_count`：[in] handles 容量。
- 返回：TERRA_OK 表示成功。

#### `terra_connect_usb_device_at`

```c
TERRA_API terra_status_t terra_connect_usb_device_at(int bus, int address, const char *serial, terra_handle_t *handle);
```

按当前 USB 总线号和设备地址连接一台设备，并校验业务序列号。
- 注意：总线号和地址只在本次插入期间有效。已连接的同一序列号复用原句柄。
- 参数 `bus`：USB 总线号。
- 参数 `address`：USB 设备地址。
- 参数 `serial`：要校验的业务序列号；工厂模式允许空字符串或空指针，仅按位置连接。
- 参数 `handle`：输出设备句柄。
- 返回：TERRA_ERR_DEVICE_NOT_FOUND 表示位置或序列号不匹配。

#### `terra_connect_usb_device_by_port`

```c
TERRA_API terra_status_t terra_connect_usb_device_by_port(int bus, const uint8_t *ports, int port_count,
                                                       const char *serial, terra_handle_t *handle);
```

按USB物理端口路径连接一台设备，并校验业务序列号。
- 参数 `bus`：USB总线号。
- 参数 `ports`：从根集线器到设备的端口号数组。
- 参数 `port_count`：端口路径长度，范围1至7。
- 参数 `serial`：预期业务序列号；工厂模式允许空字符串或空指针，仅按位置连接。
- 参数 `handle`：输出设备句柄。
- 返回：TERRA_OK表示成功，位置或序列号不匹配返回TERRA_ERR_DEVICE_NOT_FOUND。

#### `terra_connect_usb_device_by_serial`

```c
TERRA_API terra_status_t terra_connect_usb_device_by_serial(const char *serial, terra_handle_t *handle);
```

在 SDK 自身枚举范围内按业务序列号连接单台 USB 设备。
- 注意：不依赖其他 USB 库的位置编号；只注册匹配设备，已连接序列号复用原句柄。
- 参数 `serial`：非空的目标业务序列号，必须精确匹配。
- 参数 `handle`：输出设备句柄；未找到时为 TERRA_INVALID_HANDLE。
- 返回：成功返回 TERRA_OK，未找到匹配设备返回 TERRA_ERR_DEVICE_NOT_FOUND。

#### `terra_connect_net_device`

```c
TERRA_API terra_status_t terra_connect_net_device(const terra_net_param_t *param, terra_handle_t *handle);
```

自动初始化 SDK 并连接网口光谱仪。
local_ip为空字符串时连接QCAT TCP；非空时绑定指定本机IP并连接QCAM UDP。
- 参数 `param`：[in] 设备IP、端口和可选本机IP；字符串必须以零结尾。
- 参数 `handle`：[out] 成功时返回设备句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_connect_tcp_device`

```c
TERRA_API terra_status_t terra_connect_tcp_device(const terra_net_param_t *param, terra_handle_t *handle);
```

自动初始化并连接QCAT-1402 TCP光谱仪。
- 参数 `param`：远端IPv4地址、端口和可选本机IPv4地址。
- 参数 `handle`：输出句柄，失败时为TERRA_INVALID_HANDLE。
- 返回：连接或设备初始化状态。

#### `terra_reconnect_tcp_device`

```c
TERRA_API terra_status_t terra_reconnect_tcp_device(terra_handle_t handle);
```


使用原地址重连 QCAT TCP 设备并核对序列号，恢复采集参数并清空帧缓存。请先停止采集。
- 参数 `handle`：已连接且尚未关闭的设备句柄。
- 返回：成功返回 TERRA_OK，序列号不符返回 TERRA_ERR_INVALID_RESPONSE，失败后可重试或关闭句柄。

#### `terra_net_heartbeat`

```c
TERRA_API terra_status_t terra_net_heartbeat(terra_handle_t handle);
```


立即发送一次全零心跳并校验回显。
- 参数 `handle`：QCAT TCP 设备句柄。
- 返回：成功返回 TERRA_OK，不支持时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_net_set_heartbeat_enabled`

```c
TERRA_API terra_status_t terra_net_set_heartbeat_enabled(terra_handle_t handle, int enabled);
```


设置设备心跳使能并同步启动或停止 SDK 定时发送。
- 参数 `handle`：QCAT TCP 设备句柄。
- 参数 `enabled`：传 1 开启，0 关闭。
- 返回：成功返回 TERRA_OK，不支持时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_net_set_heartbeat_timeout`

```c
TERRA_API terra_status_t terra_net_set_heartbeat_timeout(terra_handle_t handle, int seconds);
```


设置设备端心跳超时时间。
- 参数 `handle`：QCAT TCP 设备句柄。
- 参数 `seconds`：超时秒数，范围 5 至 65535。
- 返回：成功返回 TERRA_OK，不支持时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_net_get_heartbeat_config`

```c
TERRA_API terra_status_t terra_net_get_heartbeat_config(terra_handle_t handle, int *enabled, int *seconds);
```


读取设备当前的心跳配置。
- 参数 `handle`：QCAT TCP 设备句柄。
- 参数 `enabled`：输出使能状态，1 开启，0 关闭。
- 参数 `seconds`：输出设备超时秒数。
- 返回：成功返回 TERRA_OK，不支持时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_net_get_heartbeat_status`

```c
TERRA_API terra_status_t terra_net_get_heartbeat_status(terra_handle_t handle, terra_heartbeat_status_t *status);
```


查询 SDK 心跳状态，不发送网络请求。
- 参数 `handle`：QCAT TCP 设备句柄。
- 参数 `status`：输出定时发送状态及最近错误。
- 返回：成功返回 TERRA_OK，不支持时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_discover_net_devices`

```c
TERRA_API terra_status_t terra_discover_net_devices(const char *local_ip, int timeout_ms,
                                                   terra_net_discovery_info_t *devices, int capacity, int *count);
```

通过 UDP 广播发现局域网内的 QCAM 和 QCAT 光谱仪。
同步扫描，发现窗口结束或数组填满时返回。发现阶段不建立连接，结果不包含连接端口。
- 参数 `local_ip`：本机 IPv4 地址，空字符串或 NULL 扫描所有可用 IPv4 网卡。
- 参数 `timeout_ms`：发现窗口毫秒数，必须大于零。
- 参数 `devices`：调用方分配的结果数组。
- 参数 `capacity`：数组容量，必须大于零。超出容量的结果将被截断。
- 参数 `count`：输出写入的条数，正常结束但未发现设备时为零。
- 返回：成功返回 TERRA_OK，无匹配本机网卡时返回 TERRA_ERR_DEVICE_NOT_FOUND。

#### `terra_discover_devices`

```c
TERRA_API terra_status_t terra_discover_devices(const terra_discovery_options_t *options,
                                               terra_discovery_device_info_t *devices, int capacity, int *count);
```


同步发现USB设备、115200波特率串口激光器和广播网口光谱仪，不注册设备句柄。
串口按序列号前四字符识别，仅查询身份；已占用端口会跳过。
各通信方式依次扫描，串口超时按端口累计，USB扫描沿用现有超时。
- 参数 `options`：扫描选项，NULL使用默认配置。
- 参数 `devices`：输出数组，capacity为零时允许NULL。
- 参数 `capacity`：数组容量，必须非负。
- 参数 `count`：输出完整发现数量，超过capacity时仅写入前capacity项，调用方应增大容量重新扫描。
- 返回：任一通信方式完成时返回TERRA_OK；全部失败时返回扫描错误；未发现设备返回成功且count为零。

#### `terra_connect_serial_laser`

```c
TERRA_API terra_status_t terra_connect_serial_laser(const terra_serial_laser_param_t *param, terra_handle_t *handle);
```

自动初始化 SDK 并连接串口激光器。
串口激光器不会被 terra_connect_usb_devices 自动扫描，调用方必须明确提供 COM 端口和串口参数。
- 参数 `param`：[in] 串口名称、波特率和读写超时。
- 参数 `handle`：[out] 成功时返回激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_find_by_serial`

```c
TERRA_API terra_status_t terra_find_by_serial(const char *sn, terra_handle_t *handle);
```

按序列号查找已打开设备。
- 参数 `sn`：[in] 以空字符结尾的序列号。
- 参数 `handle`：[out] 返回匹配句柄。
- 返回：TERRA_OK 表示找到设备。

#### `terra_close_device`

```c
TERRA_API terra_status_t terra_close_device(terra_handle_t handle);
```

关闭指定设备。
- 参数 `handle`：[in] 已打开设备句柄。
- 返回：TERRA_OK 表示成功。
- 返回：光谱回调中调用时返回 TERRA_ERR_BUSY，请在其他线程关闭。

#### `terra_close_all_devices`

```c
TERRA_API terra_status_t terra_close_all_devices(void);
```

关闭全部已打开设备。
- 返回：TERRA_OK 表示成功。
- 返回：光谱回调中调用时返回 TERRA_ERR_BUSY，请在其他线程关闭。

### 设备信息与基础参数

#### `terra_get_device_info`

```c
TERRA_API terra_status_t terra_get_device_info(terra_handle_t handle, terra_device_info_t *info);
```

获取完整设备信息。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `info`：[out] 设备信息。
- 返回：TERRA_OK 表示成功。

#### `terra_get_device_type`

```c
TERRA_API terra_status_t terra_get_device_type(terra_handle_t handle, terra_device_type_t *out_type);
```

获取设备类型。
此接口仅读取 SDK 已注册设备的类型信息，不会向设备发送通信命令。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `out_type`：[out] 设备类型，取值为 terra_device_type_t。
- 返回：TERRA_OK 表示成功。

#### `terra_get_capabilities`

```c
TERRA_API terra_status_t terra_get_capabilities(terra_handle_t handle, terra_capability_t *caps);
```

获取能力位掩码。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `caps`：[out] terra_capability_t 能力位。
- 返回：TERRA_OK 表示成功。

#### `terra_get_vid`

```c
TERRA_API terra_status_t terra_get_vid(terra_handle_t handle, uint16_t *out_vid);
```

获取 USB 厂商 ID（VID）。
- 参数 `handle`：[in] 已打开的 USB 设备句柄。
- 参数 `out_vid`：[out] USB 厂商 ID。
- 返回：TERRA_OK 表示成功；非 USB 设备返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_get_pid`

```c
TERRA_API terra_status_t terra_get_pid(terra_handle_t handle, uint16_t *out_pid);
```

获取 USB 产品 ID（PID）。
- 参数 `handle`：[in] 已打开的 USB 设备句柄。
- 参数 `out_pid`：[out] USB 产品 ID。
- 返回：TERRA_OK 表示成功；非 USB 设备返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_get_serial_number`

```c
TERRA_API terra_status_t terra_get_serial_number(terra_handle_t handle, char *out_serial_number);
```

获取设备序列号。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `out_serial_number`：[out] 字符串缓冲区，建议至少 64 字节。
- 返回：TERRA_OK 表示成功。

#### `terra_set_serial_number`

```c
TERRA_API terra_status_t terra_set_serial_number(terra_handle_t handle, const char *serial_number);
```

设置设备序列号。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `serial_number`：[in] 以空字符结尾的序列号。
- 返回：TERRA_OK 表示成功。

#### `terra_get_firmware_version`

```c
TERRA_API terra_status_t terra_get_firmware_version(terra_handle_t handle, char *out_firmware_version);
```

获取固件版本。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `out_firmware_version`：[out] 字符串缓冲区，建议至少 32 字节。
- 返回：TERRA_OK 表示成功。

#### `terra_set_firmware_version`

```c
TERRA_API terra_status_t terra_set_firmware_version(terra_handle_t handle, const char *firmware_version);
```

设置固件版本。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `firmware_version`：[in] 以空字符结尾的版本字符串。
- 返回：TERRA_OK 表示成功。

#### `terra_get_fpga_version`

```c
TERRA_API terra_status_t terra_get_fpga_version(terra_handle_t handle, char *out_fpga_version);
```

获取 FPGA 版本。
- 参数 `handle`：[in] 已打开设备句柄。
- 参数 `out_fpga_version`：[out] 字符串缓冲区，建议至少 32 字节。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_raman_shift_gap`

```c
TERRA_API terra_status_t terra_spectrometer_get_raman_shift_gap(terra_handle_t handle, int *gap);
```

获取拉曼位移偏移量。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `gap`：[out] 设备保存的拉曼位移偏移量。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_raman_shift_gap`

```c
TERRA_API terra_status_t terra_spectrometer_set_raman_shift_gap(terra_handle_t handle, int gap);
```

设置拉曼位移偏移量。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `gap`：[in] 要写入设备的拉曼位移偏移量。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_zynq_firmware_version`

```c
TERRA_API terra_status_t terra_spectrometer_get_zynq_firmware_version(
    terra_handle_t handle, char *version, int version_capacity);
```

获取 ZYNQ 固件版本。
- 参数 `handle`：[in] 支持帧缓存的网口光谱仪句柄。
- 参数 `version`：[out] 固件版本字符串缓冲区。
- 参数 `version_capacity`：[in] version 缓冲区容量，单位为字节。
- 返回：TERRA_OK 表示成功。

#### `terra_set_integration_time`

```c
TERRA_API terra_status_t terra_set_integration_time(terra_handle_t handle, double integration_time_ms);
```

设置积分时间。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `integration_time_ms`：[in] 积分时间，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_get_integration_time`

```c
TERRA_API terra_status_t terra_get_integration_time(terra_handle_t handle, double *out_integration_time_ms);
```

获取积分时间。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_integration_time_ms`：[out] 积分时间，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_get_min_integration_time_ms`

```c
TERRA_API terra_status_t terra_get_min_integration_time_ms(terra_handle_t handle, double *out_min_integration_time_ms);
```

获取最小积分时间。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_min_integration_time_ms`：[out] 最小积分时间，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_get_max_integration_time_ms`

```c
TERRA_API terra_status_t terra_get_max_integration_time_ms(terra_handle_t handle, double *out_max_integration_time_ms);
```

获取最大积分时间。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_max_integration_time_ms`：[out] 最大积分时间，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_pixel_count`

```c
TERRA_API terra_status_t terra_spectrometer_get_pixel_count(terra_handle_t handle, int *out_pixel_count);
```

获取光谱仪像素数。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_pixel_count`：[out] 像素数。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_max_intensity`

```c
TERRA_API terra_status_t terra_spectrometer_get_max_intensity(terra_handle_t handle, double *out_max_intensity);
```

获取光谱仪最大有效强度。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_max_intensity`：[out] 最大有效强度（最大 AD 值）。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_min_read_data_time_ms`

```c
TERRA_API terra_status_t terra_spectrometer_get_min_read_data_time_ms(
    terra_handle_t handle,
    double *out_min_read_data_time_ms);
```

获取光谱仪最小读出时间。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_min_read_data_time_ms`：[out] 最小读出时间，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_integration_ratio`

```c
TERRA_API terra_status_t terra_spectrometer_get_integration_ratio(
    terra_handle_t handle,
    double *out_integration_ratio);
```

获取积分时间换算比例。
该值表示每毫秒对应的设备时钟计数，不是以 Hz 表示的物理频率。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_integration_ratio`：[out] 每毫秒对应的设备时钟计数。
- 返回：TERRA_OK 表示成功。

### 光谱仪采集配置与缓存

#### `terra_spectrometer_set_motherboard_power`

```c
TERRA_API terra_status_t terra_spectrometer_set_motherboard_power(terra_handle_t handle, int enabled);
```

设置主板电源。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `enabled`：[in] 非 0 开启，0 关闭。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_motherboard_power_state`

```c
TERRA_API terra_status_t terra_spectrometer_get_motherboard_power_state(terra_handle_t handle, int *enabled);
```

获取主板电源状态。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `enabled`：[out] 非 0 表示开启。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_average_count`

```c
TERRA_API terra_status_t terra_spectrometer_set_average_count(terra_handle_t handle, int count);
```

设置平均采集次数。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `count`：[in] 平均次数，必须大于 0。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_trigger_mode`

```c
TERRA_API terra_status_t terra_spectrometer_set_trigger_mode(terra_handle_t handle, int mode);
```

设置触发模式。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `mode`：[in] terra_trigger_mode_t 枚举值。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_frame_buffer_count`

```c
TERRA_API terra_status_t terra_spectrometer_set_frame_buffer_count(terra_handle_t handle, int count);
```

设置设备端帧缓存目标帧数。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `count`：[in] 缓存帧数。
- 返回：TERRA_ERR_NOT_SUPPORTED 表示不支持多帧缓存。

#### `terra_spectrometer_clear_frame_buffer`

```c
TERRA_API terra_status_t terra_spectrometer_clear_frame_buffer(terra_handle_t handle);
```

清理当前设备待读取的光谱缓存。
- 参数 `handle`：[in] 光谱仪句柄。
- 返回：TERRA_OK 表示成功；设备不支持清理缓存时返回 TERRA_ERR_NOT_SUPPORTED。
- 注意：多帧设备清空帧缓存；单帧设备通过重新设置当前积分时间清理缓存帧。
- 注意：连续采集期间不得调用。

#### `terra_spectrometer_check_frame_buffer`

```c
TERRA_API terra_status_t terra_spectrometer_check_frame_buffer(terra_handle_t handle, int *complete, int *frame_count);
```

查询帧缓存状态。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `complete`：[out] 非 0 表示缓存批次完成。
- 参数 `frame_count`：[out] 当前缓存帧数。
- 返回：TERRA_ERR_NOT_SUPPORTED 表示不支持多帧缓存。

#### `terra_spectrometer_is_spectrum_ready`

```c
TERRA_API terra_status_t terra_spectrometer_is_spectrum_ready(terra_handle_t handle, int *out_ready);
```

非阻塞查询光谱是否可读取。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_ready`：[out] 1=就绪，0=未就绪。
- 返回：TERRA_OK 表示查询成功。
- 注意：不等待、不读取光谱、不清空缓存。

#### `terra_spectrometer_supports_frame_buffer`

```c
TERRA_API terra_status_t terra_spectrometer_supports_frame_buffer(terra_handle_t handle, int *out_supported);
```

查询是否支持设备端多帧缓存。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `out_supported`：[out] 1=支持，0=不支持。
- 返回：TERRA_OK 表示查询成功。

### 光谱仪光学、触发和灯控制

#### `terra_set_excitation_wavelength`

```c
TERRA_API terra_status_t terra_set_excitation_wavelength(terra_handle_t handle, const char *wavelengths);
```

设置设备激发波长。
支持光谱仪、激光器及拉曼一体机句柄。
- 参数 `handle`：[in] 设备句柄。
- 参数 `wavelengths`：[in] 以英文逗号分隔的一个或多个波长，单位纳米。
- 返回：TERRA_OK 表示成功。

#### `terra_get_excitation_wavelength`

```c
TERRA_API terra_status_t terra_get_excitation_wavelength(terra_handle_t handle, int *nm);
```

获取设备首个激发波长。
支持光谱仪、激光器及拉曼一体机句柄；设备返回多个波长时，仅返回第一个。
- 参数 `handle`：[in] 设备句柄。
- 参数 `nm`：[out] 激发波长，单位纳米。
- 返回：TERRA_OK 表示成功。

#### `terra_set_laser_power_calibration`

```c
TERRA_API terra_status_t terra_set_laser_power_calibration(terra_handle_t handle, const int32_t *coeffs, int n);
```

设置设备激光功率校正系数。
支持光谱仪、激光器及拉曼一体机句柄。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[in] 四个整数校正系数。
- 参数 `n`：[in] 系数数量，必须为 4。
- 返回：TERRA_OK 表示成功。

#### `terra_get_laser_power_calibration`

```c
TERRA_API terra_status_t terra_get_laser_power_calibration(terra_handle_t handle, int32_t *coeffs, int *n);
```

获取设备激光功率校正系数。
支持光谱仪、激光器及拉曼一体机句柄。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[out] 整数系数数组。
- 参数 `n`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_set_laser_power_calibration_anchors`

```c
TERRA_API terra_status_t terra_set_laser_power_calibration_anchors(
    terra_handle_t handle,
    const int32_t *anchors,
    int n);
```

设置激光器功率校正的定标功率锚点。
仅支持独立激光器句柄。四个值须先格式化为 4 位十进制零填充字符串再下发，设备无返回。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `anchors`：[in] 四个取值 1 至 9999 且严格递增的定标功率锚点，单位毫瓦。
- 参数 `n`：[in] 锚点数量，必须为 4。
- 返回：TERRA_OK 表示成功；非激光器句柄返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_get_laser_power_calibration_anchors`

```c
TERRA_API terra_status_t terra_get_laser_power_calibration_anchors(
    terra_handle_t handle,
    int32_t *anchors,
    int *n);
```

获取激光器功率校正的定标功率锚点。
仅支持独立激光器句柄。设备返回 16 字节 ASCII，格式为 WWWWXXXXYYYYZZZZ。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `anchors`：[out] 接收定标功率锚点的数组，单位毫瓦。
- 参数 `n`：[in,out] 输入数组容量，返回实际元素数。
- 返回：TERRA_OK 表示成功；非激光器句柄返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_spectrometer_set_slit`

```c
TERRA_API terra_status_t terra_spectrometer_set_slit(terra_handle_t handle, const char *slit);
```

设置狭缝描述。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `slit`：[in] 以空字符结尾的字符串。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_slit`

```c
TERRA_API terra_status_t terra_spectrometer_get_slit(terra_handle_t handle, char *slit, int slit_capacity);
```

获取狭缝描述。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `slit`：[out] 字符串缓冲区。
- 参数 `slit_capacity`：[in] 缓冲区字节容量。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_motherboard_control_support`

```c
TERRA_API terra_status_t terra_spectrometer_set_motherboard_control_support(terra_handle_t handle, int supported);
```

设置主板控制支持标志。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `supported`：[in] 非 0 表示支持。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_motherboard_control_support`

```c
TERRA_API terra_status_t terra_spectrometer_get_motherboard_control_support(terra_handle_t handle, int *supported);
```

获取主板控制支持标志。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `supported`：[out] 非 0 表示支持。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_trigger_delay_enabled`

```c
TERRA_API terra_status_t terra_spectrometer_set_trigger_delay_enabled(terra_handle_t handle, int enabled);
```

设置触发延时开关。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `enabled`：[in] 非 0 开启，0 关闭。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_trigger_delay`

```c
TERRA_API terra_status_t terra_spectrometer_set_trigger_delay(terra_handle_t handle, double delay_ms);
```

设置触发延时。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `delay_ms`：[in] 延时，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_trigger_delay`

```c
TERRA_API terra_status_t terra_spectrometer_get_trigger_delay(terra_handle_t handle, double *delay_ms);
```

获取触发延时。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `delay_ms`：[out] 延时，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_lamp_enabled`

```c
TERRA_API terra_status_t terra_spectrometer_set_lamp_enabled(terra_handle_t handle, int enabled);
```

设置灯开关。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `enabled`：[in] 非 0 开启，0 关闭。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_lamp_delay`

```c
TERRA_API terra_status_t terra_spectrometer_set_lamp_delay(terra_handle_t handle, double delay_ms);
```

设置灯开启延时。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `delay_ms`：[in] 延时，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_lamp_delay`

```c
TERRA_API terra_status_t terra_spectrometer_get_lamp_delay(terra_handle_t handle, double *delay_ms);
```

获取灯开启延时。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `delay_ms`：[out] 延时，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_lamp_interval`

```c
TERRA_API terra_status_t terra_spectrometer_set_lamp_interval(terra_handle_t handle, double interval_ms);
```

设置灯开启间隔。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `interval_ms`：[in] 间隔，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_lamp_interval`

```c
TERRA_API terra_status_t terra_spectrometer_get_lamp_interval(terra_handle_t handle, double *interval_ms);
```

获取灯开启间隔。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `interval_ms`：[out] 间隔，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_lamp_width`

```c
TERRA_API terra_status_t terra_spectrometer_set_lamp_width(terra_handle_t handle, double width_ms);
```

设置灯开启脉宽。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `width_ms`：[in] 脉宽，单位毫秒。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_lamp_width`

```c
TERRA_API terra_status_t terra_spectrometer_get_lamp_width(terra_handle_t handle, double *width_ms);
```

获取灯开启脉宽。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `width_ms`：[out] 脉宽，单位毫秒。
- 返回：TERRA_OK 表示成功。

### CCD TEC、CCD 参数和用户数据

#### `terra_spectrometer_set_ccd_tec_enabled`

```c
TERRA_API terra_status_t terra_spectrometer_set_ccd_tec_enabled(terra_handle_t handle, int enabled);
```

设置 CCD TEC 开关。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `enabled`：[in] 非 0 开启，0 关闭。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_ccd_tec_temperature`

```c
TERRA_API terra_status_t terra_spectrometer_set_ccd_tec_temperature(terra_handle_t handle, int celsius);
```

设置 CCD TEC 目标温度。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `celsius`：[in] 温度，单位摄氏度。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_ccd_tec_state`

```c
TERRA_API terra_status_t terra_spectrometer_get_ccd_tec_state(terra_handle_t handle, uint8_t *state, int *state_length);
```

获取 CCD TEC 原始状态。
格式：HEX
查询激光器状态，返回16个字节，
第一个字节是TEC当前温度符号位，0代表零上，1代表零下，单位℃
第二个字节是TEC当前温度整数位
第三个字节是TEC当前温度小数位
第四个字节是PID参数P高八位
第五个字节是PID参数P低八位
第六个字节是PID参数I
第七个字节是PID参数D
第八个字节是TEC电流符号位，0代表制冷，1代表制热，单位mA
第九个字节是TEC电流高八位
第十个字节是TEC电流低八位
第十一个字节是制冷是否到位，0表示没有，1表示到位，2表示TEC没开
第十二个字节TEC目标温度符号位，0代表零上，1代表零下，单位℃
第十三个字节TEC目标温度整数位
第十四个字节LD电流高八位（目前输出的是PD电流放大后的电压）
第十五个字节LD电流低八位
第十六个字节上电状态，0表示没上电，1表示上电了
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `state`：[out] 状态字节缓冲区。
- 参数 `state_length`：[in,out] 输入容量，返回实际字节数。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_ccd_tec_temperature`

```c
TERRA_API terra_status_t terra_spectrometer_get_ccd_tec_temperature(terra_handle_t handle, float *temperature);
```

获取 CCD TEC 当前温度。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `temperature`：[out] 温度，单位摄氏度。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_ccd_model`

```c
TERRA_API terra_status_t terra_spectrometer_set_ccd_model(terra_handle_t handle, const char *model);
```

设置 CCD 型号。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `model`：[in] 以空字符结尾的型号。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_ccd_model`

```c
TERRA_API terra_status_t terra_spectrometer_get_ccd_model(terra_handle_t handle, char *model, int model_capacity);
```

获取 CCD 型号。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `model`：[out] 字符串缓冲区。
- 参数 `model_capacity`：[in] 缓冲区字节容量。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_ccd_frequency`

```c
TERRA_API terra_status_t terra_spectrometer_set_ccd_frequency(terra_handle_t handle, const char *frequency);
```

设置 CCD 工作频率。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `frequency`：[in] 以空字符结尾的频率描述。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_ccd_frequency`

```c
TERRA_API terra_status_t terra_spectrometer_get_ccd_frequency(terra_handle_t handle, char *frequency, int frequency_capacity);
```

获取 CCD 工作频率。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `frequency`：[out] 字符串缓冲区。
- 参数 `frequency_capacity`：[in] 缓冲区字节容量。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_ccd_adc_bits`

```c
TERRA_API terra_status_t terra_spectrometer_set_ccd_adc_bits(terra_handle_t handle, int adc_bits);
```

设置 CCD ADC 位数。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `adc_bits`：[in] ADC 位数。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_ccd_adc_bits`

```c
TERRA_API terra_status_t terra_spectrometer_get_ccd_adc_bits(terra_handle_t handle, int *adc_bits);
```

获取 CCD ADC 位数。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `adc_bits`：[out] ADC 位数。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_set_spectrum_inversion`

```c
TERRA_API terra_status_t terra_spectrometer_set_spectrum_inversion(terra_handle_t handle, int inverted);
```

设置光谱像素顺序是否反转。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `inverted`：[in] 非 0 表示反转。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_get_spectrum_inversion`

```c
TERRA_API terra_status_t terra_spectrometer_get_spectrum_inversion(terra_handle_t handle, int *inverted);
```

获取光谱像素顺序是否反转。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `inverted`：[out] 非 0 表示已反转。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_write_user_data`

```c
TERRA_API terra_status_t terra_spectrometer_write_user_data(terra_handle_t handle, const uint8_t *data, int length);
```

写入设备用户数据。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `data`：[in] 字节数据。
- 参数 `length`：[in] 字节数。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrometer_read_user_data`

```c
TERRA_API terra_status_t terra_spectrometer_read_user_data(terra_handle_t handle, uint8_t *data, int *length);
```

读取设备用户数据。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `data`：[out] 字节缓冲区。
- 参数 `length`：[in,out] 输入容量，返回实际字节数。
- 返回：TERRA_OK 表示成功。

#### `terra_set_net_ip`

```c
TERRA_API terra_status_t terra_set_net_ip(terra_handle_t handle, const char *ip);
```

设置网口设备保存的 IP 地址。
- 参数 `handle`：[in] 网口设备句柄。
- 参数 `ip`：[in] 以空字符结尾的 IPv4 地址。
- 返回：TERRA_OK 表示成功。

#### `terra_get_net_ip`

```c
TERRA_API terra_status_t terra_get_net_ip(terra_handle_t handle, char *ip, int ip_capacity);
```

获取网口设备保存的 IP 地址。
- 参数 `handle`：[in] 网口设备句柄。
- 参数 `ip`：[out] IPv4 地址字符串缓冲区。
- 参数 `ip_capacity`：[in] ip 缓冲区容量，单位为字节。
- 返回：TERRA_OK 表示成功。

#### `terra_set_net_port`

```c
TERRA_API terra_status_t terra_set_net_port(terra_handle_t handle, int port);
```

设置网口设备保存的端口。
- 参数 `handle`：[in] 网口设备句柄。
- 参数 `port`：[in] 端口号。
- 返回：TERRA_OK 表示成功。

#### `terra_get_net_port`

```c
TERRA_API terra_status_t terra_get_net_port(terra_handle_t handle, int *port);
```

获取网口设备保存的端口。
- 参数 `handle`：[in] 网口设备句柄。
- 参数 `port`：[out] 端口号。
- 返回：TERRA_OK 表示成功。

### 光谱轴、单次采谱与连续采谱

#### `terra_get_wavelengths`

```c
TERRA_API terra_status_t terra_get_wavelengths(terra_handle_t handle, double *buf, int *length);
```

获取波长轴。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `buf`：[out] double 数组。
- 参数 `length`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_get_wavenumbers`

```c
TERRA_API terra_status_t terra_get_wavenumbers(terra_handle_t handle, double *buf, int *length);
```

获取拉曼波数轴。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `buf`：[out] double 数组。
- 参数 `length`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_spectrum_set_background`

```c
TERRA_API terra_status_t terra_spectrum_set_background(terra_handle_t handle, const double *spectrum, int length, int enabled);
```


设置背景副本和扣背景开关，NULL与0仅切换开关；设置积分时间保留原背景和处理开关。
- 参数 `handle`：设备句柄。
- 参数 `spectrum`：未经软件处理的背景数据，可为NULL。
- 参数 `length`：背景长度；NULL时必须为0。
- 参数 `enabled`：0关闭、1开启。
- 返回：接口执行状态。

#### `terra_spectrum_set_nonlinear_enabled`

```c
TERRA_API terra_status_t terra_spectrum_set_nonlinear_enabled(terra_handle_t handle, int enabled);
```


设置非线性校正开关，采集前要求扣背景已开启。
- 参数 `handle`：设备句柄。
- 参数 `enabled`：0关闭、1开启，默认关闭。
- 返回：接口执行状态。

#### `terra_spectrum_set_dark_current_enabled`

```c
TERRA_API terra_status_t terra_spectrum_set_dark_current_enabled(terra_handle_t handle, int enabled);
```


设置暗电流校正开关。
- 参数 `handle`：设备句柄。
- 参数 `enabled`：0关闭、1开启，默认关闭。
- 返回：接口执行状态。

#### `terra_spectrum_set_stray_light_enabled`

```c
TERRA_API terra_status_t terra_spectrum_set_stray_light_enabled(terra_handle_t handle, int enabled);
```


设置杂散光校正开关，要求扣背景已开启，不依赖非线性。
- 参数 `handle`：设备句柄。
- 参数 `enabled`：0关闭、1开启，默认关闭。
- 返回：接口执行状态。

#### `terra_calib_set_stray_light_points`

```c
TERRA_API terra_status_t terra_calib_set_stray_light_points(terra_handle_t handle, const int *points, int count);
```


通过06 31写入杂散光点，数据为四位ASCII，索引从1开始。
- 参数 `handle`：设备句柄。
- 参数 `points`：1至9999的点位数组。
- 参数 `count`：0至4，0清除。
- 返回：接口执行状态。

#### `terra_calib_get_stray_light_points`

```c
TERRA_API terra_status_t terra_calib_get_stray_light_points(terra_handle_t handle, int *points, int *count);
```


通过05 31读取杂散光点。
- 参数 `handle`：设备句柄。
- 参数 `points`：输出数组。
- 参数 `count`：输入容量，输出实际数量；容量不足返回参数错误。
- 返回：接口执行状态。

#### `terra_get_spectrum`

```c
TERRA_API terra_status_t terra_get_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info);
```

获取一次普通光谱。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `buf`：[out] double 数组。
- 参数 `length`：[in,out] 输入容量，返回实际像素数。
- 参数 `processing_info`：输出处理信息，可为NULL；多帧接口容量至少为输入帧数。
- 返回：TERRA_ERR_STREAM_ACTIVE 表示连续采集正在运行。

#### `terra_get_fresh_spectrum`

```c
TERRA_API terra_status_t terra_get_fresh_spectrum(terra_handle_t handle, double *buf, int *length, terra_spectrum_processing_info_t *processing_info);
```

获取新积分产生的光谱。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `buf`：[out] double 数组。
- 参数 `length`：[in,out] 输入容量，返回实际像素数。
- 参数 `processing_info`：输出处理信息，可为NULL；多帧接口容量至少为输入帧数。
- 返回：TERRA_OK 表示成功。
- 注意：本接口会清空旧缓存并重新积分。

#### `terra_get_spectra_from_frame_buffer`

```c
TERRA_API terra_status_t terra_get_spectra_from_frame_buffer(terra_handle_t handle, double *buf, int *frame_count, int *pixels, int auto_check,
                                            terra_spectrum_processing_info_t *processing_info);
```

读取当前设备可读的光谱帧集合。
- 参数 `handle`：[in] 光谱仪句柄；单帧设备返回一帧光谱。
- 参数 `buf`：[out] double 数组。
- 参数 `frame_count`：[in,out] 输入最大帧数，返回实际帧数。
- 参数 `pixels`：[out] 每帧像素数。
- 参数 `auto_check`：[in] 非 0 时先等待缓存完成。
- 参数 `processing_info`：输出处理信息，可为NULL；多帧接口容量至少为输入帧数。
- 返回：TERRA_OK 表示成功；设备不支持该操作时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_get_spectra_info_from_frame_buffer`

```c
TERRA_API terra_status_t terra_get_spectra_info_from_frame_buffer(terra_handle_t handle, double *spectra,
                                                                    terra_spectrum_frame_info_t *frame_infos,
                                                                    int *frame_count, int *pixels, int auto_check, terra_spectrum_processing_info_t *processing_info);
```

从设备帧缓存读取光谱数据及每帧信息。
- 参数 `handle`：[in] 已打开的多缓存光谱仪句柄。
- 参数 `spectra`：[out] 光谱输出缓冲区，按帧连续排列。
- 参数 `frame_infos`：[out] 帧信息输出数组，容量至少为输入 frame_count。
- 参数 `frame_count`：[in,out] 输入 spectra 和 frame_infos 的帧容量，输出实际读取帧数。
- 参数 `pixels`：[out] 每帧像素数。
- 参数 `auto_check`：[in] 非 0 时先等待缓存完成。
- 参数 `processing_info`：输出处理信息，可为NULL；多帧接口容量至少为输入帧数。
- 返回：TERRA_OK 表示成功；不支持帧缓存时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_start_spectrum_streaming`

```c
TERRA_API terra_status_t terra_start_spectrum_streaming(terra_handle_t handle, terra_spectrum_cb_t cb, void *user_data);
```

启动连续采谱。
QCAM、GODP、QMHS 和 TREH 的单批采集临时内存估算上限为 64 MiB；超出时采集停止并记录警告。
设备普通命令队列已满时返回 TERRA_ERR_BUSY，具体支持型号以驱动实现为准。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `cb`：[in] 光谱回调，不能为空。
- 参数 `user_data`：[in] 原样传给回调的上下文，可为 NULL。
- 返回：TERRA_OK 表示成功。

#### `terra_stop_spectrum_streaming`

```c
TERRA_API terra_status_t terra_stop_spectrum_streaming(terra_handle_t handle);
```

停止连续采谱。
QCAT 正常停止时收完已请求的整组数据，丢弃待回调光谱，保持 TCP 连接和心跳设置。
从回调外调用时会等待正在执行的回调结束。通信异常仍按接收超时和协议错误处理。
QCAM、GODP、QMHS 和 TREH：从其他线程调用时，成功返回前会等待正在执行的回调结束，
并丢弃尚未执行的回调；停止完成后，除非重新启动，否则不再调用回调。
在回调内调用时，请求停止后立即返回，当前回调继续执行至返回。
停止尚未完成时重新启动会返回 TERRA_ERR_BUSY。
上述型号的回调消费速度过慢时，队列满后丢弃最早的待回调帧并记录警告。
其他型号的回调停止行为尚未统一，调用方应确保回调上下文在关闭设备后再释放。
- 参数 `handle`：[in] 正在连续采谱的光谱仪句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_get_spectrum_stream_status`

```c
TERRA_API terra_status_t terra_get_spectrum_stream_status(terra_handle_t handle, terra_spectrum_stream_status_t *status);
```

获取连续采集状态的线程安全快照，不等待设备 I/O。
支持状态查询的型号在采集发生错误时停止本轮采集并保留错误；成功启动新一轮后清零错误和丢帧数。
正常停止不会清除本轮统计，关闭设备后句柄失效；尚未接入的型号返回 TERRA_ERR_NOT_SUPPORTED。
- 参数 `handle`：[in] 光谱仪句柄。
- 参数 `status`：[out] 连续采集状态和回调队列满时的丢帧统计。
- 返回：TERRA_OK 表示成功；其他错误表示无法读取状态。

### 激光器控制

#### `terra_laser_set_all_on`

```c
TERRA_API terra_status_t terra_laser_set_all_on(terra_handle_t handle);
```

开启激光器总电源、激光发射和 TEC。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_all_off`

```c
TERRA_API terra_status_t terra_laser_set_all_off(terra_handle_t handle);
```

关闭激光器总电源、激光发射和 TEC。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_drive_power_on`

```c
TERRA_API terra_status_t terra_laser_set_drive_power_on(terra_handle_t handle);
```

开启激光驱动电源。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_drive_power_off`

```c
TERRA_API terra_status_t terra_laser_set_drive_power_off(terra_handle_t handle);
```

关闭激光驱动电源。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_emission_on`

```c
TERRA_API terra_status_t terra_laser_set_emission_on(terra_handle_t handle);
```

开始激光发射。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_emission_off`

```c
TERRA_API terra_status_t terra_laser_set_emission_off(terra_handle_t handle);
```

停止激光发射。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_shutter_on`

```c
TERRA_API terra_status_t terra_laser_set_shutter_on(terra_handle_t handle);
```

开启激光快门。
对应命令 03 00 22，设备无返回数据。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_shutter_off`

```c
TERRA_API terra_status_t terra_laser_set_shutter_off(terra_handle_t handle);
```

关闭激光快门。
对应命令 03 00 23，设备无返回数据。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_power_mw`

```c
TERRA_API terra_status_t terra_laser_set_power_mw(terra_handle_t handle, int mw);
```

设置激光输出功率。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `mw`：[in] 功率，单位毫瓦。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_drive_current`

```c
TERRA_API terra_status_t terra_laser_set_drive_current(terra_handle_t handle, int current);
```

设置激光驱动电流。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `current`：[in] 驱动电流参数。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_pwm_power`

```c
TERRA_API terra_status_t terra_laser_set_pwm_power(terra_handle_t handle, int power);
```

设置 PWM 模式下的激光功率。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `power`：[in] PWM 模式激光功率参数。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_pwm_frequency`

```c
TERRA_API terra_status_t terra_laser_set_pwm_frequency(terra_handle_t handle, int frequency);
```

设置 PWM 频率。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `frequency`：[in] PWM 频率参数。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_pwm_current`

```c
TERRA_API terra_status_t terra_laser_set_pwm_current(terra_handle_t handle, int current);
```

设置 PWM 模式下的激光电流。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `current`：[in] PWM 模式激光电流参数。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_tec_on`

```c
TERRA_API terra_status_t terra_laser_set_tec_on(terra_handle_t handle);
```

开启激光 TEC。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_tec_off`

```c
TERRA_API terra_status_t terra_laser_set_tec_off(terra_handle_t handle);
```

关闭激光 TEC。
- 参数 `handle`：[in] 激光器句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_set_tec_temperature`

```c
TERRA_API terra_status_t terra_laser_set_tec_temperature(terra_handle_t handle, int celsius);
```

设置激光 TEC 目标温度。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `celsius`：[in] 温度，单位摄氏度。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_get_tec_temperature`

```c
TERRA_API terra_status_t terra_laser_get_tec_temperature(terra_handle_t handle, float *celsius);
```

获取激光 TEC 当前温度。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `celsius`：[out] 当前温度，单位摄氏度。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_get_status`

```c
TERRA_API terra_status_t terra_laser_get_status(
    terra_handle_t handle,
    terra_laser_status_t *status,
    uint8_t raw_status[16]);
```

获取激光器状态。
- 参数 `handle`：[in] 激光器句柄。
- 参数 `status`：[out] terra_laser_status_t。
- 参数 `raw_status`：[out] 接收设备返回的 16 字节原始状态数据。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_get_max_laser_power_mw`

```c
TERRA_API terra_status_t terra_laser_get_max_laser_power_mw(
    terra_handle_t handle,
    int *out_max_laser_power_mw);
```

获取型号配置的最大激光功率。
支持独立激光器及带内置激光器的拉曼一体机。
- 参数 `handle`：[in] 激光器或拉曼一体机句柄。
- 参数 `out_max_laser_power_mw`：[out] 最大激光功率，单位毫瓦。
- 返回：TERRA_OK 表示成功；设备不含激光器时返回 TERRA_ERR_NOT_SUPPORTED。

#### `terra_laser_get_power_mw`

```c
TERRA_API terra_status_t terra_laser_get_power_mw(
    terra_handle_t handle,
    int *out_power_mw);
```

获取设备可报告的当前激光功率。
对于不支持读取功率的设备，返回 TERRA_ERR_NOT_SUPPORTED。
- 参数 `handle`：[in] 激光器或拉曼一体机句柄。
- 参数 `out_power_mw`：[out] 当前激光功率，单位毫瓦。
- 返回：TERRA_OK 表示成功。

#### `terra_laser_is_tec_ready`

```c
TERRA_API terra_status_t terra_laser_is_tec_ready(
    terra_handle_t handle,
    int *ready);
```

查询激光 TEC 是否已稳定。
独立激光器未声明该能力时返回 TERRA_ERR_NOT_SUPPORTED。
- 参数 `handle`：[in] 激光器或拉曼一体机句柄。
- 参数 `ready`：[out] 非零表示 TEC 已稳定。
- 返回：TERRA_OK 表示成功。

### 拉曼设备与组合系统

#### `terra_raman_set_scan_enabled`

```c
TERRA_API terra_status_t terra_raman_set_scan_enabled(terra_handle_t handle, int enabled);
```

设置拉曼扫描启停。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `enabled`：[in] 非 0 启动，0 停止。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_get_battery_temperature`

```c
TERRA_API terra_status_t terra_raman_get_battery_temperature(terra_handle_t handle, double *temperature);
```

获取电池温度。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `temperature`：[out] 温度，单位摄氏度。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_get_battery_voltage`

```c
TERRA_API terra_status_t terra_raman_get_battery_voltage(terra_handle_t handle, uint8_t voltage[2]);
```

获取电池电压原始数据。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `voltage`：[out] 两字节数组。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_get_battery_info`

```c
TERRA_API terra_status_t terra_raman_get_battery_info(terra_handle_t handle, uint8_t info[3]);
```

获取电池状态原始数据。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `info`：[out] 三字节数组。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_get_pmic_register_status`

```c
TERRA_API terra_status_t terra_raman_get_pmic_register_status(terra_handle_t handle, uint8_t status[2]);
```

获取 PMIC 寄存器状态。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `status`：[out] 两字节数组。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_is_pmic_communication_normal`

```c
TERRA_API terra_status_t terra_raman_is_pmic_communication_normal(terra_handle_t handle, int *normal);
```

查询 PMIC 通信是否正常。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `normal`：[out] 非 0 表示正常。
- 返回：TERRA_OK 表示查询成功。

#### `terra_raman_is_ccd_tec_ready`

```c
TERRA_API terra_status_t terra_raman_is_ccd_tec_ready(terra_handle_t handle, int *ready);
```

查询 CCD TEC 是否到位。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `ready`：[out] 非 0 表示到位。
- 返回：TERRA_OK 表示查询成功。

#### `terra_raman_get_shift_gap`

```c
TERRA_API terra_status_t terra_raman_get_shift_gap(terra_handle_t handle, double *gap);
```

获取拉曼位移 gap。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `gap`：[out] 拉曼位移 gap。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_set_shift_gap`

```c
TERRA_API terra_status_t terra_raman_set_shift_gap(terra_handle_t handle, double gap);
```

设置拉曼位移 gap。
- 参数 `handle`：[in] USB 拉曼一体机句柄。
- 参数 `gap`：[in] 要写入的拉曼位移 gap。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_create_system`

```c
TERRA_API terra_status_t terra_raman_create_system(terra_handle_t spec_handle, terra_handle_t laser_handle, terra_handle_t *raman_handle);
```

创建在线拉曼组合系统。
- 参数 `spec_handle`：[in] 已打开光谱仪句柄。
- 参数 `laser_handle`：[in] 已打开激光器句柄。
- 参数 `raman_handle`：[out] 组合系统句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_destroy_system`

```c
TERRA_API terra_status_t terra_raman_destroy_system(terra_handle_t raman_handle);
```

销毁在线拉曼组合系统。
- 参数 `raman_handle`：[in] 组合系统句柄。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_acquire`

```c
TERRA_API terra_status_t terra_raman_acquire(terra_handle_t raman_handle, const terra_acq_param_t *param, double *buf, int *length);
```

执行一次在线拉曼采集。
- 参数 `raman_handle`：[in] 组合系统句柄。
- 参数 `param`：[in] 采集参数。
- 参数 `buf`：[out] double 光谱数组。
- 参数 `length`：[in,out] 输入容量，返回实际像素数。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_start_spectrum_streaming`

```c
TERRA_API terra_status_t terra_raman_start_spectrum_streaming(terra_handle_t raman_handle, terra_spectrum_cb_t cb, void *user_data);
```

启动在线拉曼连续采谱。
- 参数 `raman_handle`：[in] 组合系统句柄。
- 参数 `cb`：[in] 光谱回调。
- 参数 `user_data`：[in] 回调上下文，可为 NULL。
- 返回：TERRA_OK 表示成功。

#### `terra_raman_stop_spectrum_streaming`

```c
TERRA_API terra_status_t terra_raman_stop_spectrum_streaming(terra_handle_t raman_handle);
```

停止在线拉曼连续采谱。
- 参数 `raman_handle`：[in] 组合系统句柄。
- 返回：TERRA_OK 表示成功。

### 校准与高级操作

#### `terra_calib_set_wavelength`

```c
TERRA_API terra_status_t terra_calib_set_wavelength(terra_handle_t handle, const double *coeffs, int n);
```

设置波长校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[in] 系数数组。
- 参数 `n`：[in] 元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_wavelength`

```c
TERRA_API terra_status_t terra_calib_get_wavelength(terra_handle_t handle, double *coeffs, int *n);
```

获取波长校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[out] 系数数组。
- 参数 `n`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_wavelength_by_group`

```c
TERRA_API terra_status_t terra_calib_get_wavelength_by_group(terra_handle_t handle, int groupId, double *coeffs, int *n);
```

读取指定组四个波长校准系数，不改变当前组。
- 参数 `handle`：设备句柄。
- 参数 `groupId`：组号 0、1、2，分别对应 01–04、28–2B、2C–2F。
- 参数 `coeffs`：输出数组。
- 参数 `n`：输入容量至少为 4；成功输出 4。

#### `terra_calib_set_wavelength_by_group`

```c
TERRA_API terra_status_t terra_calib_set_wavelength_by_group(terra_handle_t handle, int groupId, const double *coeffs, int n);
```

写入指定组四个波长校准系数；原有接口仍访问第 0 组。
- 参数 `handle`：设备句柄。
- 参数 `groupId`：组号 0、1、2。
- 参数 `coeffs`：四个有限浮点系数。
- 参数 `n`：系数数量，必须为 4。

#### `terra_calib_set_active_wavelength_group`

```c
TERRA_API terra_status_t terra_calib_set_active_wavelength_group(terra_handle_t handle, int groupId);
```

指定当前连接计算波长轴所用的组，不写设备；新连接默认为第 0 组。
- 参数 `handle`：设备句柄。
- 参数 `groupId`：组号 0、1、2；读取失败时保持原组。

#### `terra_calib_set_nonlinear`

```c
TERRA_API terra_status_t terra_calib_set_nonlinear(terra_handle_t handle, const double *coeffs, int n);
```

设置非线性校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[in] 系数数组。
- 参数 `n`：[in] 元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_nonlinear`

```c
TERRA_API terra_status_t terra_calib_get_nonlinear(terra_handle_t handle, double *coeffs, int *n);
```

获取非线性校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[out] 系数数组。
- 参数 `n`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_set_raman_shift`

```c
TERRA_API terra_status_t terra_calib_set_raman_shift(terra_handle_t handle, const double *coeffs, int n);
```

设置拉曼位移校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[in] 系数数组。
- 参数 `n`：[in] 元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_raman_shift`

```c
TERRA_API terra_status_t terra_calib_get_raman_shift(terra_handle_t handle, double *coeffs, int *n);
```

获取拉曼位移校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[out] 系数数组。
- 参数 `n`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_set_y_axis`

```c
TERRA_API terra_status_t terra_calib_set_y_axis(terra_handle_t handle, const double *coeffs, int n);
```

设置 Y 轴校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[in] 系数数组。
- 参数 `n`：[in] 元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_y_axis`

```c
TERRA_API terra_status_t terra_calib_get_y_axis(terra_handle_t handle, double *coeffs, int *n);
```

获取 Y 轴校准系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[out] 系数数组。
- 参数 `n`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_set_nonlinear_order`

```c
TERRA_API terra_status_t terra_calib_set_nonlinear_order(terra_handle_t handle, int order);
```

设置非线性校准阶数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `order`：[in] 校准阶数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_nonlinear_order`

```c
TERRA_API terra_status_t terra_calib_get_nonlinear_order(terra_handle_t handle, int *order);
```

获取非线性校准阶数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `order`：[out] 校准阶数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_set_bad_pixels`

```c
TERRA_API terra_status_t terra_calib_set_bad_pixels(terra_handle_t handle, const int32_t *pts, int n);
```

设置坏点列表。
- 参数 `handle`：[in] 设备句柄。
- 参数 `pts`：[in] 坏点像素索引数组。
- 参数 `n`：[in] 元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_get_bad_pixels`

```c
TERRA_API terra_status_t terra_calib_get_bad_pixels(terra_handle_t handle, int32_t *pts, int *n);
```

获取坏点列表。
- 参数 `handle`：[in] 设备句柄。
- 参数 `pts`：[out] 坏点像素索引数组。
- 参数 `n`：[in,out] 输入容量，返回实际元素数。
- 返回：TERRA_OK 表示成功。

#### `terra_calib_set_acn_correction`

```c
TERRA_API terra_status_t terra_calib_set_acn_correction(terra_handle_t handle, const double coeffs[4]);
```

设置 ACN 校正系数。
- 参数 `handle`：[in] 设备句柄。
- 参数 `coeffs`：[in] 固定 4 个 double 系数。
- 返回：TERRA_OK 表示成功。

## API 变更列表

### 1.1.5（2026-12-31，相对 1.1.3）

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

### 1.1.4（2026-12-31，相对 1.1.3）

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

### 1.1.3（2026-12-30，相对 1.1.2）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.1.2` → `1.1.3`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

### 1.1.2（2026-12-22，相对 1.1.1）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.1.1` → `1.1.2`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

### 1.1.1（2026-12-18，相对 1.1.0）

- 新增：`terra_discover_devices`。
- 公共类型或状态定义变更：`terra_types.h`；请人工核对兼容性。
- 版本标识：`1.1.0` → `1.1.1`。
- 行为变化及兼容性：支持QCAT 1402和1201，设备发现

### 1.1.0（2026-12-14，相对 1.0.9）

- 新增：`terra_connect_tcp_device`。
- 版本标识：`1.0.9` → `1.1.0`。
- 行为变化及兼容性：支持QCAT

### 1.0.9（2026-12-10，相对 1.0.8）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.8` → `1.0.9`。
- 行为变化及兼容性：拉曼支持pwm接口

### 1.0.8（2026-12-01，相对 1.0.7）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.7` → `1.0.8`。
- 行为变化及兼容性：修改外触发

### 1.0.7（2026-12-01，相对 1.0.6）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.6` → `1.0.7`。
- 行为变化及兼容性：修改外触发

### 1.0.6（2026-11-27，相对 1.0.5）

- 新增：`terra_connect_usb_device_by_serial`。
- 版本标识：`1.0.5` → `1.0.6`。
- 行为变化及兼容性：修复后重发

### 1.0.5（2026-11-27，相对 1.0.4）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.4` → `1.0.5`。
- 行为变化及兼容性：发布1.0.5

### 1.0.4（2026-11-18，相对 1.0.3）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.3` → `1.0.4`。
- 行为变化及兼容性：支持QMHS 256像素，并修改了发09前不check的bug

### 1.0.3（2026-11-17，相对 1.0.2）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.2` → `1.0.3`。
- 行为变化及兼容性：第一次一键发布- V1.0.3

### 1.0.2（2026-11-17，相对 1.0.1）

- 公共接口声明、类型和状态定义未检测到变化。
- 版本标识：`1.0.1` → `1.0.2`。
- 行为变化及兼容性：未自动判定，发布前请人工核对。

### 1.0.1（2026-11-16，相对 1.0.0）

- **公开 C API 声明：无新增、删除或签名变更。** 对比基线为 `TerraSDK-1.0.0-win-x64.zip` 中的公开头文件；`terra.h`、`terra_types.h` 和 `terra_status.h` 与本次版本更新前一致。
- **版本标识：**`terra_version()` 返回字符串由 `1.0.0` 更新为 `1.0.1`；`TERRA_VERSION_PATCH` 更新为 `1`。
- 本版重新生成接口说明文档；连续采集状态查询、丢帧统计和相关状态码已包含在上述 1.0.0 发布包中，并非本版新增。

### 1.0.0（发布日期未记录）

- 本文档以现存 `TerraSDK-1.0.0-win-x64.zip` 的公开头文件作为基线。该包之前各版本的逐项 API 变更未在此处追溯。

后续发布应在本节按版本倒序记录发布日期及相对上一已发布版本的新增、删除、签名及行为变化，并写明兼容性影响。
