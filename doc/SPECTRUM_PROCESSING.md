# 光谱软件校正与采集接口迁移

本次为不兼容 ABI 变更。不得将新 DLL 直接交给按旧头文件编译的程序。C++ 应用重新编译；C#/Python 的 P/Invoke、ctypes 与回调声明需同步增加参数。

## 接口

- `terra_spectrum_set_background(handle, data, length, enabled)`：复制未经本软件流水线处理的背景。`NULL, 0` 只切换开关。背景属于当前设备连接并保存输出方向，数据需与该设备的像素数和方向一致。
- `terra_spectrum_set_nonlinear_enabled`、`terra_spectrum_set_dark_current_enabled`、`terra_spectrum_set_stray_light_enabled`：0关闭、1开启，默认关闭。
- `terra_calib_set_stray_light_points` / `terra_calib_get_stray_light_points`：最多四个点，范围1至9999且采集时不得超过像素数。0个点可清除设备配置。读写命令为18字节的05 31 / 06 31，四位ASCII槽位，未使用槽位0000。

以下采集函数新增最后一个 `terra_spectrum_processing_info_t *processing_info` 参数：

```cpp
terra_get_spectrum(handle, data, &length, &info);
terra_get_fresh_spectrum(handle, data, &length, &info);
terra_get_spectra_from_frame_buffer(handle, data, &frames, &pixels, auto_check, infos);
terra_get_spectra_info_from_frame_buffer(handle, data, frame_infos, &frames, &pixels, auto_check, infos);
```

多帧 `infos` 容量必须至少为传入的帧容量。可传NULL忽略信息，但新参数仍必须提供。连续采集回调签名变为：

```cpp
void callback(terra_handle_t handle, const double *data, int32_t length,
              const terra_spectrum_processing_info_t *info, void *context);
```

回调内的数据和info仅在该次调用期间有效，需要长期使用时自行复制。单次和整批多帧使用同一配置快照；连续采集的系数、杂散点和设备身份在启动时加载，修改这些设备参数后应停止并重启流。背景和开关的更新在后续回调可见；新增启用但启动时未加载算法参数的校正会报告参数错误，建议停止后完成配置再启动。

## 顺序和依赖

顺序为扣背景、非线性、暗电流、杂散光。全部关闭时数据沿用现有坏点处理后的结果。

- 背景启用时要求背景存在、长度和方向匹配。
- 非线性和杂散光均要求开启扣背景且背景有效，杂散光不依赖非线性。
- 用户通过公开接口设置积分时间后保留原背景和全部处理开关，后续校正继续使用原背景。背景更新由用户显式设置。
- 非线性采用旧SDK公式 `x / polynomial(x)`，系数低阶在前。
- 暗电流：GODP 用首4点、尾10点均值线性插值形成基线；其他型号用最小20点均值。沿用旧算法的基线估计，但不执行旧算法的负值截零或整数舍入。
- 杂散光：在当前已完成前序处理的光谱中，取配置点位的均值并从整条光谱扣除。设备点位全为0000（解码后为空）表示无需杂散光校正，跳过该阶段，不报错；requested_flags保留杂散光位，applied_flags不设置杂散光位。读取失败或非零点位无效仍报错，扣背景依赖保持不变。
- 所有阶段保留负值；分母为0、非有限计算结果视为算法失败。

## 错误与元数据

`requested_flags`表示用户请求；`applied_flags`仅表示成功提交的阶段；`failed_stage`使用步骤位标志；`processing_status`给出错误码。

前置条件错误在取谱前返回：-401缺少背景、-402背景不匹配、-403依赖未满足、-404算法参数无效；设备参数读取失败保留原错误码。连续采集中背景缺失时，后续帧通过info和日志报告失败，原数据仍交给回调，不在回调线程自动停止设备。

实际采集失败返回设备错误。算法失败返回TERRA_OK和失败前最后成功阶段的光谱，并填写info、写WARN日志，不继续后续校正。每阶段均使用临时缓冲，避免部分修改泄漏。原始输入不会被流水线修改。

本功能不新增任何自动写设备参数或发射激光的行为。
