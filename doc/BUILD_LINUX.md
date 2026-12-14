# Terra SDK Linux 构建说明

## 适用范围

Linux 源码发布包不携带预编译 `libterra.so`。请在目标 Linux 平台原生编译，或使用与目标系统匹配的 sysroot 交叉编译。

已验证的最小依赖为：CMake 3.10+、支持 C++17 的 GCC/G++、pkg-config 和 libusb-1.0 开发包。

## Ubuntu/Debian 安装依赖

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build pkg-config libusb-1.0-0-dev
```

## 构建动态库和静态库

```bash
cmake -S . -B build \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DTERRA_BUILD_TESTS=OFF \
  -DTERRA_BUILD_SAMPLES=OFF \
  -DTERRA_BUILD_STATIC_LIBRARY=ON

cmake --build build -j "$(nproc)"
cmake --install build --prefix ./install
```

构建结果为 `build/src/libterra.so`；启用静态库时还会生成 `build/src/libterra_static.a`。

## 编译独立 Demo

先将 SDK 安装到固定目录，再使用发布包中的独立示例工程编译 Demo。以下命令假设当前目录为 SDK 源码根目录：

```bash
export TERRA_SDK_ROOT="$(pwd)/install"
export LD_LIBRARY_PATH="${TERRA_SDK_ROOT}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
```

### 单缓存 USB 光谱仪 Demo

适用于 RAPI、GODZ、TRES、TREH 等不支持设备端多帧缓存的光谱仪；B7BP Raman 也会被识别为光谱设备。

```bash
cmake -S samples/single_frame -B demo-build/single-frame \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DTERRA_SDK_ROOT="${TERRA_SDK_ROOT}"
cmake --build demo-build/single-frame

./demo-build/single-frame/single_frame_spectrometer_example 2000
```

程序会自动扫描已授权的 USB 设备，预热一次后统计两秒单帧采集帧率。成功时将输出设备序列号、像素数、帧数和 FPS。

### 多缓存光谱仪与 QCAM Demo

适用于 GODP、QMHS 和 QCAM。示例会设置积分时间 10 ms、平均次数 1、缓存帧数 10；读取一批缓存光谱后连续采集十秒。

编译：

```bash
cmake -S samples/multi_frame -B demo-build/multi-frame \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DTERRA_SDK_ROOT="${TERRA_SDK_ROOT}"
cmake --build demo-build/multi-frame
```

验证 USB GODP 或 QMHS：

```bash
./demo-build/multi-frame/multi_frame_spectrometer_example --usb GODP
./demo-build/multi-frame/multi_frame_spectrometer_example --usb QMHS
```

验证 QCAM：

```bash
./demo-build/multi-frame/multi_frame_spectrometer_example \
  --qcam 192.168.1.10 5001 192.168.1.109
```

其中最后一个 IP 必须替换为运行 SDK 的 Linux 主机实际网卡地址，可通过 `ip -4 addr` 查询。

### 串口激光器 Demo

> 此 Demo 会实际发射激光：依次设置 100、200、300、400、500 mW，每档发射 5 秒。仅在光路、护目镜和现场安全措施确认无误后执行。

```bash
cmake -S samples/laser -B demo-build/serial-laser \
  -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DTERRA_SDK_ROOT="${TERRA_SDK_ROOT}"
cmake --build demo-build/serial-laser

ls -l /dev/ttyUSB* /dev/ttyACM*
./demo-build/serial-laser/serial_laser_example /dev/ttyUSB0 115200
```

请将 `/dev/ttyUSB0` 和 `115200` 替换为实际串口路径和设备波特率。

## USB 权限

安装包中的 `udev/99-terra-usb.rules` 包含已支持 USB 设备的 VID/PID 规则。安装后重新插拔 USB 设备：

```bash
sudo install -m 0644 udev/99-terra-usb.rules /etc/udev/rules.d/99-terra-usb.rules
sudo groupadd -f plugdev
sudo usermod -aG plugdev "$USER"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
```

重新登录后，SDK 用户即可访问对应 USB 设备。串口激光器用户还需加入 `dialout` 组：

```bash
sudo usermod -aG dialout "$USER"
```

## 设备验证

- USB 光谱仪与 B7BP Raman：确认 `lsusb` 可见设备，且用户对 `/dev/bus/usb/*` 有读写权限；先执行单缓存或多缓存 Demo。
- 串口激光器：使用 `/dev/ttyUSB*` 或 `/dev/ttyACM*`，不可使用 Windows 的 `COMx` 名称；先确认 TEC 状态再执行发射流程。
- QCAM：设备与运行 SDK 的 Linux 主机必须处于同一网段；通过 `--qcam` 传入设备 IP、端口和 Linux 本机 IP。

激光器或 B7BP 的发射测试必须在确认光路、防护和现场安全措施后执行。
