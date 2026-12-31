# Terra SDK 1.1.3 Linux 源码工程开发使用说明

适用交付包：`TerraSDK-1.1.3-linux-source.zip`。本文面向在 Linux 上编译 SDK 并开发 C/C++ 应用的用户。

## 1. 交付内容与环境要求

该包包含源码，不包含可直接运行的 Linux 动态库。请在目标平台编译；Windows DLL 不能在 Linux 使用。x86_64、ARM64 等平台需要各自构建，不可混用库文件。交叉编译还需匹配目标系统的工具链、sysroot 和 libusb。

| 目录 | 内容 |
| --- | --- |
| `include/terra` | 公开 C API、C++ 包装接口、状态码和类型 |
| `src` | SDK、驱动和通信实现 |
| `libs` | 内置 spdlog、libusb 头文件及离线测试依赖 |
| `samples` | 可独立构建的用户示例 |
| `tests` | 模拟测试及实机测试程序 |
| `cmake` | 构建、安装和打包配置 |
| `udev` | USB 权限规则 |
| `doc` | API 和平台说明 |

SDK 源码和随附 C++ 示例按 C++17 构建。建议使用支持 C++17 的 GCC/G++（如 GCC 9 或以上）、CMake 3.16 或以上、Ninja、pkg-config 和 libusb-1.0 开发包。源码声明的 CMake 最低版本为 3.10，但本文的 `-S/-B`、`--install` 命令需较新版本。

Ubuntu/Debian 安装依赖：

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build pkg-config libusb-1.0-0-dev unzip
cmake --version
g++ --version
pkg-config --modversion libusb-1.0
```

其他发行版请安装对应的软件包。无需另行安装 spdlog。默认不要启用全部测试，以免引入无关的实机测试构建。

## 2. 解压、编译与安装

```bash
unzip TerraSDK-1.1.3-linux-source.zip
cd TerraSDK-1.1.3-linux-source

cmake -S . -B build-linux -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DTERRA_BUILD_TESTS=OFF \
  -DTERRA_BUILD_SAMPLES=OFF \
  -DTERRA_SHARED_LIBS=ON \
  -DTERRA_BUILD_STATIC_LIBRARY=OFF
cmake --build build-linux --parallel 4
cmake --install build-linux --prefix "$PWD/install"

export TERRA_SDK_ROOT="$PWD/install"
export LD_LIBRARY_PATH="$TERRA_SDK_ROOT/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

以上操作无需 root，安装到当前用户可写的目录。内存较少的设备可把并行数改为 1 或 2。

主要产物：

```text
build-linux/src/libterra.so    # 构建产物
install/
├── include/terra/            # 用户工程使用的公开头文件
├── lib/libterra.so           # 运行时动态库
├── cmake/                    # find_package 配置
├── docs/                     # 安装后的文档
└── samples/                  # 示例源码
```

`TERRA_SDK_ROOT` 必须指向上述安装目录，不是源码根目录。源码中的 `cmake/*.in` 是模板，不能直接供用户工程 `find_package` 使用。

若需要静态库，配置时增加 `-DTERRA_BUILD_STATIC_LIBRARY=ON`，会额外生成 `build-linux/src/libterra_static.a`。Linux 静态集成需自行确认 spdlog、libusb、线程等依赖的链接，本文默认采用动态库集成。

## 3. 用户 C++ 工程集成

建立用户工程，例如 `my-terra-app`，放入 `main.cpp` 和以下 `CMakeLists.txt`：

```cmake
cmake_minimum_required(VERSION 3.16)
project(MyTerraApp LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(TerraSDK CONFIG REQUIRED
    PATHS "${TERRA_SDK_ROOT}/cmake"
    NO_DEFAULT_PATH)
add_executable(my_terra_app main.cpp)
target_link_libraries(my_terra_app PRIVATE TerraSDK::terra)
```

下例通过公开 C API 连接 QCAT 并采集一条光谱；应用可使用 C++ 编写，无需依赖 SDK 内部驱动类：

```cpp
#include <terra/terra.h>
#include <cstring>
#include <iostream>
#include <vector>

int main()
{
    terra_set_log_level(3);
    terra_net_param_t parameter = {};
    std::strcpy(parameter.remote_ip, "192.168.1.10");
    parameter.remote_port = 5001;
    // QCAT TCP：local_ip 保持为空。
    terra_handle_t handle = TERRA_INVALID_HANDLE;
    terra_status_t status = terra_connect_net_device(&parameter, &handle);
    int pixels = 0;
    if (status == TERRA_OK)
    {
        status = terra_spectrometer_get_pixel_count(handle, &pixels);
    }
    if (status == TERRA_OK)
    {
        status = terra_spectrometer_set_trigger_mode(handle, TERRA_TRIGGER_FREE);
    }
    if (status == TERRA_OK)
    {
        status = terra_set_integration_time(handle, 10.0);
    }
    if (status == TERRA_OK)
    {
        status = terra_spectrometer_set_average_count(handle, 1);
    }
    if (status == TERRA_OK && pixels > 0)
    {
        std::vector<double> spectrum(static_cast<size_t>(pixels));
        int length = pixels;
        status = terra_get_spectrum(handle, spectrum.data(), &length);
        if (status == TERRA_OK)
        {
            std::cout << "pixels=" << length << ", first=" << spectrum.front() << '\n';
        }
    }
    if (handle != TERRA_INVALID_HANDLE)
    {
        terra_close_device(handle);
    }
    terra_shutdown();
    std::cout << "status=" << status << '\n';
    return status == TERRA_OK ? 0 : 1;
}
```

在用户工程目录执行（将路径替换为实际安装路径）：

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DTERRA_SDK_ROOT=/absolute/path/TerraSDK-1.1.3-linux-source/install
cmake --build build --parallel 4
export LD_LIBRARY_PATH="/absolute/path/TerraSDK-1.1.3-linux-source/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
./build/my_terra_app
```

该示例会设置运行时积分时间和触发模式，不写入 CCD 或校准参数。10 ms 不保证适合全部型号，应查询对应型号的积分范围。完整声明以随包 `include/terra/terra.h` 和 `doc/SDK_API.md` 为准。

## 4. 设备连接方式

| 设备 | 连接方式 | 用户侧准备 |
| --- | --- | --- |
| USB 光谱仪/拉曼 | `terra_connect_usb_devices` | 安装 udev 规则，确认 USB 可见 |
| QCAT | `terra_connect_net_device`，`local_ip` 为空 | 设备 IP、TCP 端口、主机路由正确 |
| QCAM | 同接口，填写 `local_ip` | 指定主机真实网卡 IPv4，使用 UDP |
| 串口激光器 | 参考 `samples/laser` | `/dev/ttyUSB*` 或 `/dev/ttyACM*` 及波特率 |

QCAM 示例参数：远端 `192.168.1.10:5001`，本机 `192.168.1.109`。本机 IP 必须替换为实际地址。可用以下命令检查网络：

```bash
ip -4 addr
ip route get 192.168.1.10
```

普通连接要求设备身份和 CCD 参数有效。设备未配置时，可在连接前调用 `terra_set_factory_mode(1)`；不能在已有连接或连接任务期间切换。工厂模式允许配置不完整的设备连接及尝试采集，但采集仍可能因设备参数不完整而失败。使用工厂接口写入设备参数前，应确认型号和参数值；CCD 型号变化后关闭并重新连接，以重新选择驱动和帧布局。具体工厂行为以该交付 ZIP 中的源码为准。

## 5. USB 与串口权限

从源码根目录执行：

```bash
sudo groupadd -f plugdev
sudo install -m 0644 udev/99-terra-usb.rules /etc/udev/rules.d/99-terra-usb.rules
sudo usermod -aG plugdev "$USER"
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
```

注销并重新登录后，重新插拔设备。可用 `lsusb` 检查枚举情况。串口用户还需按系统配置加入 `dialout` 组并重新登录：

```bash
sudo usermod -aG dialout "$USER"
ls -l /dev/ttyUSB* /dev/ttyACM*
```

设备应由一个应用独占访问，避免其他测试程序同时打开。

## 6. 编译随附示例

以下命令在源码根目录执行，并沿用第 2 节的环境变量。

### USB 单帧

```bash
cmake -S samples/single_frame -B demo-build/single-frame -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DTERRA_SDK_ROOT="$TERRA_SDK_ROOT"
cmake --build demo-build/single-frame --parallel 4
./demo-build/single-frame/single_frame_spectrometer_example 2000
```

程序自动选择适合的单帧 USB 设备，预热后统计约 2000 ms 的采集结果。

### QCAM / USB 多帧

```bash
cmake -S samples/multi_frame -B demo-build/multi-frame -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DTERRA_SDK_ROOT="$TERRA_SDK_ROOT"
cmake --build demo-build/multi-frame --parallel 4
./demo-build/multi-frame/multi_frame_spectrometer_example --qcam 192.168.1.10 5001 192.168.1.109
# USB 设备使用下面任一命令：
# ./demo-build/multi-frame/multi_frame_spectrometer_example --usb GODP
# ./demo-build/multi-frame/multi_frame_spectrometer_example --usb QMHS
```

该示例的 `--qcam` 参数用于 UDP，不是 QCAT TCP 参数。QCAT 可使用第 3 节代码；测试源码见 `tests/QCAT`，实机测试不应当作普通离线单元测试运行。

### 串口激光器

```bash
cmake -S samples/laser -B demo-build/laser -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DTERRA_SDK_ROOT="$TERRA_SDK_ROOT"
cmake --build demo-build/laser --parallel 4
```

运行前阅读 `samples/laser/main.cpp`：此示例包含实际激光发射和功率切换，不是只读探测。按设备额定功率、波特率和现场操作规程确认后，使用 `serial_laser_example /dev/ttyUSB0 115200`。低功率型号不可直接套用示例中的高功率测试序列。

## 7. 采集与资源管理

- 积分时间单位为 ms；平均次数 1 表示不做多次平均。
- `terra_get_spectrum` 的 `length` 输入为缓冲区容量，输出为实际点数；请先查询像素数再分配缓冲区。
- 单次读取可能等待积分或外触发，应在工作线程执行，避免阻塞界面。
- 连续采集使用 `terra_start_spectrum_streaming`；回调应尽快复制所需数据并返回，不持有回调数据指针。
- 停止使用 `terra_stop_spectrum_streaming`，同时检查 `terra_get_spectrum_stream_status` 的 `last_error`。不要只以启动成功判断持续采集正常。
- 修改参数是否允许在流运行时执行，依设备驱动而定；遇到 `-302` 应停止、修改、再启动。
- 正常退出及异常路径都应关闭设备并调用 `terra_shutdown`，以完成资源和异步日志清理。

## 8. 日志与排查

`terra_set_log_level(3)` 开启 INFO/WARN/ERROR；设为 4 增加 DEBUG；0 关闭。日志写入**进程当前工作目录**的 `logs/terra.log`，不是固定在库或程序所在目录。单文件最大 10 MiB，保留最近 5 个历史文件。长时间性能测试建议避免 DEBUG。

| 现象 / 错误 | 排查方向 |
| --- | --- |
| 找不到 libusb-1.0 | 安装开发包，检查 `pkg-config --modversion libusb-1.0` |
| 找不到 TerraSDKConfig.cmake | 先执行安装，`TERRA_SDK_ROOT` 指向安装目录 |
| `libterra.so: cannot open shared object file` | 检查 `LD_LIBRARY_PATH`、`ldd ./程序路径` |
| ELF 架构不匹配 | 用 `file` 检查程序和库，确认同架构、同目标系统 |
| USB 无设备 / access denied | 检查 udev、组权限、USB 连接和其他占用进程 |
| `-2` 参数错误 | 检查积分范围、平均次数、端口和缓冲区容量 |
| `-3` 不支持 | 检查型号、功能及配置是否适用 |
| `-4` 超时 | 查看具体阶段：触发等待、缓存就绪、命令回复或数据接收 |
| `-7` 回复无效 | 保留原始回复、实际加载版本、配置及日志定位 |
| `-102` 设备关闭 / `-103` 设备 I/O | 检查连接生命周期、网络或 USB 状态 |
| `-302` 连续采集运行中 | 停止流后再执行冲突操作 |

向技术支持提供：设备序列号、CCD/固件、主机架构、发行版、SDK `terra_version()`、构建参数、错误码、复现步骤和对应时段日志。日志可能包含设备序列号和网络地址，请按所在单位要求提供。

## 9. 验收与版本说明

建议依次验证：编译安装成功 → 用户工程链接成功 → 设备连接 → 单帧点数 → 连续采集 → 停止无回调 → 重连 → 参数切换。外触发、长时间稳定性、断线恢复、不同型号和架构需分别验证。

本文依据交付 ZIP 的构建文件、公开头文件和示例核对。本文编写期间未在 Linux 上重新执行全套构建或逐型号实机测试，不表示所有发行版和设备组合均已验证。版本更新以随包 `RELEASE_NOTES.md`、`VERSION.txt`（安装后生成）及公开头文件为准。
