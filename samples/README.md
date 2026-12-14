# Terra SDK 用户示例

编译（激光器）：
cd W:\work\terra-sdk
cmd.exe /d /s /c 'call "C:\Program Files\Microsoft Visual Studio\18\Community\Common7\Tools\VsDevCmd.bat" -arch=x64 -host_arch=x64 && cmake -S . -B out\laser-example -G Ninja -DCMAKE_BUILD_TYPE=Debug -DTERRA_BUILD_SAMPLES=ON -DTERRA_BUILD_TESTS=OFF && cmake --build out\laser-example --target example_serial_laser --parallel 4'
运行：
.\out\laser-example\samples\example_serial_laser.exe COM9 115200

发布包包含以下可独立构建的用户调用示例：

```text
samples/
├── single_frame/                 # 单帧光谱仪用户调用示例及独立 CMakeLists.txt
├── laser/                        # 串口激光器用户调用示例及独立 CMakeLists.txt
└── multi_frame/                  # 多帧缓存光谱仪用户调用示例及独立 CMakeLists.txt
```

## 多帧缓存光谱仪示例

`samples/multi_frame` 默认连接 QCAM 网口设备，参数为远端 `192.168.1.10:5001`、本机 `192.168.1.109`。
也可以通过 `--usb QMHS` 或 `--usb GODP` 扫描并选择对应 USB 多帧设备。示例设置积分时间 10 ms、
平均次数 1、缓存帧数 10，先读取一批缓存光谱，再连续采集 10 秒并统计回调帧数，最后停止采集、
关闭设备并释放 SDK。

在 SDK 源码根目录构建并运行：

```powershell
cmake -S . -B out/multi-frame-example -G Ninja -DCMAKE_BUILD_TYPE=Debug -DTERRA_BUILD_SAMPLES=ON -DTERRA_BUILD_TESTS=OFF
cmake --build out/multi-frame-example --target example_multi_frame_spectrometer --parallel 4
.\out\multi-frame-example\samples\example_multi_frame_spectrometer.exe
.\out\multi-frame-example\samples\example_multi_frame_spectrometer.exe --usb QMHS
.\out\multi-frame-example\samples\example_multi_frame_spectrometer.exe --usb GODP
```

若使用独立 SDK 发布包：

```powershell
cmake -S samples/multi_frame -B multi-frame-build
cmake --build multi-frame-build
multi-frame-build\multi_frame_spectrometer_example.exe
```

该示例仅包含 `<terra/terra.hpp>`，通过 `find_package(TerraSDK CONFIG REQUIRED)` 查找
发布根目录的 `cmake/TerraSDKConfig.cmake`，不引用 SDK 源码或构建目录。示例通过
`terra_spectrometer_supports_frame_buffer()` 选择不支持设备端多帧缓存的光谱仪，不按型号
或序列号筛选。

在 SDK 发布根目录执行以下命令构建动态库示例：

```powershell
cmake -S samples/single_frame -B sample-build
cmake --build sample-build
```

若需要使用发布包内的 Release 静态库：

```powershell
cmake -S samples/single_frame -B sample-static-build -DTERRA_SDK_USE_STATIC_LIBRARY=ON
cmake --build sample-static-build
```

静态库只提供 Release 版本；示例会在单配置生成器下自动选择 Release。用户自己的工程
也必须使用兼容的 Release MSVC 运行库。运行默认 10 秒帧率测量：

```powershell
sample-build\single_frame_spectrometer_example.exe
```

## 串口激光器示例

`samples/laser` 通过公开 C API 连接用户指定的串口激光器，读取序列号、固件版本和激发波长，
随后从 100 mW 递增到 500 mW，每次增加 100 mW、发射 3 秒；每次关闭发射后都会读取并打印
当前 TEC 温度，并在发生错误时关闭激光器。

> 此示例会实际发射激光。运行前请确认光路、护目镜和现场安全措施均已就绪。

```powershell
cmake -S samples/laser -B laser-sample-build
cmake --build laser-sample-build
laser-sample-build\serial_laser_example.exe COM9 115200
```
