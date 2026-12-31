# TerraSDK CMake 集成说明

本目录包含 TerraSDK 的 CMake package 配置文件。它们供 SDK 使用者在自己的 CMake 工程中通过
`find_package(TerraSDK CONFIG REQUIRED)` 查找 SDK，并链接已导出的导入目标；不需要把 TerraSDK 源码加入用户工程。

## 发布命令

### Windows SDK 和应用一键发布

在 SDK 工程根目录使用 Python 3.10 或更新版本执行：

```powershell
python -X utf8 .\cmake\ReleaseSdk.py --check
python -X utf8 .\cmake\ReleaseSdk.py --notes "填写本版行为变化及兼容性说明"
```

可用 `--version` 指定 SDK 版本，修复测试问题后重发同一版本：

```powershell
# 自动递增版本，不构建 Flavor
python cmake/ReleaseSdk.py

# 指定版本，不构建 Flavor
python cmake/ReleaseSdk.py --version 1.0.8
python cmake/ReleaseSdk.py --version 1.1.4 --allow-api-changes

# 指定版本，同时构建 Flavor
python cmake/ReleaseSdk.py --version 1.0.8 --build-flavor
```



若只编译并打包，不发布，在工程根目录执行：

```
cmake --build build --target package_sdk
```

不传 `--version` 时仍默认递增补丁号。指定版本时同步更新 CMake 和版本头文件的主、次、补丁版本；以低于目标版本的最近 Windows ZIP 为 API 基线。已有目标 ZIP、Flavor 和 wrapper 发布目录会改名为带时间戳的备份，保留旧内容。该参数不能与 `--resume-sdk` 同用；wrapper 有未完成发布时仍须先恢复。API 变化仍需按提示使用 `--allow-api-changes`。

第一条命令只预览并检查，不修改文件。第二条命令递增补丁版本、根据 `terra.h` 生成 API 接口说明，
并在 `SDK_API.md` 和 `RELEASE_NOTES.md` 中新增带日期的版本变更记录，保留历史记录；然后调用
`package_sdk` 生成 Windows x64 ZIP，并生成同版本的完整 C++ 工程源码包
`dist/TerraSDK-<version>-linux-source.zip`，校验源码与当前工程一致。源码包含驱动工厂和工厂模式 API，供目标 Linux 平台自行编译；Windows 二进制 ZIP 不内嵌源码。之后使用该 ZIP 构建 Flavor，并调用 wrapper 的
`scripts/ReleaseWrappers.py --sdk-archive <本次ZIP>` 发布 C# 和 Python。wrapper 脚本会先将 ZIP 中
的 C++ DLL 更新到隔离暂存区，再构建和校验 NuGet 包与 Python wheel，成功后才写回原生 DLL 和版本等文件。
默认使用同级的 `flavor` 和
`terra-sdk-wrapper` 工程，可通过 `--flavor`、`--wrapper` 和 `--build` 指定路径。

需要上一版本的 Windows ZIP 作为 API 比较基线、MSVC、CMake、Ninja、Node.js、
npm、Flavor 的依赖、.NET SDK 以及 Python 的 setuptools、wheel。两个应用目录需要写入权限；
脚本会执行 Flavor 现有构建流程，该流程会清理其 `frontend/dist`，请先确认该目录没有需要保留的数据。
Flavor 输出到新建的 `exports/Flavor-TerraSDK-<SDK版本>`；wrapper 包输出到
`output/releases/TerraSDK-<SDK版本>`。如目标目录已存在，脚本停止而不覆盖该目录。

如果接口声明或公共类型与上一版不同，脚本默认停止；先人工适配和验证两个应用，再使用
`--allow-api-changes`。该开关是人工兼容性确认，不会自动修改语言绑定。行为变化无法仅从头文件推断，
应使用 `--notes` 填写，未填写时文档标记为待人工核对。

SDK 发布失败时恢复版本、接口文档和版本说明原文件；SDK 发布成功后若应用构建失败，SDK ZIP 和版本会保留，
错误信息指明失败步骤。如果 wrapper 存在 `release/pending.json`，保留暂存文件，使用原 ZIP 单独运行
`python -X utf8 <wrapper路径>/scripts/ReleaseWrappers.py --sdk-archive <原ZIP> --resume` 恢复；
不要再次运行 C++ 版本递增命令。构建检查不能代替设备实测。

一键发布使用独立临时构建目录，不会调用 CLion 使用的 `build` 目录中的 Ninja 构建。
如果发布中断后源码版本已递增、对应 ZIP 尚不存在，确认版本及接口文档正确后可用
`python -X utf8 .\cmake\ReleaseSdk.py --resume-sdk --check` 预览，去掉 `--check` 后恢复该版本发布；
该参数不会再次递增版本。发布已生成 ZIP 后不适用该恢复方式。

### 单独生成发布包

在已经配置完成的构建目录中执行以下命令：

| 发布目标 | 命令 | 产物 |
| --- | --- | --- |
| Windows x64 二进制 SDK | `cmake --build out/build/x64-release --target package_sdk` | `dist/TerraSDK-<version>-win-x64.zip` |
| Linux 源码 SDK | `cmake --build out/build/x64-release --target package_linux_source_sdk` | `dist/TerraSDK-<version>-linux-source.zip` |

`package_sdk` 会使用独立 Release 构建目录重新编译 Windows x64 动态库和静态库。
`package_linux_source_sdk` 不编译 Linux 二进制库，可在 Windows、WSL 或 Linux 主机执行；发布包由用户在目标 Linux
设备或对应 sysroot 中自行编译。若同名 ZIP 正被读取，脚本会自动生成带 UTC 时间戳后缀的 ZIP，避免覆盖失败。
Linux 依赖、构建、udev 权限和设备验证说明见 `doc/BUILD_LINUX.md`。



## 发布包目录

请保持发布包的目录结构完整，配置文件会根据发布包根目录定位头文件和库文件：

```text
TerraSDK-1.0.1-win-x64/
├── bin/                  # terra.dll
├── cmake/                # 本目录中的 package 配置及导入目标文件
├── include/terra/        # 公共头文件
└── lib/                  # terra.lib、terra_static.lib 及静态库依赖
```

## 动态库方式（推荐）

用户工程的 `CMakeLists.txt` 示例：

```cmake
cmake_minimum_required(VERSION 3.16)
project(MyTerraApp LANGUAGES CXX)

find_package(TerraSDK CONFIG REQUIRED
    PATHS "${TERRA_SDK_ROOT}/cmake"
    NO_DEFAULT_PATH)

add_executable(my_terra_app main.cpp)
target_link_libraries(my_terra_app PRIVATE TerraSDK::terra)
```

将 `TERRA_SDK_ROOT` 设置为解压后的发布包根目录。配置和构建示例（PowerShell）：

```powershell
cmake -S . -B build -DTERRA_SDK_ROOT="W:/SDK/TerraSDK-1.0.1-win-x64"
cmake --build build --config Release
```

Windows 运行程序时必须能找到 `bin/terra.dll`。可将 DLL 复制到可执行文件所在目录，或将 SDK 的 `bin` 目录加入 `PATH`。
随包提供的 `samples/single_frame` 和 `samples/laser` 已在构建后自动复制 DLL，可参考其独立 CMake 工程。

## 静态库方式

发布包提供 Release 版静态库目标 `TerraSDK::terra_static`。将上例链接行改为：

```cmake
target_link_libraries(my_terra_app PRIVATE TerraSDK::terra_static)
```

静态目标会通过 CMake 配置自动带入发布包附带的 `spdlog.lib`、`libusb-1.0.lib` 和 Windows `ws2_32` 依赖，无需重复手动添加。
静态库仅提供 Release 版本；用户程序应使用兼容的 Release MSVC 运行库配置，不能将该库与不兼容的 Debug CRT 混用。

## 导出的目标

- `TerraSDK::terra`：动态库，链接时使用 `lib/terra.lib`，运行时需要 `bin/terra.dll`。
- `TerraSDK::terra_static`：Release 静态库；仅当发布包包含 `lib/terra_static.lib` 时可用。

头文件通过导入目标自动添加，通常不需要手动设置 `include_directories`。版本兼容性检查由
`TerraSDKConfigVersion.cmake` 提供；可使用 `find_package(TerraSDK 1.0 CONFIG REQUIRED)` 请求兼容版本。
