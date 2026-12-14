# Terra SDK 开发与发布说明

> 工程版本：`1.0.1`（以 `CMakeLists.txt` 和 `include/terra/terra_version.h` 为准）
>
> 文档定位：描述当前仓库实际实现、开发构建、测试和发布流程。
> 对外接口细节：参阅 [`SDK_API.md`](SDK_API.md)。

## 1. 仓库范围与权威来源

本仓库实现 Terra 原生 SDK，包括 C ABI、C++17 便利包装层、设备发现与驱动、传输层、测试和 C/C++ 示例。Java、Node.js、Python、C#、LabVIEW 等语言绑定不属于本仓库；绑定应调用已发布的 C ABI，不应依赖 `src/` 内部类。

接口和构建信息的权威来源如下：

| 内容 | 权威位置 |
| --- | --- |
| C ABI 声明、参数与导出符号 | `include/terra/terra.h` |
| 状态码、设备类型、结构体 | `include/terra/terra_status.h`、`include/terra/terra_types.h` |
| C++17 包装层 | `include/terra/terra.hpp` |
| SDK 版本 | `CMakeLists.txt`、`include/terra/terra_version.h` |
| 驱动源文件清单及编译选项 | `src/CMakeLists.txt` |
| 测试目标 | `tests/CMakeLists.txt` |
| 用户集成和 API 用法 | [`SDK_API.md`](SDK_API.md)、`samples/README.md` |
| 发布包内容 | 顶层 `CMakeLists.txt` 的安装规则、`cmake/PackageSdk.cmake` |

若文档与头文件或构建配置不一致，以当前代码为准，并在同一变更中修正文档。

## 2. 代码结构和调用路径

```text
应用 / 外部语言绑定
        │
        ├── C 调用 ───────────────┐
        └── C++17 terra.hpp ──────┤
                                  ▼
                         include/terra/terra.h
                                  ▼
                         src/c_api/terra_c_api.cpp
                                  ▼
            facade / HandleRegistry / LogicalDevice
                   ┌──────────────┴────────────┐
                   ▼                           ▼
             drivers/*                  services/discovery
                   ▼                           ▼
    transports/usb, network, serial ◄──────────┘
```

| 目录 | 当前职责 |
| --- | --- |
| `include/terra` | 发布的 C ABI、类型、状态码、版本和 C++17 头文件包装层 |
| `src/c_api` | C ABI 实现；检查句柄/参数并把请求分派到驱动 |
| `src/facade`、`src/core` | SDK 生命周期、逻辑设备、句柄注册和型号配置 |
| `src/services` | 设备发现 |
| `src/drivers` | 设备接口、型号驱动、命令定义和工厂 |
| `src/transports` | USB、UDP 网口和 Windows 串口传输 |
| `src/utils` | 光谱数据转换、算法和日志 |
| `tests` | 设备接口、采集、帧率和公开头文件检查 |
| `samples` | 随 SDK 提供的 C/C++ 用户示例 |
| `doc` | API、开发、第三方许可等文档 |
| `cmake` | SDK 安装配置、版本信息和发布包脚本 |

### 2.1 当前驱动覆盖

下表表示源码工厂中已注册的驱动类型，不代表所有型号/固件均已通过发布级硬件认证。能力支持应通过设备能力接口和对应文档确认。

| 连接方式 | 工厂注册的驱动/型号 |
| --- | --- |
| USB 光谱仪 | RAPI、TRES、TREH、GODP、GODZ、QMHS；未知型号由通用 USB 驱动兜底 |
| USB 拉曼一体机 | B7BP，由 USB 光谱仪工厂按设备型号创建 |
| 网口光谱仪 | QCAM 11620、17112、1201、12601、13496；由设备 CCD 型号选择具体驱动 |
| 串口激光器 | Windows 串口激光器驱动，显式提供 COM 端口和串口参数连接 |
| 在线拉曼 | C API 组合已打开的光谱仪与激光器句柄，创建虚拟拉曼句柄 |

## 3. 公共接口与 ABI 约定

### 3.1 C ABI

`terra.h` 是不同编译器和语言绑定之间的原生接口边界。导出函数使用 C 调用约定和 `terra_status_t`；公开结构体位于 `terra_types.h`。修改公开函数签名、调用约定、结构体布局或既有枚举值，都可能破坏 ABI。

- 不在 C ABI 中暴露 STL 容器、C++ 引用、模板、异常或内部驱动对象。
- 新接口必须在 `terra.h` 声明、在 `src/c_api/terra_c_api.cpp` 实现，并覆盖空指针、容量、数值范围、句柄和不支持设备等情况。
- 数组接口应使用指针和明确长度；长度的输入/输出语义必须在接口注释中说明。
- `TERRA_OK` 表示成功；`TERRA_STATUS_PENDING` 表示请求已排队、待应用。其他负值为错误，见 `terra_status.h` 和 `SDK_API.md`。语言绑定应保留并报告原始状态码。
- 统一设备能力时，应沿用现有按句柄动态分派的 C API 模式，不为同一概念额外增加容易混淆的设备专属别名。

有些历史字符串输出接口没有容量参数（例如序列号、固件版本和 FPGA 版本读取）。当前实现会写入最多 16 个字符并补一个 `\0`；调用方至少提供 17 字节缓冲区。新接口应采用带容量参数的形式。调用前应逐项检查对应声明和实现，不能仅凭其他字符串接口推断缓冲区规则。

### 3.2 C++ 包装层

`terra.hpp` 是头文件形式的 C++17 包装层，内部只调用 C ABI。它提供 `terra::Sdk`、移动语义的 `terra::Device`、`Status`、`Result<T>` 和 `AcquisitionConfig` 等便利类型。包装层不拥有第二套设备实现，也不直接调用 `src/` 内部驱动。

该头文件使用 `std::optional` 等 C++17 功能；使用者需要以 C++17 或更高标准编译。新增 C API 后，若适合 C++ 用户使用，应同步增加包装方法，并在 `tests/test_cpp_api_compile.cpp` 中加入编译覆盖。

注意：顶层 CMake 当前声明了 `TERRA_BUILD_CPP_FACADE` 选项，但工程配置中没有读取该选项控制构建；`terra.hpp` 是否可用不由该选项开关。

## 4. 生命周期、线程和数据所有权

推荐调用顺序：

```text
terra_connect_*（连接接口自动初始化 SDK）
        ↓
使用连接返回的句柄查询、配置、采集
        ↓
停止流式采集并关闭设备
        ↓
terra_shutdown（也会负责关闭仍注册的设备）
```

- `terra_handle_t` 由 SDK 管理；关闭设备或 SDK 后不可继续使用旧句柄。
- 同一 USB 序列号重复连接时，当前 USB 发现流程会复用已打开句柄；不要自行复制或伪造句柄。
- 多数驱动通过设备级命令执行器串行化同一设备的传输操作；不要据此假设不同驱动的所有状态缓存均支持任意并发访问。
- 连续采集回调的数据指针仅在本次回调期间有效。需要异步处理时应立即复制数据，避免回调中长时间阻塞。
- 设备流式采集期间，一次性取谱、直接读写采集缓存等操作可能与流任务竞争。具体限制和队列行为见 `SDK_API.md`。
- C++ 包装层的 `Device` 持有并在析构时关闭句柄；`Sdk` 在析构时关闭 SDK。应确保 `Device` 对象先于所属 `Sdk` 销毁。

## 5. 开发环境与构建

### 5.1 当前支持的构建环境

- 当前发布目标：Windows x64、MSVC、Ninja；仓库提供的 configure presets 会在 Windows 主机启用。
- SDK 源码按 C++17 编译；Windows 使用仓库内的 libusb 导入库，日志依赖为 `libs/spdlog`。
- 测试默认启用并从 `libs/googletest-1.14.0.zip` 离线获取 GoogleTest。启用测试时建议 CMake 3.16 或更高版本；顶层 `CMakeLists.txt` 声明的最低版本是 3.10，但测试子目录要求 3.16。
- `package_sdk` 发布脚本只支持 Windows x64。不要将当前发布脚本视为已验证的跨平台打包流程。

### 5.2 CMake 选项

| 选项 | 默认值 | 当前作用 |
| --- | --- | --- |
| `TERRA_BUILD_TESTS` | `ON` | 添加测试和硬件测试目标 |
| `TERRA_BUILD_SAMPLES` | `OFF` | 添加 `samples` 用户示例 |
| `TERRA_BUILD_EXAMPLES` | `OFF` | 兼容旧名称；开启时也会添加 `samples` |
| `TERRA_SHARED_LIBS` | `ON` | 构建 `terra` 动态库；关闭时构建静态库 |
| `TERRA_BUILD_STATIC_LIBRARY` | `OFF` | 在动态库构建之外额外构建 `terra_static` |
| `TERRA_PACKAGE_OUTPUT_DIRECTORY` | `${CMAKE_BINARY_DIR}/dist` | CPack 输出目录；发布目标会覆盖为源码目录下的 `dist` |

### 5.3 常规构建

在带有 MSVC x64 编译环境的终端中使用预设：

```powershell
cmake --preset x64-debug
cmake --build out/build/x64-debug --parallel 4

cmake --preset x64-release
cmake --build out/build/x64-release --parallel 4
```

也可显式配置独立目录：

```powershell
cmake -S . -B build -G Ninja `
  -DCMAKE_BUILD_TYPE=Debug `
  -DTERRA_BUILD_TESTS=ON `
  -DTERRA_BUILD_SAMPLES=OFF
cmake --build build --parallel 4
```

构建单个目标时使用 CMake 中实际定义的名称，例如：

```powershell
cmake --build out/build/x64-debug --target terra --parallel 4
cmake --build out/build/x64-debug --target terra_cpp_header_check --parallel 4
cmake --build out/build/x64-debug --target test_b7bp_raman_interfaces --parallel 4
```

启用 `TERRA_BUILD_TESTS` 时，所有独立测试可执行文件都会加入默认构建；它们需要的设备、网口和风险请按下节确认后再运行。

### 5.4 安装与 SDK 发布包

常规安装：

```powershell
cmake --install out/build/x64-release --prefix install
```

安装规则包括公开头文件、`terra` 库、CMake package 配置、`doc/` 文档、示例源文件、版本信息和第三方许可证。启用额外静态库目标时，也会安装 `terra_static`。Windows 静态库客户端还需链接发布包提供的 `spdlog.lib`、`libusb-1.0.lib` 和 `ws2_32`；动态库用户运行时需部署 `terra.dll`。

生成正式 ZIP 包：

```powershell
cmake --build out/build/x64-release --target package_sdk
```

该目标会单独配置 Release 构建、同时构建 DLL 和静态库，并生成 `dist/TerraSDK-1.0.1-win-x64.zip`。发布脚本会重建 `${CMAKE_BINARY_DIR}/package-sdk-release`；不要把需要保留的数据放在这个专用构建目录内。版本号来自项目配置，升级版本时应同步核对 `include/terra/terra_version.h` 和发布包命名。

## 6. 测试和验证策略

测试应区分“能编译”与“在对应真机和固件上已验证”。大多数按型号命名的程序是硬件测试，不应在没有目标设备时把构建成功描述为硬件通过。

| 类型 | 当前目标/文件 | 用途与注意事项 |
| --- | --- | --- |
| C++ 公共头编译检查 | `terra_cpp_header_check`、`tests/test_cpp_api_compile.cpp` | 只验证公开 C++ 包装头可编译 |
| 生命周期/设备冒烟 | `terra_tests`、`tests/test_scan_devices.cpp` | 当前自定义入口执行生命周期/USB 发现路径；需要连接设备，源码中其他用例暂未在 `main` 启用 |
| B7BP 拉曼 | `test_b7bp_detect_rate`、`test_b7bp_raman_interfaces`、`test_b7bp_raman_acquisition` | 真机接口、采集性能和两档功率采集；acquisition 会发射 400 mW 和 10 mW 激光，运行前必须确认激光安全 |
| QCAM 网络光谱仪 | `test_qcam_detect_rate`、`test_detect_rate_net`、`test_qcam_spectrometer_interfaces`、`test_qcam_spectrum_streaming` | 需要配置目标设备 IP、本机 IP 和网口环境 |
| GODP/GODZ/RAPI/TRES/QMHS | 对应目录内的 `test_*` 目标 | 真机接口、流采集和帧率测试，按型号连接设备 |
| 串口激光器 | `test_serial_laser_interfaces` | 串口接口检查；该测试按当前设计不主动开启激光发射 |
| 普通 GoogleTest | `tests/test_transport.cpp`、`tests/test_c_api.cpp` 等 | 文件存在不代表当前已加入 `terra_tests`；以 `tests/CMakeLists.txt` 中 `TEST_SOURCES` 为准 |

执行头文件检查：

```powershell
cmake --build out/build/x64-debug --target terra_cpp_header_check --parallel 4
```

运行 USB 生命周期/扫描冒烟程序：

```powershell
out\build\x64-debug\tests\terra_tests.exe
```

硬件程序可先单独构建，再确认测试源代码中的端口、IP、功率、积分时间及校准写入后直接运行对应 exe。测试如修改持久化校准，必须先读出并能恢复原值；对激光的测试应先确认功率上限、光路隔离、护目镜和现场安全措施。

发布前至少应执行：

1. Debug 与 Release 全量构建；
2. C ABI 声明/实现、导出符号及 C++ 公共头编译检查；
3. 按计划支持的产品型号和固件版本运行硬件矩阵，并记录设备 SN、固件、结果和未覆盖项；
4. 生成 ZIP 后检查内容、头文件可见性、DLL/静态库、依赖和许可证；
5. 让实际语言绑定对候选 Release 库运行 smoke test，确认加载的是候选包中的 DLL，而非开发目录里的旧副本。

## 7. 修改和新增功能的同步清单

### 7.1 新增或修改设备命令

- [ ] 在对应 `src/drivers/cmd/cmd_*.h` 确认协议命令、请求长度和响应格式；
- [ ] 在对应设备接口头声明能力，写清设备支持范围和参数单位；
- [ ] 在所有要求支持的型号驱动中实现命令及响应校验；不支持的型号明确返回 `TERRA_ERR_NOT_SUPPORTED`；
- [ ] 在 C API facade 中按设备接口分派，校验句柄、指针和容量；
- [ ] 为参数边界、错误响应、不同固件分支和设备读回添加适当验证；
- [ ] 更新 `SDK_API.md` 和本开发文档相关规则；
- [ ] 若影响绑定可见 API，通知绑定维护者并更新映射测试。

### 7.2 新增公开 C API

- [ ] 在 `terra.h` 添加 Doxygen 注释和声明；必要时更新 `terra_types.h`、`terra_status.h`；
- [ ] 在 `terra_c_api.cpp` 实现 ABI 适配，内部异常不得越过 C 边界；
- [ ] 若属通用概念，优先一个按设备类型分派的统一入口；
- [ ] 更新 `terra.hpp`（若 C++ 包装层适用）及编译检查；
- [ ] 更新 API 文档、用法示例和迁移说明；
- [ ] 评估 ABI 兼容性，新增 API 只增符号；不重排既有结构体字段或更改既有枚举数值。

### 7.3 格式与兼容性

- 新增或修改的 C++ 代码保持 C++17；
- 成员和方法添加中文注释，接口注释采用 Doxygen；
- 大括号单独换行；`if`/`for` 必须使用大括号；单行不超过 150 字符；
- 硬件型号差异优先放入型号配置或明确的能力判断，不在通用 API 中散落型号硬编码；
- 错误码原样传播，不用默认值掩盖设备通信或解析失败；
- 不对用户已有工作区文件执行清理或覆盖。

## 8. 版本和 ABI 管理

当前工程和发布脚本均指向 `1.0.1`。按语义化版本管理：

| 变更 | 通常的版本级别 |
| --- | --- |
| 不改变接口行为或 ABI 的修复 | PATCH |
| 新增向后兼容能力 | MINOR |
| 删除/重命名接口，改变参数、返回值或结构体布局 | MAJOR |

发布首个稳定版本时，应将以下内容视为 ABI 审查对象：导出函数名和调用约定、公开结构体大小/布局、枚举现有数值、状态码值、字符串及数组内存约定。发布后已分发的 ABI 不得仅通过“内部实现”名义静默改变。

## 9. 发布前需要持续确认的限制

1. 当前仓库的正式打包目标只生成 Windows x64 Release 包；其他平台未由本打包脚本验证。
2. 多数型号测试是硬件测试；未连接相应设备或未覆盖固件时，不能据此声称该型号兼容。
3. `terra_tests` 目前不是覆盖全部 C API 的单元测试集合；添加测试源文件时须同时更新 `tests/CMakeLists.txt`。
4. 若测试设备的某些状态读取命令返回超时，应记录具体型号/固件和协议证据，不要把所有超时统称为功能不支持。
5. 历史字符串读取接口缺少缓冲区容量参数，调用者必须遵守本文件第 3.1 节所述最小容量；后续 API 设计应避免沿用此形式。
6. C# 等外部绑定可能随包携带自身的 native DLL 副本；验证时必须确认加载路径和二进制版本与候选 SDK 一致。

## 10. 开发记录模板

公开接口或设备能力发生变化时，可在 `SDK_API.md` 中更新面向用户的说明，并在变更记录中记录：

```markdown
### YYYY-MM-DD / 版本号

- 变更类型：新增 / 修改 / 删除 / 修复
- C API 与 C++ 包装：
- 支持型号和固件范围：
- ABI 兼容性：
- 验证目标、设备和结果：
- 未验证范围或风险：
```
