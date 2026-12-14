# 第三方组件声明

发布包包含以下第三方组件：

| 组件 | 版本/来源 | 用途 | 许可证 |
| --- | --- | --- | --- |
| spdlog | 1.14.1 | 异步滚动日志 | MIT，见 `licenses/spdlog-LICENSE.txt` |
| fmt（spdlog 内置） | 随 spdlog 提供 | 日志格式化 | MIT，见 `licenses/fmt-LICENSE.txt` |
| libusb | 1.0.30 API | USB 传输 | LGPL-2.1-or-later，静态库使用者需遵守其许可证要求 |

`libusb-1.0.lib` 仅为使用 `terra_static.lib` 的 Windows 客户端提供链接依赖；
使用 `terra.dll` 时无需在应用工程中手工链接该文件。
