#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace terra
{
namespace logging
{
/**
 * 初始化异步日志系统。
 *
 * 日志写入由独立工作线程完成，调用设备 I/O 的线程不会执行文件 I/O。
 */
void init();

/**
 * 释放异步日志系统。
 *
 * 调用方应在所有设备工作线程已停止后调用，确保已入队日志全部落盘。
 */
void shutdown();

/**
 * 设置日志级别。
 *
 * @param level 日志级别：0=关闭，1=ERROR，2=WARN，3=INFO，4=DEBUG。
 */
void setLevel(int level);

/**
 * 写入 INFO 级别日志。
 *
 * @param source 日志来源模块。
 * @param message 日志内容。
 */
void info(const std::string &source, const std::string &message);

/**
 * 写入 WARN 级别日志。
 *
 * @param source 日志来源模块。
 * @param message 日志内容。
 */
void warn(const std::string &source, const std::string &message);

/**
 * 写入 ERROR 级别日志。
 *
 * @param source 日志来源模块。
 * @param message 日志内容。
 */
void error(const std::string &source, const std::string &message);

/**
 * 写入十六进制 DEBUG 日志。
 *
 * @param title 日志标题。
 * @param data 要输出的字节数据。
 */
void hexdump(const std::string &title, const std::vector<uint8_t> &data);

} // namespace logging
} // namespace terra
