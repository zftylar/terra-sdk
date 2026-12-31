#include "Logger.h"

#include <spdlog/async.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>

namespace
{
// 异步日志队列容量；满时阻塞日志生产者，避免丢失设备故障记录。
const size_t kAsyncQueueSize = 8192;

// 单个日志文件最大大小，达到后由 rotating_file_sink 自动轮转。
const size_t kMaxLogFileSize = 10U * 1024U * 1024U;

// 保留的历史日志文件数量，不包含当前 terra.log。
const size_t kMaxLogFiles = 5;

// 统一日志文件路径；spdlog 会自动创建不存在的父目录。
const char kLogFilePath[] = "logs/terra.log";

// 保护日志实例和日志级别，避免 shutdown 与其他线程写日志发生竞争。
std::mutex gLoggerMutex;

// 当前异步日志实例；仅能在持有 gLoggerMutex 时访问。
std::shared_ptr<spdlog::logger> gLogger;

// SDK 默认仅记录 WARN 及以上级别，用户可通过 terra_set_log_level 调整。
int gLogLevel = 2;

// 将 terra.h 对外暴露的整数级别转换为 spdlog 内部级别。
spdlog::level::level_enum toSpdlogLevel(int level)
{
    switch (level)
    {
    case 0:
        return spdlog::level::off;
    case 1:
        return spdlog::level::err;
    case 2:
        return spdlog::level::warn;
    case 3:
        return spdlog::level::info;
    case 4:
        return spdlog::level::debug;
    default:
        return spdlog::level::warn;
    }
}

// 同步记录等级确认并刷新共享文件 sink；调用方必须持有 gLoggerMutex。
void writeLevelConfirmation()
{
    if (!gLogger || gLogLevel == 0)
    {
        return;
    }
    const auto level = toSpdlogLevel(gLogLevel);
    // 独立同步入口避免 ERROR/WARN 阈值过滤等级确认，也不等待 SDK 退出才落盘。
    spdlog::logger confirmation("terra-log-config", gLogger->sinks().begin(), gLogger->sinks().end());
    confirmation.info("[Logger] Logging enabled, level={} ({})", spdlog::level::to_string_view(level), gLogLevel);
    confirmation.flush();
}

// 将普通日志事件提交到异步队列；互斥锁仅保护对象生命周期，不执行文件写入。
void writeLog(spdlog::level::level_enum level, const std::string &source, const std::string &message)
{
    std::lock_guard<std::mutex> lock(gLoggerMutex);
    if (!gLogger)
    {
        return;
    }

    gLogger->log(level, "[{}] {}", source, message);
    // 普通诊断也提交刷新任务，避免连接失败时少量日志长期停留在文件缓冲区。
    gLogger->flush();
}

} // namespace

namespace terra
{
namespace logging
{
void init()
{
    std::lock_guard<std::mutex> lock(gLoggerMutex);
    if (gLogger)
    {
        return;
    }

    try
    {
        spdlog::init_thread_pool(kAsyncQueueSize, 1);
        const auto sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(
            kLogFilePath,
            kMaxLogFileSize,
            kMaxLogFiles);
        gLogger = std::make_shared<spdlog::async_logger>(
            "terra-sdk",
            sink,
            spdlog::thread_pool(),
            spdlog::async_overflow_policy::block);
        gLogger->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] [thread %t] %v");
        gLogger->set_level(toSpdlogLevel(gLogLevel));
        gLogger->flush_on(spdlog::level::err);
        writeLevelConfirmation();
    }
    catch (const spdlog::spdlog_ex &)
    {
        // 日志初始化失败不影响设备功能，后续日志请求安全地忽略。
        gLogger.reset();
        spdlog::shutdown();
    }
}

void shutdown()
{
    std::lock_guard<std::mutex> lock(gLoggerMutex);
    if (!gLogger)
    {
        return;
    }

    gLogger->flush();
    gLogger.reset();
    spdlog::shutdown();
}

void setLevel(int level)
{
    if (level < 0 || level > 4)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(gLoggerMutex);
    gLogLevel = level;
    if (gLogger)
    {
        gLogger->set_level(toSpdlogLevel(gLogLevel));
        writeLevelConfirmation();
    }
}

void info(const std::string &source, const std::string &message)
{
    writeLog(spdlog::level::info, source, message);
}

void warn(const std::string &source, const std::string &message)
{
    writeLog(spdlog::level::warn, source, message);
}

void error(const std::string &source, const std::string &message)
{
    writeLog(spdlog::level::err, source, message);
}

void spectrumReadDebug(const std::string &source, const std::string &serialNumber, int firstFrame, int frameCount)
{
    std::lock_guard<std::mutex> lock(gLoggerMutex);
    if (!gLogger || !gLogger->should_log(spdlog::level::debug))
    {
        return;
    }
    // 在设备调用线程采集时间，避免把异步日志线程落盘时间误认为命令发送时间。
    const auto timestamp = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    gLogger->debug("[{}] Spectrum read request: command=09, serial={}, timestamp_us={}, start_frame={}, frame_count={}",
                   source, serialNumber, timestamp, firstFrame, frameCount);
    gLogger->flush();
}

void hexdump(const std::string &title, const std::vector<uint8_t> &data)
{
    std::ostringstream stream;
    stream << std::uppercase << std::hex << std::setfill('0');
    for (size_t index = 0; index < data.size(); ++index)
    {
        if (index > 0)
        {
            stream << ' ';
        }
        stream << std::setw(2) << static_cast<int>(data[index]);
    }

    writeLog(spdlog::level::debug, title, stream.str());
}

} // namespace logging
} // namespace terra
