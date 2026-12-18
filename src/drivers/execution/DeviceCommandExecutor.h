#pragma once

#include "../../../include/terra/terra_status.h"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <mutex>
#include <thread>
#include <limits>

namespace terra
{
namespace driver
{
/** 每个设备独占的命令执行线程，确保同一设备的硬件操作严格串行。 */
class DeviceCommandExecutor
{
  public:
    explicit DeviceCommandExecutor(size_t queueLimit = (std::numeric_limits<size_t>::max)())
        : queueLimit_(queueLimit), accepting_(false), stopping_(false)
    {
    }

    ~DeviceCommandExecutor()
    {
        shutdown();
    }

    /** 启动设备工作线程。 */
    terra_status_t start()
    {
        // 与关闭过程互斥，避免工作线程正在 join 时被误判为已启动。
        std::lock_guard<std::mutex> shutdownLock(shutdownMutex_);
        std::unique_lock<std::mutex> lock(mutex_);
        if (worker_.joinable())
        {
            return TERRA_OK;
        }
        accepting_ = true;
        stopping_ = false;
        workerStarted_ = false;
        workerId_ = std::thread::id();
        worker_ = std::thread(&DeviceCommandExecutor::workerLoop, this);
        startedCondition_.wait(lock, [this]() { return workerStarted_; });
        return TERRA_OK;
    }

    /** 在设备线程同步执行一个硬件命令。 */
    terra_status_t execute(const std::function<terra_status_t()> &command)
    {
        if (isWorkerThread())
        {
            return command();
        }

        std::shared_ptr<std::promise<terra_status_t>> result(new std::promise<terra_status_t>());
        std::future<terra_status_t> future = result->get_future();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!accepting_ || stopping_)
            {
                return TERRA_ERR_DEVICE_CLOSED;
            }
            if (ordinaryCount_ >= queueLimit_)
            {
                return TERRA_ERR_BUSY;
            }
            commands_.push_back(Command{command, result, Ordinary});
            ++ordinaryCount_;
        }
        condition_.notify_one();
        return future.get();
    }

    /** 在设备线程异步追加一个硬件命令。 */
    terra_status_t post(const std::function<terra_status_t()> &command)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!accepting_ || stopping_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (ordinaryCount_ >= queueLimit_)
        {
            return TERRA_ERR_BUSY;
        }
        commands_.push_back(Command{command, std::shared_ptr<std::promise<terra_status_t>>(), Ordinary});
        ++ordinaryCount_;
        condition_.notify_one();
        return TERRA_OK;
    }

    /** 投递唯一的连续采集任务，不占用普通命令容量。 */
    terra_status_t postAcquisition(const std::function<terra_status_t()> &command)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!accepting_ || stopping_)
        {
            return TERRA_ERR_DEVICE_CLOSED;
        }
        if (acquisitionPending_)
        {
            return TERRA_ERR_BUSY;
        }
        commands_.push_back(Command{command, std::shared_ptr<std::promise<terra_status_t>>(), Acquisition});
        acquisitionPending_ = true;
        condition_.notify_one();
        return TERRA_OK;
    }

    /** 提交可合并的停止控制命令，不占用普通命令容量。 */
    terra_status_t executeStop(const std::function<terra_status_t()> &command)
    {
        if (isWorkerThread())
        {
            return command();
        }
        std::shared_future<terra_status_t> future;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!accepting_ || stopping_)
            {
                return TERRA_ERR_DEVICE_CLOSED;
            }
            if (!stopPending_)
            {
                std::shared_ptr<std::promise<terra_status_t>> result(new std::promise<terra_status_t>());
                stopFuture_ = result->get_future().share();
                commands_.push_back(Command{command, result, Stop});
                stopPending_ = true;
                condition_.notify_one();
            }
            future = stopFuture_;
        }
        return future.get();
    }

    /** 拒绝新任务、取消等待中的任务，并在工作线程执行最终关闭操作。 */
    terra_status_t shutdownWithFinalizer(const std::function<terra_status_t()> &finalizer)
    {
        if (isWorkerThread())
        {
            return TERRA_ERR_BUSY;
        }
        std::lock_guard<std::mutex> shutdownLock(shutdownMutex_);
        std::deque<Command> pending;
        std::shared_ptr<std::promise<terra_status_t>> result(new std::promise<terra_status_t>());
        std::future<terra_status_t> future = result->get_future();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!worker_.joinable())
            {
                return TERRA_ERR_DEVICE_CLOSED;
            }
            accepting_ = false;
            stopping_ = true;
            pending.swap(commands_);
            ordinaryCount_ = 0;
            acquisitionPending_ = false;
            stopPending_ = false;
            commands_.push_back(Command{finalizer, result, Finalizer});
        }
        for (std::deque<Command>::iterator it = pending.begin(); it != pending.end(); ++it)
        {
            if (it->result)
            {
                it->result->set_value(TERRA_ERR_DEVICE_CLOSED);
            }
        }
        condition_.notify_one();
        const terra_status_t status = future.get();
        worker_.join();
        return status;
    }

    /**
     * @brief
     * 仅由设备线程设置下一次定时任务，避免在独立线程访问硬件。
     * @param deadline 任务到期的单调时钟时间。
     * @param task 单次任务，传空函数取消。
     */
    void schedule(const std::chrono::steady_clock::time_point &deadline, const std::function<terra_status_t()> &task)
    {
        deadline_ = deadline;
        timedTask_ = task;
    }

    /** 判断调用方是否为本设备工作线程。 */
    bool isWorkerThread() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return workerStarted_ && workerId_ == std::this_thread::get_id();
    }

    /** 停止接收任务并等待设备工作线程退出。 */
    void shutdown()
    {
        if (isWorkerThread())
        {
            return;
        }

        // 保证并发关闭时仅有一个线程等待并回收工作线程。
        std::lock_guard<std::mutex> shutdownLock(shutdownMutex_);

        std::deque<Command> pending;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!worker_.joinable())
            {
                return;
            }
            accepting_ = false;
            stopping_ = true;
            pending.swap(commands_);
            ordinaryCount_ = 0;
            acquisitionPending_ = false;
            stopPending_ = false;
        }
        for (std::deque<Command>::iterator it = pending.begin(); it != pending.end(); ++it)
        {
            if (it->result)
            {
                it->result->set_value(TERRA_ERR_DEVICE_CLOSED);
            }
        }
        condition_.notify_one();
        worker_.join();
    }

  private:
    enum CommandKind { Ordinary, Acquisition, Stop, Finalizer, Timer }; // 区分普通任务和有界控制任务。
    struct Command
    {
        std::function<terra_status_t()> execute;                    // 设备线程执行的硬件命令。
        std::shared_ptr<std::promise<terra_status_t>> result;       // 同步调用方等待的执行结果。
        CommandKind kind;                                          // 任务容量类别。
    };

    /** 循环取出并执行设备命令。 */
    void workerLoop()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            workerId_ = std::this_thread::get_id();
            workerStarted_ = true;
        }
        startedCondition_.notify_all();

        for (;;)
        {
            Command command;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                while (!stopping_ && commands_.empty())
                {
                    if (!timedTask_)
                    {
                        condition_.wait(lock);
                    }
                    else if (condition_.wait_until(lock, deadline_) == std::cv_status::timeout)
                    {
                        break;
                    }
                }
                if (stopping_ && commands_.empty())
                {
                    break;
                }
                if (!stopping_ && !stopPending_ && timedTask_ && std::chrono::steady_clock::now() >= deadline_)
                {
                    command = Command{timedTask_, nullptr, Timer};
                    timedTask_ = nullptr;
                }
                else
                {
                    command = commands_.front();
                    commands_.pop_front();
                }
                if (command.kind == Ordinary)
                {
                    --ordinaryCount_;
                }
                else if (command.kind == Acquisition)
                {
                    acquisitionPending_ = false;
                }
            }

            terra_status_t status = TERRA_ERR_DEVICE_IO;
            try
            {
                status = command.execute();
            }
            catch (...)
            {
                status = TERRA_ERR_DEVICE_IO;
            }
            if (command.kind == Stop)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stopPending_ = false;
            }
            if (command.result)
            {
                command.result->set_value(status);
            }
        }
    }

    std::chrono::steady_clock::time_point deadline_; // 仅设备线程访问的定时任务到期时间。
    std::function<terra_status_t()> timedTask_; // 设备线程在两次完整事务之间执行的单次任务。
    mutable std::mutex mutex_;                                     // 保护线程状态和命令队列。
    std::mutex shutdownMutex_;                                    // 串行化工作线程的关闭与 join。
    std::condition_variable condition_;                            // 通知工作线程有待执行命令。
    std::condition_variable startedCondition_;                     // 通知启动方工作线程已就绪。
    std::deque<Command> commands_;                                 // 按提交顺序执行的单设备硬件命令。
    size_t queueLimit_;                                            // 普通待执行命令的容量上限。
    size_t ordinaryCount_ = 0;                                     // 当前排队的普通命令数量。
    bool acquisitionPending_ = false;                              // 连续采集任务是否已排队。
    bool stopPending_ = false;                                     // 是否存在可合并的停止任务。
    std::shared_future<terra_status_t> stopFuture_;                 // 所有并发停止调用共享的执行结果。
    std::thread worker_;                                           // 独占本设备硬件访问的工作线程。
    std::thread::id workerId_;                                     // 当前设备工作线程标识。
    bool workerStarted_ = false;                                   // 工作线程是否已完成启动。
    bool accepting_;                                               // 是否接受新的设备命令。
    bool stopping_;                                                // 是否请求工作线程退出。
};

} // namespace driver
} // namespace terra
