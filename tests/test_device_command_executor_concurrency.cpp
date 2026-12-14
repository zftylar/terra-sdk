/** @file test_device_command_executor_concurrency.cpp
 * @brief 验证命令队列并发关闭时，运行中及等待中的调用均能结束。
 */
#include "drivers/execution/DeviceCommandExecutor.h"

#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <thread>

/** 验证队列满时普通命令被拒绝，采集和停止仍可入队。 */
bool testQueueLimit()
{
    terra::driver::DeviceCommandExecutor executor(2);
    if (executor.start() != TERRA_OK)
    {
        return false;
    }
    std::promise<void> started;
    std::promise<void> release;
    const std::shared_future<void> signal = release.get_future().share();
    std::future<terra_status_t> running = std::async(std::launch::async, [&]()
    {
        return executor.execute([&]()
        {
            started.set_value();
            signal.wait();
            return TERRA_OK;
        });
    });
    started.get_future().wait();
    std::atomic<int> ordinaryRuns(0);
    std::atomic<int> acquisitionRuns(0);
    const terra_status_t first = executor.post([&]() { ++ordinaryRuns; return TERRA_OK; });
    const terra_status_t second = executor.post([&]() { ++ordinaryRuns; return TERRA_OK; });
    const terra_status_t overflow = executor.post([]() { return TERRA_OK; });
    std::future<terra_status_t> synchronousOverflow = std::async(std::launch::async, [&]()
    {
        return executor.execute([]() { return TERRA_OK; });
    });
    const bool rejectedImmediately = synchronousOverflow.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
    const terra_status_t acquisition = executor.postAcquisition([&]() { ++acquisitionRuns; return TERRA_OK; });
    const terra_status_t duplicate = executor.postAcquisition([]() { return TERRA_OK; });
    std::future<terra_status_t> stopped = std::async(std::launch::async, [&]()
    {
        return executor.executeStop([]() { return TERRA_OK; });
    });
    release.set_value();
    const terra_status_t runningStatus = running.get();
    const terra_status_t stopStatus = stopped.get();
    const terra_status_t synchronousStatus = synchronousOverflow.get();
    executor.shutdown();
    return first == TERRA_OK && second == TERRA_OK && overflow == TERRA_ERR_BUSY && acquisition == TERRA_OK
        && duplicate == TERRA_ERR_BUSY && rejectedImmediately && synchronousStatus == TERRA_ERR_BUSY
        && runningStatus == TERRA_OK && stopStatus == TERRA_OK
        && ordinaryRuns == 2 && acquisitionRuns == 1;
}

/** 验证队列饱和时关闭可取消排队命令并执行最终清理。 */
bool testFinalizerWithFullQueue()
{
    terra::driver::DeviceCommandExecutor executor(1);
    if (executor.start() != TERRA_OK)
    {
        return false;
    }
    std::promise<void> started;
    std::promise<void> release;
    const std::shared_future<void> signal = release.get_future().share();
    std::future<terra_status_t> running = std::async(std::launch::async, [&]()
    {
        return executor.execute([&]() { started.set_value(); signal.wait(); return TERRA_OK; });
    });
    started.get_future().wait();
    std::atomic<bool> queuedRan(false);
    std::atomic<bool> finalized(false);
    const terra_status_t queued = executor.post([&]() { queuedRan = true; return TERRA_OK; });
    std::future<terra_status_t> closing = std::async(std::launch::async, [&]()
    {
        return executor.shutdownWithFinalizer([&]() { finalized = true; return TERRA_OK; });
    });
    const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    terra_status_t rejected = TERRA_ERR_BUSY;
    while (rejected != TERRA_ERR_DEVICE_CLOSED && std::chrono::steady_clock::now() < deadline)
    {
        rejected = executor.post([]() { return TERRA_OK; });
        std::this_thread::yield();
    }
    release.set_value();
    return running.get() == TERRA_OK && closing.get() == TERRA_OK && queued == TERRA_OK
        && rejected == TERRA_ERR_DEVICE_CLOSED && !queuedRan && finalized;
}

/** 验证并发停止请求共享同一个已执行的控制任务。 */
bool testStopCoalescing()
{
    terra::driver::DeviceCommandExecutor executor(1);
    if (executor.start() != TERRA_OK)
    {
        return false;
    }
    std::promise<void> started;
    std::promise<void> release;
    const std::shared_future<void> signal = release.get_future().share();
    std::atomic<int> calls(0);
    std::future<terra_status_t> first = std::async(std::launch::async, [&]()
    {
        return executor.executeStop([&]() { ++calls; started.set_value(); signal.wait(); return TERRA_OK; });
    });
    started.get_future().wait();
    std::future<terra_status_t> second = std::async(std::launch::async, [&]()
    {
        return executor.executeStop([&]() { ++calls; return TERRA_OK; });
    });
    const bool secondWaited = second.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout;
    release.set_value();
    const terra_status_t firstStatus = first.get();
    const terra_status_t secondStatus = second.get();
    executor.shutdown();
    return secondWaited && firstStatus == TERRA_OK && secondStatus == TERRA_OK && calls == 1;
}

int main()
{
    terra::driver::DeviceCommandExecutor executor;
    if (executor.start() != TERRA_OK)
    {
        return 1;
    }
    std::promise<void> started;
    std::promise<void> release;
    const std::shared_future<void> releaseSignal = release.get_future().share();
    std::future<terra_status_t> running = std::async(std::launch::async, [&]() {
        return executor.execute([&]() {
            started.set_value();
            releaseSignal.wait();
            return TERRA_OK;
        });
    });
    started.get_future().wait();

    std::atomic<bool> queuedRan(false);
    std::promise<void> submitting;
    std::future<terra_status_t> pending = std::async(std::launch::async, [&]() {
        submitting.set_value();
        return executor.execute([&]() {
            queuedRan = true;
            return TERRA_OK;
        });
    });
    submitting.get_future().wait();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::thread closeA([&]() { executor.shutdown(); });
    std::thread closeB([&]() { executor.shutdown(); });
    const bool pendingFinished = pending.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
    release.set_value();
    closeA.join();
    closeB.join();
    const terra_status_t pendingStatus = pending.get();
    const terra_status_t runningStatus = running.get();
    if (!pendingFinished || pendingStatus != TERRA_ERR_DEVICE_CLOSED || runningStatus != TERRA_OK || queuedRan)
    {
        std::cerr << "并发关闭或任务取消结果异常\n";
        return 1;
    }
    std::cout << "并发关闭和队列任务取消验证通过\n";
    if (!testQueueLimit() || !testFinalizerWithFullQueue() || !testStopCoalescing())
    {
        std::cerr << "队列容量或饱和关闭验证失败\n";
        return 1;
    }
    std::cout << "队列容量、采集控制和饱和关闭验证通过\n";
    return 0;
}
