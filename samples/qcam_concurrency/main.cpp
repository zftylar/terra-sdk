/**
 * @file main.cpp
 * @brief 并发调用同一台 QCAM 的采谱、积分时间读取及设置接口。
 */
#include <terra/terra.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace
{
// 每条线程的调用次数，避免测试持续占用设备。
const int kIterations = 5;
std::mutex outputMutex;

/** 输出一次测试结果，避免多个线程的日志交错。 */
void printResult(const char *name, int iteration, terra_status_t status, const std::string &detail)
{
    std::lock_guard<std::mutex> lock(outputMutex);
    std::cout << (status == TERRA_OK ? "[PASS] " : "[FAIL] ") << name << " #" << iteration
              << " status=" << status << " " << detail << std::endl;
}

/** 并发采集与参数操作的测试类。 */
class QcamConcurrencyTest
{
  public:
    /** 连接设备、并发测试、恢复积分时间并关闭设备。 */
    int run(const char *remoteIp, int port, const char *localIp)
    {
        terra_net_param_t parameters{};
        std::snprintf(parameters.remote_ip, sizeof(parameters.remote_ip), "%s", remoteIp);
        std::snprintf(parameters.local_ip, sizeof(parameters.local_ip), "%s", localIp);
        parameters.remote_port = port;
        terra_status_t status = terra_connect_net_device(&parameters, &handle_);
        if (status != TERRA_OK)
        {
            std::cerr << "连接失败 status=" << status << std::endl;
            terra_shutdown();
            return 1;
        }

        terra_device_info_t info{};
        status = terra_get_device_info(handle_, &info);
        if (status != TERRA_OK || info.pixel_count <= 0)
        {
            std::cerr << "读取设备信息失败 status=" << status << std::endl;
            close();
            return 1;
        }
        pixelCount_ = info.pixel_count;
        std::cout << "已连接 " << info.serial_number << "，像素数=" << pixelCount_ << std::endl;
        status = terra_get_integration_time(handle_, &originalIntegrationMs_);
        if (status != TERRA_OK || !std::isfinite(originalIntegrationMs_) || originalIntegrationMs_ <= 0.0)
        {
            std::cerr << "读取原始积分时间失败，跳过设置测试 status=" << status << std::endl;
            close();
            return 1;
        }
        std::cout << "原始积分时间=" << originalIntegrationMs_ << " ms" << std::endl;

        std::thread spectrumA(&QcamConcurrencyTest::acquire, this, "采谱线程A");
        std::thread spectrumB(&QcamConcurrencyTest::acquire, this, "采谱线程B");
        std::thread reader(&QcamConcurrencyTest::readIntegration, this);
        std::thread writer(&QcamConcurrencyTest::writeIntegration, this);
        std::thread calibrationReader(&QcamConcurrencyTest::readCalibration, this);
        spectrumA.join();
        spectrumB.join();
        reader.join();
        writer.join();
        calibrationReader.join();

        testHardwareQueueSaturation();
        status = terra_set_integration_time(handle_, originalIntegrationMs_);
        printResult("恢复积分时间", 1, status, "");
        if (status != TERRA_OK)
        {
            ++failures_;
        }
        else
        {
            double restored = 0.0;
            status = terra_get_integration_time(handle_, &restored);
            if (status == TERRA_OK && (!std::isfinite(restored) || std::fabs(restored - originalIntegrationMs_) > 0.001))
            {
                status = TERRA_ERR_INVALID_RESPONSE;
            }
            printResult("验证原积分时间", 1, status,
                        "expected=" + std::to_string(originalIntegrationMs_) + " actual=" + std::to_string(restored));
            if (status != TERRA_OK)
            {
                ++failures_;
            }
        }
        testStopSemantics();
        testHardwareSaturatedClose(parameters);
        testCloseDuringCallback();
        close();
        std::cout << "总失败数=" << failures_.load() << std::endl;
        return failures_ == 0 ? 0 : 1;
    }

  private:
    /** 队列饱和时关闭设备，再重新连接并恢复原积分时间。 */
    void testHardwareSaturatedClose(const terra_net_param_t &parameters)
    {
        terra_status_t status = terra_set_integration_time(handle_, 1000.0);
        if (status == TERRA_OK)
        {
            status = terra_start_spectrum_streaming(handle_, onSaturationSpectrum, this);
        }
        if (status != TERRA_OK)
        {
            printResult("饱和关闭准备", 1, status, "");
            ++failures_;
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        const int threadCount = 160;
        std::atomic<int> ready(0);
        std::atomic<bool> go(false);
        std::atomic<int> busy(0);
        std::atomic<int> closed(0);
        std::atomic<int> success(0);
        std::atomic<int> errors(0);
        std::vector<std::thread> readers;
        for (int index = 0; index < threadCount; ++index)
        {
            readers.emplace_back([&]()
            {
                ++ready;
                while (!go)
                {
                    std::this_thread::yield();
                }
                double value = 0.0;
                const terra_status_t readStatus = terra_get_integration_time(handle_, &value);
                if (readStatus == TERRA_ERR_BUSY)
                {
                    ++busy;
                }
                else if (readStatus == TERRA_ERR_DEVICE_CLOSED || readStatus == TERRA_ERR_INVALID_HANDLE)
                {
                    ++closed;
                }
                else if (readStatus == TERRA_OK)
                {
                    ++success;
                }
                else
                {
                    ++errors;
                }
            });
        }
        while (ready != threadCount)
        {
            std::this_thread::yield();
        }
        go = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const terra_status_t closeStatus = terra_close_device(handle_);
        for (size_t index = 0; index < readers.size(); ++index)
        {
            readers[index].join();
        }
        const bool passed = closeStatus == TERRA_OK && busy > 0 && closed > 0 && errors == 0
            && busy + closed + success == threadCount;
        printResult("实机队列饱和与关闭", 1, passed ? TERRA_OK : TERRA_ERR_INTERNAL,
                    "busy=" + std::to_string(busy.load()) + " closed=" + std::to_string(closed.load())
                    + " success=" + std::to_string(success.load()) + " errors=" + std::to_string(errors.load()));
        if (!passed)
        {
            ++failures_;
        }
        if (closeStatus == TERRA_OK)
        {
            handle_ = TERRA_INVALID_HANDLE;
            status = terra_connect_net_device(&parameters, &handle_);
            if (status == TERRA_OK)
            {
                status = terra_set_integration_time(handle_, originalIntegrationMs_);
            }
            double restored = 0.0;
            if (status == TERRA_OK)
            {
                status = terra_get_integration_time(handle_, &restored);
                if (status == TERRA_OK && std::fabs(restored - originalIntegrationMs_) > 0.001)
                {
                    status = TERRA_ERR_INVALID_RESPONSE;
                }
            }
            printResult("饱和关闭后恢复积分时间", 1, status, "actual=" + std::to_string(restored));
            if (status != TERRA_OK)
            {
                ++failures_;
            }
        }
    }

    /** 在长积分期间并发读取，验证真实设备命令队列满时仍可停止。 */
    void testHardwareQueueSaturation()
    {
        const terra_status_t integrationStatus = terra_set_integration_time(handle_, 1000.0);
        if (integrationStatus != TERRA_OK)
        {
            printResult("饱和测试设置积分时间", 1, integrationStatus, "");
            ++failures_;
            return;
        }
        const terra_status_t startStatus = terra_start_spectrum_streaming(handle_, onSaturationSpectrum, this);
        if (startStatus != TERRA_OK)
        {
            printResult("饱和测试启动连续采集", 1, startStatus, "");
            ++failures_;
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
        const int threadCount = 160;
        std::atomic<int> ready(0);
        std::atomic<bool> go(false);
        std::atomic<int> busy(0);
        std::atomic<int> success(0);
        std::atomic<int> errors(0);
        std::vector<std::thread> readers;
        for (int index = 0; index < threadCount; ++index)
        {
            readers.emplace_back([&]()
            {
                ++ready;
                while (!go)
                {
                    std::this_thread::yield();
                }
                double value = 0.0;
                const terra_status_t status = terra_get_integration_time(handle_, &value);
                if (status == TERRA_ERR_BUSY)
                {
                    ++busy;
                }
                else if (status == TERRA_OK)
                {
                    ++success;
                }
                else
                {
                    ++errors;
                }
            });
        }
        while (ready != threadCount)
        {
            std::this_thread::yield();
        }
        go = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const terra_status_t stopStatus = terra_stop_spectrum_streaming(handle_);
        for (size_t index = 0; index < readers.size(); ++index)
        {
            readers[index].join();
        }
        const bool passed = stopStatus == TERRA_OK && busy > 0 && errors == 0 && busy + success == threadCount;
        printResult("实机队列饱和与停止", 1, passed ? TERRA_OK : TERRA_ERR_INTERNAL,
                    "busy=" + std::to_string(busy.load()) + " success=" + std::to_string(success.load())
                    + " errors=" + std::to_string(errors.load()) + " stop=" + std::to_string(stopStatus));
        if (!passed)
        {
            ++failures_;
        }
    }

    /** 饱和测试不处理光谱，只用于保持采集线程运行。 */
    static void onSaturationSpectrum(terra_handle_t, const double *, int32_t, const terra_spectrum_processing_info_t *, void *)
    {
    }

    /** 阻塞一次回调，验证外部停止会等待该回调执行结束。 */
    static void onBlockingSpectrum(terra_handle_t, const double *, int32_t, const terra_spectrum_processing_info_t *, void *userData)
    {
        QcamConcurrencyTest *test = static_cast<QcamConcurrencyTest *>(userData);
        ++test->stopCallbackCount_;
        test->stopCallbackEntered_ = true;
        while (!test->stopCallbackRelease_)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    /** 在用户回调内部请求停止连续采集。 */
    static void onSelfStoppingSpectrum(terra_handle_t handle, const double *, int32_t, const terra_spectrum_processing_info_t *, void *userData)
    {
        QcamConcurrencyTest *test = static_cast<QcamConcurrencyTest *>(userData);
        ++test->stopCallbackCount_;
        test->selfStopStatus_ = terra_stop_spectrum_streaming(handle);
        test->selfStopFinished_ = true;
    }

    /** 验证外部停止、回调内停止、停止后无回调和重新启动。 */
    void testStopSemantics()
    {
        terra_status_t status = terra_start_spectrum_streaming(handle_, onBlockingSpectrum, this);
        if (status != TERRA_OK)
        {
            printResult("启动停止语义测试", 1, status, "");
            ++failures_;
            return;
        }
        const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!stopCallbackEntered_ && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (!stopCallbackEntered_)
        {
            stopCallbackRelease_ = true;
            terra_stop_spectrum_streaming(handle_);
            printResult("等待停止测试回调", 1, TERRA_ERR_TIMEOUT, "");
            ++failures_;
            return;
        }
        std::vector<double> concurrentSpectrum(static_cast<size_t>(pixelCount_));
        int spectrumLength = pixelCount_;
        const terra_status_t spectrumStatus = terra_get_spectrum(handle_, concurrentSpectrum.data(), &spectrumLength, nullptr);
        if (spectrumStatus != TERRA_ERR_STREAM_ACTIVE)
        {
            printResult("连续采集中拒绝单次采谱", 1, TERRA_ERR_INTERNAL, "actual=" + std::to_string(spectrumStatus));
            ++failures_;
        }
        else
        {
            printResult("连续采集中拒绝单次采谱", 1, TERRA_OK, "actual=" + std::to_string(spectrumStatus));
        }
        std::atomic<bool> stopFinished(false);
        terra_status_t stopStatus = TERRA_ERR_INTERNAL;
        // 故意放慢回调，让采集线程有时间填满回调队列并触发丢帧保护。
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        terra_spectrum_stream_status_t streamStatus{};
        const terra_status_t streamStatusResult = terra_get_spectrum_stream_status(handle_, &streamStatus);
        const bool statusPassed = streamStatusResult == TERRA_OK && streamStatus.running == 1
            && streamStatus.last_error == TERRA_OK && streamStatus.dropped_frames > 0;
        printResult("读取连续采集状态", 1, statusPassed ? TERRA_OK : TERRA_ERR_INTERNAL,
                    "running=" + std::to_string(streamStatus.running) + " dropped=" + std::to_string(streamStatus.dropped_frames));
        if (!statusPassed)
        {
            ++failures_;
        }
        std::thread stopper([&]()
        {
            stopStatus = terra_stop_spectrum_streaming(handle_);
            stopFinished = true;
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const bool waited = !stopFinished;
        const terra_status_t restartDuringStop = terra_start_spectrum_streaming(handle_, onBlockingSpectrum, this);
        stopCallbackRelease_ = true;
        stopper.join();
        const int countAfterStop = stopCallbackCount_;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const bool externalPassed = waited && stopStatus == TERRA_OK && restartDuringStop == TERRA_ERR_BUSY
            && stopCallbackCount_ == countAfterStop;
        printResult("外部停止等待回调", 1, externalPassed ? TERRA_OK : TERRA_ERR_INTERNAL,
                    "stop=" + std::to_string(stopStatus) + " restart=" + std::to_string(restartDuringStop)
                    + " callbacks=" + std::to_string(countAfterStop));
        if (!externalPassed)
        {
            ++failures_;
        }
        terra_spectrum_stream_status_t stoppedStreamStatus{};
        const terra_status_t stoppedStatusResult = terra_get_spectrum_stream_status(handle_, &stoppedStreamStatus);
        if (stoppedStatusResult != TERRA_OK || stoppedStreamStatus.running != 0
            || stoppedStreamStatus.dropped_frames < streamStatus.dropped_frames)
        {
            printResult("停止后保留丢帧数", 1, TERRA_ERR_INTERNAL, "");
            ++failures_;
        }
        else
        {
            printResult("停止后保留丢帧数", 1, TERRA_OK, "dropped=" + std::to_string(stoppedStreamStatus.dropped_frames));
        }

        stopCallbackCount_ = 0;
        status = terra_start_spectrum_streaming(handle_, onSelfStoppingSpectrum, this);
        if (status != TERRA_OK)
        {
            printResult("重启连续采集", 1, status, "");
            ++failures_;
            return;
        }
        const std::chrono::steady_clock::time_point selfDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!selfStopFinished_ && std::chrono::steady_clock::now() < selfDeadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        status = terra_stop_spectrum_streaming(handle_);
        const int selfCount = stopCallbackCount_;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const bool selfPassed = selfStopFinished_ && selfStopStatus_ == TERRA_OK && status == TERRA_OK
            && selfCount == 1 && stopCallbackCount_ == selfCount;
        printResult("回调内停止并重复停止", 1, selfPassed ? TERRA_OK : TERRA_ERR_INTERNAL,
                    "selfStop=" + std::to_string(selfStopStatus_.load()) + " callbacks=" + std::to_string(selfCount));
        if (!selfPassed)
        {
            ++failures_;
        }
    }

    /** 在光谱回调内验证关闭请求不会导致线程自等待。 */
    static void onCloseTestSpectrum(terra_handle_t handle, const double *, int32_t, const terra_spectrum_processing_info_t *, void *userData)
    {
        QcamConcurrencyTest *test = static_cast<QcamConcurrencyTest *>(userData);
        test->callbackCloseStatus_ = terra_close_device(handle);
        test->callbackCloseAllStatus_ = terra_close_all_devices();
        test->callbackShutdownStatus_ = terra_shutdown();
        test->callbackEntered_ = true;
        while (!test->callbackRelease_)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    /** 在回调执行期间从其他线程关闭设备，并确认关闭等待回调结束。 */
    void testCloseDuringCallback()
    {
        const terra_status_t startStatus = terra_start_spectrum_streaming(handle_, onCloseTestSpectrum, this);
        printResult("启动关闭测试采集", 1, startStatus, "");
        if (startStatus != TERRA_OK)
        {
            ++failures_;
            return;
        }
        const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!callbackEntered_ && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (!callbackEntered_)
        {
            ++failures_;
            callbackRelease_ = true;
            printResult("等待光谱回调", 1, TERRA_ERR_TIMEOUT, "");
            return;
        }
        terra_status_t closeStatus = TERRA_ERR_INTERNAL;
        std::atomic<bool> closeFinished(false);
        std::thread closer([&]()
        {
            closeStatus = terra_close_device(handle_);
            closeFinished = true;
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const bool waitedForCallback = !closeFinished;
        terra_status_t readStatus = TERRA_ERR_INTERNAL;
        std::thread reader([&]()
        {
            double integrationTime = 0.0;
            readStatus = terra_get_integration_time(handle_, &integrationTime);
        });
        callbackRelease_ = true;
        closer.join();
        reader.join();
        const bool passed = waitedForCallback && closeStatus == TERRA_OK && callbackCloseStatus_ == TERRA_ERR_BUSY
            && callbackCloseAllStatus_ == TERRA_ERR_BUSY && callbackShutdownStatus_ == TERRA_ERR_BUSY
            && (readStatus == TERRA_ERR_DEVICE_CLOSED || readStatus == TERRA_ERR_INVALID_HANDLE);
        printResult("回调期间并发关闭", 1, passed ? TERRA_OK : TERRA_ERR_INTERNAL,
                    "close=" + std::to_string(closeStatus) + " callbackClose=" + std::to_string(callbackCloseStatus_.load())
                    + " callbackCloseAll=" + std::to_string(callbackCloseAllStatus_.load())
                    + " callbackShutdown=" + std::to_string(callbackShutdownStatus_.load())
                    + " concurrentRead=" + std::to_string(readStatus));
        if (!passed)
        {
            ++failures_;
        }
        if (closeStatus == TERRA_OK)
        {
            handle_ = TERRA_INVALID_HANDLE;
        }
    }

    /** 并发读取由多条设备命令组成的波长校准系数。 */
    void readCalibration()
    {
        for (int index = 1; index <= kIterations; ++index)
        {
            double coefficients[4] = {};
            int count = 4;
            terra_status_t status = terra_calib_get_wavelength(handle_, coefficients, &count);
            if (status == TERRA_OK && count != 4)
            {
                status = TERRA_ERR_INVALID_RESPONSE;
            }
            printResult("读取波长校准系数", index, status, "count=" + std::to_string(count));
            if (status != TERRA_OK)
            {
                ++failures_;
            }
        }
    }

    /** 连续获取多帧，每个线程持有独立的输出缓冲区。 */
    void acquire(const char *name)
    {
        for (int index = 1; index <= kIterations; ++index)
        {
            std::vector<double> spectrum(static_cast<size_t>(pixelCount_));
            int length = pixelCount_;
            terra_status_t status = terra_get_spectrum(handle_, spectrum.data(), &length, nullptr);
            if (status == TERRA_OK && length != pixelCount_)
            {
                status = TERRA_ERR_INVALID_RESPONSE;
            }
            printResult(name, index, status, "pixels=" + std::to_string(length));
            if (status != TERRA_OK)
            {
                ++failures_;
            }
        }
    }

    /** 在采谱期间读取积分时间。 */
    void readIntegration()
    {
        for (int index = 1; index <= kIterations; ++index)
        {
            double value = 0.0;
            terra_status_t status = terra_get_integration_time(handle_, &value);
            if (status == TERRA_OK && (!std::isfinite(value) || value <= 0.0))
            {
                status = TERRA_ERR_INVALID_RESPONSE;
            }
            printResult("读取积分时间", index, status, "ms=" + std::to_string(value));
            if (status != TERRA_OK)
            {
                ++failures_;
            }
        }
    }

    /** 在采谱期间交替设置积分时间，并读取设备确认实际值。 */
    void writeIntegration()
    {
        for (int index = 1; index <= kIterations; ++index)
        {
            const double target = index % 2 == 0 ? 20.0 : 10.0;
            terra_status_t status = terra_set_integration_time(handle_, target);
            double actual = 0.0;
            if (status == TERRA_OK)
            {
                status = terra_get_integration_time(handle_, &actual);
                if (status == TERRA_OK && (!std::isfinite(actual) || std::fabs(actual - target) > 0.001))
                {
                    status = TERRA_ERR_INVALID_RESPONSE;
                }
            }
            printResult("设置并校验积分时间", index, status,
                        "expected=" + std::to_string(target) + " actual=" + std::to_string(actual));
            if (status != TERRA_OK)
            {
                ++failures_;
            }
        }
    }

    /** 释放设备及 SDK 全局资源。 */
    void close()
    {
        if (handle_ != TERRA_INVALID_HANDLE)
        {
            const terra_status_t status = terra_close_device(handle_);
            printResult("关闭设备", 1, status, "");
            if (status != TERRA_OK)
            {
                ++failures_;
            }
            handle_ = TERRA_INVALID_HANDLE;
        }
        const terra_status_t status = terra_shutdown();
        printResult("关闭SDK", 1, status, "");
        if (status != TERRA_OK)
        {
            ++failures_;
        }
    }

    terra_handle_t handle_ = TERRA_INVALID_HANDLE; // 当前 QCAM 设备句柄。
    int pixelCount_ = 0; // 设备像素数。
    double originalIntegrationMs_ = 0.0; // 测试前读取的积分时间。
    std::atomic<int> failures_{0}; // 各线程累计的失败次数。
    std::atomic<bool> callbackEntered_{false}; // 回调是否已进入关闭测试。
    std::atomic<bool> callbackRelease_{false}; // 是否允许测试回调退出。
    std::atomic<int> callbackCloseStatus_{TERRA_ERR_INTERNAL}; // 回调内关闭单设备的结果。
    std::atomic<int> callbackCloseAllStatus_{TERRA_ERR_INTERNAL}; // 回调内关闭所有设备的结果。
    std::atomic<int> callbackShutdownStatus_{TERRA_ERR_INTERNAL}; // 回调内退出 SDK 的结果。
    std::atomic<int> stopCallbackCount_{0}; // 停止测试收到的回调次数。
    std::atomic<bool> stopCallbackEntered_{false}; // 阻塞回调是否已进入。
    std::atomic<bool> stopCallbackRelease_{false}; // 是否允许阻塞回调退出。
    std::atomic<bool> selfStopFinished_{false}; // 回调内停止调用是否已返回。
    std::atomic<int> selfStopStatus_{TERRA_ERR_INTERNAL}; // 回调内停止的状态码。
};
} // namespace

int main(int argc, char **argv)
{
    if (argc != 4)
    {
        std::cerr << "Usage: example_qcam_concurrency <device-ip> <port> <local-ip>\n";
        return 2;
    }
    const int port = std::atoi(argv[2]);
    if (port <= 0 || port > 65535)
    {
        std::cerr << "Invalid port\n";
        return 2;
    }
    QcamConcurrencyTest test;
    return test.run(argv[1], port, argv[3]);
}
