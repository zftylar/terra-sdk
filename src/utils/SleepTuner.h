#pragma once

#if defined(_WIN32)
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <mmsystem.h>

#if defined(_MSC_VER) || defined(__clang__)
#include <immintrin.h>
#endif

#pragma comment(lib, "winmm.lib")

namespace terra
{
namespace utils
{
/**
 * Windows 高精度毫秒休眠工具。
 * 仅供实现文件内部使用，避免将 .cpp 文件作为头文件重复包含。
 */
class SleepTuner
{
  public:
    /** 初始化等待定时器并提升系统定时器精度。 */
    SleepTuner() : timer_(nullptr), qpcFrequency_{0}
    {
        timeBeginPeriod(1);
        timer_ = CreateWaitableTimerExW(nullptr, nullptr, 0, TIMER_ALL_ACCESS);

        LARGE_INTEGER frequency;
        QueryPerformanceFrequency(&frequency);
        qpcFrequency_ = frequency;
    }

    /** 释放等待定时器并恢复系统定时器精度。 */
    ~SleepTuner()
    {
        if (timer_)
        {
            CloseHandle(timer_);
            timer_ = nullptr;
        }
        timeEndPeriod(1);
    }

    /** 以毫秒为单位休眠，并在末尾通过自旋降低提前返回概率。 */
    void sleepMs(int milliseconds)
    {
        if (milliseconds <= 0)
        {
            return;
        }

        if (!timer_ || qpcFrequency_.QuadPart <= 0)
        {
            ::Sleep(milliseconds);
            return;
        }

        const double targetSeconds = milliseconds * 0.001;
        const double spinThresholdSeconds = 0.0005;
        const double prewaitSeconds =
            (targetSeconds > spinThresholdSeconds) ? (targetSeconds - spinThresholdSeconds) : 0.0;

        LARGE_INTEGER startCounter;
        QueryPerformanceCounter(&startCounter);

        const long long dueTime100ns = static_cast<long long>(-(prewaitSeconds * 10000000.0));
        LARGE_INTEGER dueTime;
        dueTime.QuadPart = dueTime100ns;

        SetWaitableTimer(timer_, &dueTime, 0, nullptr, nullptr, FALSE);
        WaitForSingleObject(timer_, INFINITE);

        for (;;)
        {
            LARGE_INTEGER currentCounter;
            QueryPerformanceCounter(&currentCounter);

            const double elapsedSeconds =
                static_cast<double>(currentCounter.QuadPart - startCounter.QuadPart) / static_cast<double>(qpcFrequency_.QuadPart);
            if (elapsedSeconds >= targetSeconds)
            {
                break;
            }

#if defined(_MSC_VER) || defined(__clang__)
            _mm_pause();
#endif
        }
    }

  private:
    /** Windows 可等待定时器句柄。 */
    HANDLE timer_;

    /** 性能计数器频率，用于计算已休眠时长。 */
    LARGE_INTEGER qpcFrequency_;
};

} // namespace utils
} // namespace terra

#endif // defined(_WIN32)
