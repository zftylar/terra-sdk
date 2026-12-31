#pragma once
#include <cstdint>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef enum terra_status_e
    {
        TERRA_OK = 0,
        // 设置命令已进入设备队列，将在下一采集边界应用。
        TERRA_STATUS_PENDING = 1,

        // 通用错误
        TERRA_ERR_INVALID_HANDLE = -1,
        TERRA_ERR_INVALID_PARAM = -2,
        TERRA_ERR_NOT_SUPPORTED = -3,
        TERRA_ERR_TIMEOUT = -4,
        TERRA_ERR_BUSY = -5,
        TERRA_ERR_NOT_INITIALIZED = -6,
        TERRA_ERR_INVALID_RESPONSE = -7,
        // 设备错误
        TERRA_ERR_DEVICE_NOT_FOUND = -100,
        TERRA_ERR_DEVICE_OPEN_FAIL = -101,
        TERRA_ERR_DEVICE_CLOSED = -102,
        TERRA_ERR_DEVICE_IO = -103,

        // 采谱错误
        TERRA_ERR_STREAM_ACTIVE = -302,

        // 光谱软件处理配置错误。
        TERRA_ERR_BACKGROUND_REQUIRED = -401,
        TERRA_ERR_BACKGROUND_MISMATCH = -402,
        TERRA_ERR_PROCESSING_DEPENDENCY = -403,
        TERRA_ERR_PROCESSING_PARAMETERS = -404,

        // 内部错误
        TERRA_ERR_INTERNAL = -999,
    } terra_status_t;

#ifdef __cplusplus
} // extern "C"
#endif
