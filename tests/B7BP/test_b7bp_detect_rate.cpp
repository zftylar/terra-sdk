/** B7BP帧率测试复用RAPI单缓存流程，并确认积分时间、触发模式和主板电源状态。 */
#define TERRA_DETECT_RATE_DRIVER_HEADER "drivers/raman/B7BPRaman.h"
#define TERRA_DETECT_RATE_DRIVER_TYPE terra::driver::B7BPRaman
#define TERRA_DETECT_RATE_ENABLE_TIMING_LOGS

#include "../RAPI/test_rapi_detect_rate.cpp"
