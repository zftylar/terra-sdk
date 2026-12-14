/** B7BP接口测试复用RAPI光谱仪测试，并额外覆盖IRaman接口。 */
#define TERRA_INTERFACE_TEST_DRIVER_HEADER "drivers/raman/B7BPRaman.h"
#define TERRA_INTERFACE_TEST_DRIVER_TYPE terra::driver::B7BPRaman
#define TERRA_INTERFACE_TEST_MODEL_NAME "B7BP"
#define TERRA_INTERFACE_TEST_RAMAN

#include "../RAPI/test_rapi_spectrometer_interfaces.cpp"
