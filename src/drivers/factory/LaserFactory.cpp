#include "LaserFactory.h"

#include "../laser/SerialLaser.h"
#if defined(_WIN32)
#include "../../transports/serial/SerialTransportWin32.h"
#else
#include "../../transports/serial/SerialTransportPosix.h"
#endif

namespace terra::driver
{
terra_status_t LaserFactory::createSerialLaser(const terra_serial_laser_param_t &parameters, std::shared_ptr<IDevice> &driver)
{
    driver.reset();
    if (parameters.port_name[0] == '\0')
    {
        return TERRA_ERR_INVALID_PARAM;
    }

#if defined(_WIN32)
    const std::shared_ptr<transport::ISerialTransport> transport(new transport::SerialTransportWin32(parameters));
#else
    const std::shared_ptr<transport::ISerialTransport> transport(new transport::SerialTransportPosix(parameters));
#endif
    driver.reset(new SerialLaser(transport));
    return TERRA_OK;
}

} // namespace terra::driver
