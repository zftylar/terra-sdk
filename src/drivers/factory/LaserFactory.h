#pragma once

#include "../../../include/terra/terra_status.h"
#include "../../../include/terra/terra_types.h"
#include "../interfaces/IDevice.hpp"

#include <memory>

namespace terra::driver
{
/** 独立激光器驱动工厂。 */
class LaserFactory
{
  public:
    /**
     * @brief 创建串口激光器驱动。
     *
     * @param parameters [in] 串口连接参数。
     * @param driver [out] 创建成功后的激光器驱动。
     * @return TERRA_OK 表示成功。
     */
    static terra_status_t createSerialLaser(const terra_serial_laser_param_t &parameters,
                                            std::shared_ptr<IDevice> &driver);
};

} // namespace terra::driver
