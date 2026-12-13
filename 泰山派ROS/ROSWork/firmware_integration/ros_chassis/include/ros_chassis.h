#pragma once

#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

void ros_chassis_prepare(void);
esp_err_t ros_chassis_attach_imu(i2c_master_bus_handle_t bus);
esp_err_t ros_chassis_start(void);

#ifdef __cplusplus
}
#endif
