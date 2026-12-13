#pragma once
#include "esp_err.h"
#include "battery_voltage.h"

/* ADC operations run only in the background task; readers copy cached data. */
esp_err_t battery_monitor_start(void);
int battery_monitor_format(char *buffer, size_t capacity);
