#include "ros_chassis.h"

#include "battery_monitor.h"
#include "car_system.h"
#include "esp_log.h"

static const char *TAG = "ros_chassis";
static int64_t power_ready_us;
static i2c_master_dev_handle_t imu_device;

void ros_chassis_prepare(void)
{
    hold_startup_outputs_safe();
    // Preserve the encoder's non-IRAM interrupt service when the button driver joins it.
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    power_ready_us = esp_timer_get_time() + POWER_STABILIZATION_DELAY_MS * 1000LL;
}

static void ros_chassis_task(void *argument)
{
    const int64_t remaining_us = power_ready_us - esp_timer_get_time();
    if (remaining_us > 0) {
        const TickType_t delay = pdMS_TO_TICKS((remaining_us + 999) / 1000);
        vTaskDelay(delay + 1);
    }

    start_static_chassis_monitor();
    if (xTaskCreatePinnedToCore(chassis_monitor_task, "chassis_monitor", 3072, NULL, 3, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start chassis monitor");
    }

    const esp_err_t battery_result = battery_monitor_start();
    if (battery_result != ESP_OK) {
        ESP_LOGW(TAG, "Battery ADC unavailable: %s", esp_err_to_name(battery_result));
    }
    ESP_ERROR_CHECK(stage5m_closed_loop_start());

    start_lidar_rx();
    if (argument &&
        xTaskCreatePinnedToCore(imu_supervisor_task, "bmi270_supervisor", 8192, argument, 5, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "Failed to start BMI270 supervisor");
    }
    lidar_stream_run();
    vTaskDelete(NULL);
}

esp_err_t ros_chassis_attach_imu(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IMU_ADDRESS,
        .scl_speed_hz = 100000,
    };
    return i2c_master_bus_add_device(bus, &config, &imu_device);
}

esp_err_t ros_chassis_start(void)
{
    if (!power_ready_us) {
        return ESP_ERR_INVALID_STATE;
    }
    return xTaskCreatePinnedToCore(ros_chassis_task, "ros_chassis", 4096, imu_device, 1, NULL, 1) == pdPASS
        ? ESP_OK : ESP_ERR_NO_MEM;
}
