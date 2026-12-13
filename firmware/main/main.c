#include "car_system.h"
#include "battery_monitor.h"

void app_main(void)
{
    /*
     * app_main is the earliest application-controlled point. Keep every
     * actuator disabled immediately, then let the battery rail settle before
     * NVS, Wi-Fi, encoder, motor-control, lidar or IMU initialization.
     */
    hold_startup_outputs_safe();
    printf("STAGE5I5_RESET_REASON value=%d\n", (int)esp_reset_reason());
    printf("STAGE5I5_POWER_STABILIZING delay_ms=%d lidar_power=0 motor_outputs=0\n",
           POWER_STABILIZATION_DELAY_MS);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(POWER_STABILIZATION_DELAY_MS));
    printf("STAGE5I5_POWER_STABLE delay_ms=%d begin_system_initialization=1\n",
           POWER_STABILIZATION_DELAY_MS);
    fflush(stdout);
    start_static_chassis_monitor();
    initialize_nvs();
    xTaskCreatePinnedToCore(chassis_monitor_task, "chassis_monitor", 3072, NULL, 3, NULL, 1);
    start_ap();
#ifdef STAGE5M_PULSE_TEST
    ESP_ERROR_CHECK(stage5m_motor_test_start());
#endif
#ifdef STAGE5M_CLOSED_LOOP_TEST
    ESP_ERROR_CHECK(stage5m_closed_loop_start());
#endif
    start_lidar_rx();
    xTaskCreatePinnedToCore(imu_supervisor_task, "bmi270_supervisor", 8192, NULL, 5, NULL, 1);
    esp_err_t battery_result = battery_monitor_start();
    if (battery_result != ESP_OK) {
        printf("STAGE5I5_BATTERY_ADC_FAILED result=%s\n", esp_err_to_name(battery_result));
    }
    lidar_stream_run();
}
