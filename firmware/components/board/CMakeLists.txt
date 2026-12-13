idf_component_register(INCLUDE_DIRS "include" "../../boards/esp32s3_my_car_v1"
  "../control/include" "../protocol/include" "../transport/include" "../diagnostics/include"
  REQUIRES bmi270_vendor esp_wifi esp_event esp_netif esp_timer lwip driver nvs_flash)
target_compile_definitions(${COMPONENT_LIB} INTERFACE STAGE5M_CLOSED_LOOP_TEST=1 STAGE5M_LOW_SPEED_TEST=1
  STAGE5M_LIDAR_EN40=1 STAGE5M_MOTION_ENABLED=1 STAGE5M_DIAGNOSTIC_TELEMETRY=1 STAGE5M_TRACKING_CONTROL=1)
