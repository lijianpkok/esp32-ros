idf_component_register(SRCS "battery_monitor.c" INCLUDE_DIRS "include"
  REQUIRES board esp_adc esp_timer esp_system freertos)
