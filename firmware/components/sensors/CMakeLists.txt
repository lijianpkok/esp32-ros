idf_component_register(SRCS "bmi270_sensor.c" "lidar_uart.c"
  INCLUDE_DIRS "."
  REQUIRES board protocol transport)
