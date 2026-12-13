set(chassis_sources "")
if(CONFIG_ROS_CAR_V1_INTEGRATED)
    list(APPEND chassis_sources
        "ros_chassis.c"
        "components/battery_monitor/battery_monitor.c"
        "components/bmi270_vendor/bmi2.c"
        "components/bmi270_vendor/bmi270.c"
        "components/control/closed_loop.c"
        "components/motor/encoder_board.c"
        "components/protocol/imu_protocol.c"
        "components/sensors/bmi270_sensor.c"
        "components/sensors/lidar_uart.c"
        "components/transport/tcp_stream.c"
    )
endif()

idf_component_register(
    SRCS ${chassis_sources}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS
        "boards/esp32s3_my_car_v1"
        "components/battery_monitor/include"
        "components/bmi270_vendor"
        "components/board/include"
        "components/control/include"
        "components/diagnostics/include"
        "components/protocol/include"
        "components/transport/include"
    REQUIRES esp_driver_i2c
    PRIV_REQUIRES esp_adc esp_driver_gpio esp_driver_ledc esp_driver_uart esp_timer lwip
)

if(CONFIG_ROS_CAR_V1_INTEGRATED)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
    STAGE5M_CLOSED_LOOP_TEST=1
    STAGE5M_LOW_SPEED_TEST=1
    STAGE5M_LIDAR_EN40=1
    STAGE5M_MOTION_ENABLED=1
    STAGE5M_DIAGNOSTIC_TELEMETRY=1
    STAGE5M_TRACKING_CONTROL=1
    )
endif()
