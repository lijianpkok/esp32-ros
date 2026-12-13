#pragma once
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#include <unistd.h>
#include <fcntl.h>

#include "board_config.h"
#include "ap_network.h"
#include "bmi270.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "imu_protocol.h"
#ifdef STAGE5M_CLOSED_LOOP_TEST
#include "quadrature.h"
#endif
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

#ifdef STAGE5M_PULSE_TEST
#include "motor_test.h"
#endif
#ifdef STAGE5M_CLOSED_LOOP_TEST
#include "closed_loop.h"
#endif


void hold_startup_outputs_safe(void);
void start_static_chassis_monitor(void);
void chassis_monitor_task(void *argument);
void initialize_nvs(void);
void start_ap(void);
void start_lidar_rx(void);
void imu_supervisor_task(void *argument);
void lidar_stream_run(void);
int stream_open_server(uint16_t port);
bool send_all(int client, const uint8_t *data, size_t length);
