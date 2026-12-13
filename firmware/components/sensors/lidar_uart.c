#include "car_system.h"
static QueueHandle_t uart_events;
void start_lidar_rx(void)
{
    uart_config_t config = {
        .baud_rate = LIDAR_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(LIDAR_UART, LIDAR_TX_GPIO, LIDAR_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 32768, LIDAR_TX_BUFFER_SIZE, 32, &uart_events, 0));
    printf("STAGE5I5_LIDAR_READY uart=1 rx=46 tx=unassigned baud=230400 tcp=8082\n");
#ifdef STAGE5M_LIDAR_EN40
    ESP_ERROR_CHECK(gpio_set_level(LIDAR_EN_GPIO, 1));
    printf("STAGE5M_LIDAR_POWER gpio=40 level=1 active_high=1\n");
#endif
}


void lidar_stream_run(void)
{
    int server = stream_open_server(LIDAR_STREAM_PORT);
    if (server < 0) {
        printf("STAGE5I5_LIDAR_SOCKET_FAILED errno=%d\n", errno);
        return;
    }
    printf("STAGE5I5_LIDAR_STREAM_READY tcp=8082 real_uart_rx_only\n");
    int client = -1;
    uint8_t data[1024];
    unsigned long long uart_bytes = 0, network_bytes = 0;
    unsigned long overflow = 0, frame_errors = 0, send_failures = 0;
    TickType_t last_report = xTaskGetTickCount();
    while (true) {
        if (client < 0) {
            client = accept(server, NULL, NULL);
            if (client >= 0) {
                struct timeval timeout = {.tv_sec = 1};
                setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
                if (!send_all(client, (const uint8_t *)LIDAR_STREAM_HEADER,
                              sizeof(LIDAR_STREAM_HEADER) - 1)) {
                    close(client);
                    client = -1;
                } else {
                    printf("STAGE5I5_LIDAR_CLIENT_CONNECTED\n");
                }
            }
        }
        uart_event_t event;
        while (xQueueReceive(uart_events, &event, 0)) {
            if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL) {
                overflow++;
                uart_flush_input(LIDAR_UART);
            } else if (event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) {
                frame_errors++;
            }
        }
        int count = uart_read_bytes(LIDAR_UART, data, sizeof(data), pdMS_TO_TICKS(20));
        if (count > 0) {
            uart_bytes += (unsigned)count;
            if (client >= 0) {
                if (send_all(client, data, (size_t)count)) network_bytes += (unsigned)count;
                else {
                    send_failures++;
                    close(client);
                    client = -1;
                }
            }
        }
        if (client >= 0) {
            char ignored[128];
            int received = recv(client, ignored, sizeof(ignored), MSG_DONTWAIT);
            if (received == 0 || (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                close(client);
                client = -1;
            }
        }
        TickType_t now = xTaskGetTickCount();
        if ((TickType_t)(now - last_report) >= pdMS_TO_TICKS(2000)) {
            printf("STAGE5I5_LIDAR_STATS uart_bytes=%llu network_bytes=%llu overflow=%lu frame_errors=%lu send_failures=%lu\n",
                   uart_bytes, network_bytes, overflow, frame_errors, send_failures);
            last_report = now;
        }
    }
}
