#include "car_system.h"
static struct bmi2_dev imu_device;
static uint8_t imu_address = IMU_ADDRESS;
static BMI2_INTF_RETURN_TYPE imu_read(uint8_t reg, uint8_t *data, uint32_t length, void *context)
{
    uint8_t address = *(uint8_t *)context;
    return i2c_master_write_read_device(IMU_BUS, address, &reg, 1, data, length,
                                         pdMS_TO_TICKS(100)) == ESP_OK
               ? BMI2_INTF_RET_SUCCESS : (BMI2_INTF_RETURN_TYPE)-1;
}

static BMI2_INTF_RETURN_TYPE imu_write(uint8_t reg, const uint8_t *data, uint32_t length, void *context)
{
    uint8_t buffer[128];
    uint8_t address = *(uint8_t *)context;
    if (length + 1 > sizeof(buffer)) return (BMI2_INTF_RETURN_TYPE)-1;
    buffer[0] = reg;
    memcpy(&buffer[1], data, length);
    if (i2c_master_write_to_device(IMU_BUS, address, buffer, length + 1,
                                   pdMS_TO_TICKS(200)) != ESP_OK) {
        return (BMI2_INTF_RETURN_TYPE)-1;
    }
    if (reg == BMI2_CMD_REG_ADDR && length == 1 && data[0] == BMI2_SOFT_RESET_CMD) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return BMI2_INTF_RET_SUCCESS;
}

static void imu_delay(uint32_t microseconds, void *context)
{
    (void)context;
    if (microseconds >= 1000) vTaskDelay(pdMS_TO_TICKS((microseconds + 999) / 1000));
    else esp_rom_delay_us(microseconds);
}

static int8_t configure_imu(void)
{
    struct bmi2_sens_config config[2] = {0};
    config[0].type = BMI2_ACCEL;
    config[1].type = BMI2_GYRO;
    int8_t result = bmi2_get_sensor_config(config, 2, &imu_device);
    if (result != BMI2_OK) return result;
    config[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ;
    config[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
    config[0].cfg.acc.bwp = BMI2_ACC_NORMAL_AVG4;
    config[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
    config[1].cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
    config[1].cfg.gyr.range = BMI2_GYR_RANGE_2000;
    config[1].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
    config[1].cfg.gyr.noise_perf = BMI2_POWER_OPT_MODE;
    config[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
    return bmi2_set_sensor_config(config, 2, &imu_device);
}

static bool start_imu(void)
{
    /* A failed first boot attempt leaves I2C installed; reset it before every retry. */
    i2c_driver_delete(IMU_BUS);
    i2c_config_t config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = IMU_SDA_GPIO,
        .scl_io_num = IMU_SCL_GPIO,
        .sda_pullup_en = GPIO_PULLUP_DISABLE,
        .scl_pullup_en = GPIO_PULLUP_DISABLE,
        .master.clk_speed = 100000,
        .clk_flags = 0,
    };
    if (i2c_param_config(IMU_BUS, &config) != ESP_OK ||
        i2c_driver_install(IMU_BUS, config.mode, 0, 0, 0) != ESP_OK) return false;
    memset(&imu_device, 0, sizeof(imu_device));
    imu_device.intf = BMI2_I2C_INTF;
    imu_device.intf_ptr = &imu_address;
    imu_device.read = imu_read;
    imu_device.write = imu_write;
    imu_device.delay_us = imu_delay;
    imu_device.read_write_len = 32;
    int8_t result = bmi270_init(&imu_device);
    uint8_t internal_status = 0;
    bmi2_get_regs(BMI2_INTERNAL_STATUS_ADDR, &internal_status, 1, &imu_device);
    if (result == BMI2_OK && internal_status == BMI2_CONFIG_LOAD_SUCCESS) result = configure_imu();
    uint8_t sensors[2] = {BMI2_ACCEL, BMI2_GYRO};
    if (result == BMI2_OK) result = bmi2_sensor_enable(sensors, 2, &imu_device);
    printf("STAGE5I5_IMU_INIT result=%d chip_id=0x%02x internal_status=0x%02x\n",
           result, imu_device.chip_id, internal_status);
    return result == BMI2_OK && imu_device.chip_id == BMI270_CHIP_ID &&
           internal_status == BMI2_CONFIG_LOAD_SUCCESS;
}

static void imu_stream_task(void *argument)
{
    (void)argument;
    int server = stream_open_server(IMU_STREAM_PORT);
    if (server < 0) {
        printf("STAGE5I5_IMU_SOCKET_FAILED errno=%d\n", errno);
        vTaskDelete(NULL);
    }
    printf("STAGE5I5_IMU_STREAM_READY tcp=8084 frame=36 rate_hz=100\n");
    int client = -1;
    uint32_t sequence = 0, samples = 0, api_errors = 0, not_ready_polls = 0, send_failures = 0;
    TickType_t last_report = xTaskGetTickCount();
    TickType_t next_sample = last_report;
    while (true) {
        if (client < 0) {
            client = accept(server, NULL, NULL);
            if (client < 0) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            struct timeval timeout = {.tv_sec = 1};
            setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
            if (!send_all(client, (const uint8_t *)IMU_STREAM_HEADER, sizeof(IMU_STREAM_HEADER) - 1)) {
                close(client);
                client = -1;
                continue;
            }
            next_sample = xTaskGetTickCount();
            printf("STAGE5I5_IMU_CLIENT_CONNECTED\n");
        }
        vTaskDelayUntil(&next_sample, pdMS_TO_TICKS(10));
        struct bmi2_sens_data data = {0};
        bool both_ready = false;
        for (unsigned attempt = 0; attempt < 4; ++attempt) {
            int8_t result = bmi2_get_sensor_data(&data, &imu_device);
            if (result != BMI2_OK) {
                api_errors++;
                break;
            }
            if ((data.status & (BMI2_DRDY_ACC | BMI2_DRDY_GYR)) ==
                (BMI2_DRDY_ACC | BMI2_DRDY_GYR)) {
                both_ready = true;
                break;
            }
            not_ready_polls++;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
        if (!both_ready) continue;
        int16_t accel[3] = {data.acc.x, data.acc.y, data.acc.z};
        int16_t gyro[3] = {data.gyr.x, data.gyr.y, data.gyr.z};
        uint8_t frame[STAGE5I5_IMU_FRAME_SIZE];
        stage5i5_encode_frame(frame, sequence++, (uint64_t)esp_timer_get_time(),
                              accel, gyro, data.status);
        if (!send_all(client, frame, sizeof(frame))) {
            send_failures++;
            close(client);
            client = -1;
        } else {
            samples++;
        }
        TickType_t now = xTaskGetTickCount();
        if ((TickType_t)(now - last_report) >= pdMS_TO_TICKS(2000)) {
            printf("STAGE5I5_IMU_STATS samples=%lu api_errors=%lu not_ready_polls=%lu send_failures=%lu sequence=%lu\n",
                   (unsigned long)samples, (unsigned long)api_errors, (unsigned long)not_ready_polls,
                   (unsigned long)send_failures, (unsigned long)sequence);
            last_report = now;
        }
    }
}

void imu_supervisor_task(void *argument)
{
    (void)argument;
    unsigned attempt = 1;
    while (!start_imu()) {
        printf("STAGE5I5_IMU_RETRY attempt=%u delay_ms=2000 motor_outputs=0\n", attempt++);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    printf("STAGE5I5_IMU_RECOVERED attempt=%u\n", attempt);
    if (xTaskCreatePinnedToCore(imu_stream_task, "bmi270_stream", 8192, NULL, 5, NULL, 1) != pdPASS) {
        printf("STAGE5I5_IMU_STREAM_TASK_FAILED\n");
    }
    vTaskDelete(NULL);
}

