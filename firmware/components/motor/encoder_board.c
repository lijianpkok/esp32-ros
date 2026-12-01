#include "car_system.h"
static volatile uint32_t encoder_edges[4];
#ifdef STAGE5M_CLOSED_LOOP_TEST
/* GPIO15/16 is physical right; GPIO17/18 is physical left on the assembled chassis. */
static volatile int32_t encoder_position[2];
static volatile uint8_t encoder_state[2];
static portMUX_TYPE encoder_lock = portMUX_INITIALIZER_UNLOCKED;
#endif

void stage5m_encoder_snapshot(uint32_t snapshot[4])
{
#ifdef STAGE5M_CLOSED_LOOP_TEST
    portENTER_CRITICAL(&encoder_lock);
#endif
    for (unsigned index = 0; index < 4; ++index) snapshot[index] = encoder_edges[index];
#ifdef STAGE5M_CLOSED_LOOP_TEST
    portEXIT_CRITICAL(&encoder_lock);
#endif
}

#ifdef STAGE5M_CLOSED_LOOP_TEST
void stage5m_encoder_snapshot_signed(int32_t snapshot[2])
{
    portENTER_CRITICAL(&encoder_lock);
    snapshot[0] = encoder_position[0];
    snapshot[1] = encoder_position[1];
    portEXIT_CRITICAL(&encoder_lock);
}
#endif

static void IRAM_ATTR encoder_edge(void *argument)
{
    unsigned index = (unsigned)(uintptr_t)argument;
    if (index < 4) {
#ifdef STAGE5M_CLOSED_LOOP_TEST
        portENTER_CRITICAL_ISR(&encoder_lock);
#endif
        encoder_edges[index]++;
#ifdef STAGE5M_CLOSED_LOOP_TEST
        unsigned wheel = index < 2 ? 0 : 1;
        unsigned a = wheel == 0 ? ENCODER_A_A : ENCODER_B_A;
        unsigned b = wheel == 0 ? ENCODER_A_B : ENCODER_B_B;
        uint8_t current = (uint8_t)((gpio_get_level(a) << 1) | gpio_get_level(b));
        uint8_t previous = encoder_state[wheel];
        encoder_position[wheel] += stage5m_quadrature_delta(previous, current);
        encoder_state[wheel] = current;
        portEXIT_CRITICAL_ISR(&encoder_lock);
#endif
    }
}

void hold_startup_outputs_safe(void)
{
    const gpio_num_t outputs[] = {
        MOTOR_A_PWM, MOTOR_A_IN1, MOTOR_A_IN2,
        MOTOR_B_PWM, MOTOR_B_IN1, MOTOR_B_IN2,
    };
    for (size_t index = 0; index < sizeof(outputs) / sizeof(outputs[0]); ++index) {
        ESP_ERROR_CHECK(gpio_reset_pin(outputs[index]));
        ESP_ERROR_CHECK(gpio_set_level(outputs[index], 0));
        ESP_ERROR_CHECK(gpio_set_direction(outputs[index], GPIO_MODE_OUTPUT));
        ESP_ERROR_CHECK(gpio_set_level(outputs[index], 0));
    }
#ifdef STAGE5M_LIDAR_EN40
    const gpio_config_t lidar_power = {
        .pin_bit_mask = UINT64_C(1) << LIDAR_EN_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&lidar_power));
    ESP_ERROR_CHECK(gpio_set_level(LIDAR_EN_GPIO, 0));
    printf("STAGE5M_LIDAR_POWER gpio=40 level=0 active_high=1\n");
#endif
    printf("STAGE5M_SAFE_OUTPUTS pwm4=0 ain1_5=0 ain2_6=0 pwm7=0 bin1_9=0 bin2_10=0 no_motor_drive=1\n");
}

void start_static_chassis_monitor(void)
{
    gpio_config_t inputs = {
        .pin_bit_mask = (UINT64_C(1) << ENCODER_A_A) |
                        (UINT64_C(1) << ENCODER_A_B) |
                        (UINT64_C(1) << ENCODER_B_A) |
                        (UINT64_C(1) << ENCODER_B_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&inputs));
#ifdef STAGE5M_CLOSED_LOOP_TEST
    encoder_state[0] = (uint8_t)((gpio_get_level(ENCODER_A_A) << 1) |
                                 gpio_get_level(ENCODER_A_B));
    encoder_state[1] = (uint8_t)((gpio_get_level(ENCODER_B_A) << 1) |
                                 gpio_get_level(ENCODER_B_B));
#endif
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    const gpio_num_t encoders[] = {
        ENCODER_A_A, ENCODER_A_B, ENCODER_B_A, ENCODER_B_B,
    };
    for (unsigned index = 0; index < 4; ++index) {
        ESP_ERROR_CHECK(gpio_isr_handler_add(encoders[index], encoder_edge,
                                              (void *)(uintptr_t)index));
    }
    printf("STAGE5M_ENCODER_READY left=15,16 right=17,18 interrupt=anyedge pull=external\n");
}

void chassis_monitor_task(void *argument)
{
    (void)argument;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        printf("STAGE5M_ENCODER edges=%lu,%lu,%lu,%lu levels=%d,%d,%d,%d motor_outputs=%d,%d,%d,%d,%d,%d\n",
               (unsigned long)encoder_edges[0], (unsigned long)encoder_edges[1],
               (unsigned long)encoder_edges[2], (unsigned long)encoder_edges[3],
               gpio_get_level(ENCODER_A_A), gpio_get_level(ENCODER_A_B),
               gpio_get_level(ENCODER_B_A), gpio_get_level(ENCODER_B_B),
               gpio_get_level(MOTOR_A_PWM), gpio_get_level(MOTOR_A_IN1),
               gpio_get_level(MOTOR_A_IN2), gpio_get_level(MOTOR_B_PWM),
               gpio_get_level(MOTOR_B_IN1), gpio_get_level(MOTOR_B_IN2));
#ifdef STAGE5M_CLOSED_LOOP_TEST
        printf("STAGE5M_ENCODER_POSITION channel_a_right=%ld channel_b_left=%ld\n",
               (long)encoder_position[0], (long)encoder_position[1]);
#endif
        fflush(stdout);
    }
}

