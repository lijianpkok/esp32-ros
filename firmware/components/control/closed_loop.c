#include "closed_loop.h"
#include "board_config.h"
#include "battery_monitor.h"

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "driver/ledc.h"
#include "driver/gpio.h"
#include "command.h"
#include "esp_check.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"
#include "tcp_tx.h"
#include "speed_pid.h"
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
#include "motor_diagnostics.h"
#endif

#define CLOSED_LOOP_PORT CONTROL_STREAM_PORT
#define CONTROL_PERIOD_MS 100
#ifdef STAGE5M_TRACKING_CONTROL
#undef CONTROL_PERIOD_MS
#define CONTROL_PERIOD_MS 20
#include "wheel_tracking.h"
static stage5m_wheel_tracking_t tracking[2];
#endif
#define TELEMETRY_PERIOD_MS 100
#define COMMAND_TIMEOUT_MS 500
#define PWM_FREQUENCY_HZ 10000
#define MIN_RUN_DUTY_PERCENT 5
#define MAX_DUTY_PERCENT 35
#define PWM_DUTY_MAX 1023
#define MAX_TARGET_EDGES_S STAGE5M_MAX_TARGET_EDGES_S
#define RIGHT_PID_KP 0.022f
#define RIGHT_PID_KI 0.070f
#define RIGHT_PID_KD 0.0f
#define LEFT_PID_KP 0.028f
#define LEFT_PID_KI 0.090f
#define LEFT_PID_KD 0.0f
#define RIGHT_FEEDFORWARD_BASE_PERCENT 9
#define RIGHT_FEEDFORWARD_EDGES_PER_PERCENT 55
#define LEFT_FEEDFORWARD_BASE_PERCENT 11
#define LEFT_FEEDFORWARD_EDGES_PER_PERCENT 45

/* Startup remains stopped until the authenticated control client supplies targets. */
#ifndef STAGE5M_MOTION_ENABLED
#define STAGE5M_MOTION_ENABLED 0
#endif

#define MOTOR_RIGHT_PWM MOTOR_A_PWM
#define MOTOR_RIGHT_IN1 MOTOR_A_IN1
#define MOTOR_RIGHT_IN2 MOTOR_A_IN2
#define MOTOR_LEFT_PWM MOTOR_B_PWM
#define MOTOR_LEFT_IN1 MOTOR_B_IN1
#define MOTOR_LEFT_IN2 MOTOR_B_IN2

void stage5m_encoder_snapshot_signed(int32_t snapshot[2]);

static SemaphoreHandle_t control_lock;
static volatile int32_t target_edges_s[2];
static volatile int64_t last_command_us;
static volatile bool client_connected;
static volatile bool control_running;
static int32_t last_position[2];
static int64_t last_sample_us;
static int duty_percent[2];
static stage5m_speed_pid_t speed_pid[2];
static float filtered_speed[2];
static int32_t previous_target[2];
static bool outputs_active;
#ifdef STAGE5M_TRACKING_CONTROL
static uint32_t timed_odom_seq;
static int32_t timed_odom_position[2];
static int64_t timed_odom_us;
#endif

#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
#define DIAGNOSTIC_CAPACITY 128
static stage5m_diagnostic_t diagnostic_ring[DIAGNOSTIC_CAPACITY];
static uint32_t diagnostic_write, diagnostic_read, diagnostic_seq, diagnostic_ring_dropped, diagnostic_event_dropped;
static uint32_t diagnostic_command_seq;
static int64_t diagnostic_command_us;
static int32_t diagnostic_requested[2];
static unsigned diagnostic_stop_reason = 6; /* 0 running,1 STOP,2 watchdog,3 disconnect,4 reject,5 zero,6 boot */
static void diagnostic_snapshot(const int32_t position[2], const int32_t measured[2],
                                const int32_t delta[2], int64_t now, int64_t elapsed)
{
    if (diagnostic_write - diagnostic_read >= DIAGNOSTIC_CAPACITY) {
        ++diagnostic_read;
        ++diagnostic_ring_dropped;
    }
    stage5m_diagnostic_t *s = &diagnostic_ring[diagnostic_write % DIAGNOSTIC_CAPACITY];
    memset(s, 0, sizeof(*s));
    s->seq = ++diagnostic_seq;
    s->t_us = now;
    s->dt_us = elapsed;
    s->cmd_seq = diagnostic_command_seq;
    s->cmd_us = diagnostic_command_us;
    s->ring_dropped = diagnostic_ring_dropped;
    s->event_dropped = diagnostic_event_dropped;
    s->dropped = diagnostic_ring_dropped + diagnostic_event_dropped;
    s->stop_reason = diagnostic_stop_reason;
    for (unsigned i = 0; i < 2; ++i) {
        s->pos[i] = position[i];
        s->delta[i] = delta[i];
        s->measured[i] = measured[i];
        s->requested[i] = diagnostic_requested[i];
        s->target[i] = target_edges_s[i];
        s->duty[i] = duty_percent[i];
        s->filtered_mcps[i] = (int32_t)(filtered_speed[i] * 1000.0f);
        s->integral_m[i] = (int32_t)(speed_pid[i].integral * 1000.0f);
        int wanted = s->target[i] < 0 ? -s->target[i] : s->target[i];
        s->feedforward[i] = s->target[i] == 0 ? 0 : stage5m_feedforward(
            (float)wanted, filtered_speed[i], i == 0 ? RIGHT_FEEDFORWARD_BASE_PERCENT : LEFT_FEEDFORWARD_BASE_PERCENT,
            i == 0 ? RIGHT_FEEDFORWARD_EDGES_PER_PERCENT : LEFT_FEEDFORWARD_EDGES_PER_PERCENT);
#ifdef STAGE5M_TRACKING_CONTROL
        s->filtered_mcps[i] = (int32_t)(tracking[i].speed * 1000.0f);
        s->integral_m[i] = (int32_t)(tracking[i].pid.integral * 1000.0f);
        s->feedforward[i] = tracking[i].feedforward;
        s->error_mc[i] = (int32_t)(tracking[i].error_counts * 1000.0f);
        s->mode[i] = tracking[i].mode;
        s->direction[i] = tracking[i].direction;
#endif
    }
    ++diagnostic_write;
}
#endif

static ledc_channel_t pwm_channel(unsigned wheel)
{
    return wheel == 0 ? LEDC_CHANNEL_0 : LEDC_CHANNEL_1;
}

static void stop_outputs_locked(const char *reason)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    gpio_set_level(MOTOR_RIGHT_IN1, 0);
    gpio_set_level(MOTOR_RIGHT_IN2, 0);
    gpio_set_level(MOTOR_LEFT_IN1, 0);
    gpio_set_level(MOTOR_LEFT_IN2, 0);
    duty_percent[0] = duty_percent[1] = 0;
    stage5m_pid_reset(&speed_pid[0]);
    stage5m_pid_reset(&speed_pid[1]);
    filtered_speed[0] = filtered_speed[1] = 0.0f;
    previous_target[0] = previous_target[1] = 0;
#ifdef STAGE5M_TRACKING_CONTROL
    stage5m_tracking_stop(&tracking[0]);
    stage5m_tracking_stop(&tracking[1]);
#endif
    outputs_active = false;
    printf("STAGE5M_CLOSED_LOOP_STOP reason=%s outputs=0,0,0,0,0,0\n", reason);
}

#ifndef STAGE5M_TRACKING_CONTROL
static void apply_motor_locked(unsigned wheel, int32_t target, int32_t measured, float dt)
{
    gpio_num_t in1 = wheel == 0 ? MOTOR_RIGHT_IN1 : MOTOR_LEFT_IN1;
    gpio_num_t in2 = wheel == 0 ? MOTOR_RIGHT_IN2 : MOTOR_LEFT_IN2;
    int32_t wanted = target < 0 ? -target : target;
    int32_t speed = measured < 0 ? -measured : measured;
    if (target == 0) {
        stage5m_pid_reset(&speed_pid[wheel]);
        filtered_speed[wheel] = 0.0f;
        previous_target[wheel] = 0;
        duty_percent[wheel] = 0;
        gpio_set_level(in1, 0);
        gpio_set_level(in2, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel), 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel));
        return;
    }
    if (previous_target[wheel] != 0 &&
        ((previous_target[wheel] < 0) != (target < 0))) {
        stage5m_pid_reset(&speed_pid[wheel]);
        filtered_speed[wheel] = 0.0f;
    }
    previous_target[wheel] = target;
    filtered_speed[wheel] = stage5m_speed_filter(filtered_speed[wheel], (float)speed);
    int feedforward = stage5m_feedforward(
        (float)wanted, filtered_speed[wheel],
        wheel == 0 ? RIGHT_FEEDFORWARD_BASE_PERCENT : LEFT_FEEDFORWARD_BASE_PERCENT,
        wheel == 0 ? RIGHT_FEEDFORWARD_EDGES_PER_PERCENT : LEFT_FEEDFORWARD_EDGES_PER_PERCENT);
    duty_percent[wheel] = stage5m_pid_step(&speed_pid[wheel], (float)wanted,
                                           filtered_speed[wheel], dt, feedforward,
                                           MIN_RUN_DUTY_PERCENT,
                                           MAX_DUTY_PERCENT);
    bool forward = wheel == 0 ? target < 0 : target > 0;
    gpio_set_level(in1, forward ? 1 : 0);
    gpio_set_level(in2, forward ? 0 : 1);
    uint32_t duty = (uint32_t)((PWM_DUTY_MAX * duty_percent[wheel]) / 100);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel), duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel));
    outputs_active = true;
}
#else
static void apply_tracking_locked(unsigned wheel, int32_t target, int32_t delta, float dt)
{
    gpio_num_t in1 = wheel == 0 ? MOTOR_RIGHT_IN1 : MOTOR_LEFT_IN1;
    gpio_num_t in2 = wheel == 0 ? MOTOR_RIGHT_IN2 : MOTOR_LEFT_IN2;
    duty_percent[wheel] = stage5m_tracking_step(&tracking[wheel], wheel, target, delta, dt);
    /* Remove PWM before any direction pin transition. Zero decisions leave all
     * drive pins low, including the reversal observation interval. */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel), 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel));
    if (duty_percent[wheel] == 0) {
        gpio_set_level(in1, 0); gpio_set_level(in2, 0);
        return;
    }
    bool forward = wheel == 0 ? tracking[wheel].direction < 0 : tracking[wheel].direction > 0;
    gpio_set_level(in1, forward ? 1 : 0);
    gpio_set_level(in2, forward ? 0 : 1);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel),
                  (uint32_t)(PWM_DUTY_MAX * duty_percent[wheel] / 100));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, pwm_channel(wheel));
    outputs_active = true;
}
#endif

static void control_task(void *argument)
{
    (void)argument;
    while (control_running) {
        int32_t position[2];
        stage5m_encoder_snapshot_signed(position);
        int64_t now = esp_timer_get_time();
        int64_t elapsed = now - last_sample_us;
        if (elapsed <= 0) elapsed = CONTROL_PERIOD_MS * 1000LL;
        int32_t diagnostic_delta[2] = {
            (int32_t)((uint32_t)position[0] - (uint32_t)last_position[0]),
            (int32_t)((uint32_t)position[1] - (uint32_t)last_position[1])};
        int32_t measured[2] = {
            (int32_t)(((int64_t)diagnostic_delta[0] * 1000000LL) / elapsed),
            (int32_t)(((int64_t)diagnostic_delta[1] * 1000000LL) / elapsed),
        };
        memcpy(last_position, position, sizeof(last_position));
        last_sample_us = now;
        if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
        /* Check age and mutate targets under the same lock as acceptance. */
        if (!client_connected || now - last_command_us > COMMAND_TIMEOUT_MS * 1000LL) {
            target_edges_s[0] = target_edges_s[1] = 0;
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
            diagnostic_stop_reason = client_connected ? 2 : 3;
#endif
        }
#ifdef STAGE5M_TRACKING_CONTROL
            if (target_edges_s[0] == 0 && target_edges_s[1] == 0 && outputs_active)
                stop_outputs_locked("target_zero_or_timeout");
            apply_tracking_locked(0, target_edges_s[0], diagnostic_delta[0], (float)elapsed/1000000.0f);
            apply_tracking_locked(1, target_edges_s[1], diagnostic_delta[1], (float)elapsed/1000000.0f);
            timed_odom_position[0]=position[0]; timed_odom_position[1]=position[1];
            timed_odom_us=now; ++timed_odom_seq;
#else
            if (target_edges_s[0] == 0 && target_edges_s[1] == 0) {
                if (outputs_active) stop_outputs_locked("target_zero_or_timeout");
            } else {
                float dt = (float)elapsed / 1000000.0f;
                apply_motor_locked(0, target_edges_s[0], measured[0], dt);
                apply_motor_locked(1, target_edges_s[1], measured[1], dt);
            }
#endif
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
            diagnostic_snapshot(position, measured, diagnostic_delta, now, elapsed);
#endif
            xSemaphoreGive(control_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
    vTaskDelete(NULL);
}

static int open_server(void)
{
    int server = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (server < 0) return -1;
    int reuse = 1;
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    struct sockaddr_in address = {.sin_family = AF_INET, .sin_port = htons(CLOSED_LOOP_PORT),
                                  .sin_addr.s_addr = htonl(INADDR_ANY)};
    if (bind(server, (struct sockaddr *)&address, sizeof(address)) != 0 || listen(server, 1) != 0) {
        close(server);
        return -1;
    }
    return server;
}

static void closed_loop_server_task(void *argument)
{
    (void)argument;
    int server = open_server();
    if (server < 0) {
        printf("STAGE5M_CLOSED_LOOP_SERVER_FAILED errno=%d\n", errno);
        vTaskDelete(NULL);
    }
#ifdef STAGE5M_TRACKING_CONTROL
    printf("STAGE5M_CLOSED_LOOP_READY tcp=8086 mode=count_budget_signed_PI period_ms=20 min_run_duty=0 max_duty=35 max_target=%d timeout_ms=500 auto_start=0 motion_enabled=%d calibration_only=%d timed_odom=1\n",
#else
    printf("STAGE5M_CLOSED_LOOP_READY tcp=8086 mode=edges_per_second pid_right=0.022,0.070,0.000 pid_left=0.028,0.090,0.000 period_ms=100 speed_filter_alpha=0.35 start_duty=20 feedforward_right=9+target/55 feedforward_left=11+target/45 feedforward_max=22 min_run_duty=5 max_duty=35 max_target=%d timeout_ms=500 auto_start=0 motion_enabled=%d calibration_only=%d\n",
#endif
           MAX_TARGET_EDGES_S, STAGE5M_MOTION_ENABLED, !STAGE5M_MOTION_ENABLED);
    while (true) {
        int client = accept(server, NULL, NULL);
        if (client < 0) continue;
        int nodelay = 1;
        if (setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay)) != 0) {
            printf("STAGE5M_TCP_NODELAY_FAILED errno=%d\n", errno);
            close(client);
            continue;
        }
        if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(100)) != pdTRUE) { close(client); continue; }
        target_edges_s[0] = target_edges_s[1] = 0;
        client_connected = true;
        stop_outputs_locked("client_connect");
        xSemaphoreGive(control_lock);
        uint32_t nonce = esp_random();
        /* Static storage keeps the bounded queue off the 6KB task stack.
         * Only this task owns it, and each accepted connection starts empty. */
        static stage5m_tcp_tx_t tx;
        tx.begin = tx.end = 0;
        int flags = fcntl(client, F_GETFL, 0);
        if (flags < 0 || fcntl(client, F_SETFL, flags | O_NONBLOCK) < 0) {
            close(client); client_connected = false; continue;
        }
        char line[768];
        int length;
        if (STAGE5M_MOTION_ENABLED) {
            length = snprintf(line, sizeof(line),
                              "STAGE5M_LOW_SPEED_V1 nonce=%08lx channels=A_RIGHT,B_LEFT units=edges_s max=%d timeout_ms=500\n",
                              (unsigned long)nonce, MAX_TARGET_EDGES_S);
        } else {
            length = snprintf(line, sizeof(line),
                              "STAGE5M_CALIBRATION_V1 nonce=%08lx channels=A_RIGHT,B_LEFT units=edges_s motion_enabled=0\n",
                              (unsigned long)nonce);
        }
        stage5m_tx_enqueue(&tx, line, (size_t)length);
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
        bool diagnostic_enabled = false;
        if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(20)) != pdTRUE) {
            close(client);
            client_connected = false;
            continue;
        }
        diagnostic_read = diagnostic_write;
        /* Reset loss accounting to this connection, not unattended boot time. */
        diagnostic_ring_dropped = diagnostic_event_dropped = 0;
        xSemaphoreGive(control_lock);
#ifdef STAGE5M_TRACKING_CONTROL
        const char *info = "DIAG_INFO schema=1 revision=motor-tracking-v9 baseline_controller=v9 sample_ms=20 ring=128 max=600 watchdog_ms=500 accepted_events=1 timed_odom=1 diag_on_demand=1 link_protocol=2 firmware=v11-batadc-linkfix1 loss_counters=split tcp_nodelay=1\n";
#else
        const char *info = "DIAG_INFO schema=1 revision=motor-diag-v8 baseline_controller=v7 sample_ms=100 ring=128 max=600 watchdog_ms=500 accepted_events=1 diag_on_demand=1 link_protocol=2 firmware=v11-batadc-linkfix1 loss_counters=split tcp_nodelay=1\n";
#endif
        stage5m_tx_enqueue(&tx, info, strlen(info));
#endif
        int64_t next_report = esp_timer_get_time();
        char input[160] = {0};
        size_t used = 0;
        unsigned received_since_yield = 0;
        while (true) {
            char byte;
            int received = recv(client, &byte, 1, MSG_DONTWAIT);
            if (received == 0) break;
            if (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) break;
            if (received == 1) {
                if (used + 1 >= sizeof(input)) { used = 0; continue; }
                input[used++] = byte;
                if (byte == '\n') {
                    input[used] = '\0';
                    char expected[16];
                    snprintf(expected, sizeof(expected), "%08lx", (unsigned long)nonce);
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
                    if (stage5m_parse_diagnostic_enable(input, expected)) {
                        if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(20)) != pdTRUE) break;
                        if (!diagnostic_enabled) {
                            diagnostic_read = diagnostic_write;
                            diagnostic_ring_dropped = diagnostic_event_dropped = 0;
                            diagnostic_enabled = true;
                        }
                        xSemaphoreGive(control_lock);
                        const char *reply = "ACK DIAG_ON\n";
                        stage5m_tx_enqueue(&tx, reply, strlen(reply));
                        /* Subscription cannot refresh last_command_us. */
                        used = 0;
                        continue;
                    }
#endif
                    stage5m_command_t command;
                    bool valid = stage5m_parse_command(input, expected, &command);
                    bool inhibited = valid && !STAGE5M_MOTION_ENABLED &&
                        (command.right != 0 || command.left != 0);
                    if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(20)) != pdTRUE) break;
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
                    if (valid && !inhibited) {
                        ++diagnostic_command_seq;
                        diagnostic_command_us = esp_timer_get_time();
                        diagnostic_requested[0] = command.stop ? 0 : command.right;
                        diagnostic_requested[1] = command.stop ? 0 : command.left;
                    }
                    diagnostic_stop_reason = (!valid || inhibited) ? 4 : command.stop ? 1 :
                        (command.right == 0 && command.left == 0) ? 5 : 0;
#endif
                    if (!valid || inhibited || command.stop) {
                        target_edges_s[0] = target_edges_s[1] = 0;
                        stop_outputs_locked(!valid ? "rejected_command" : inhibited ? "motion_inhibited" : "STOP");
                        last_command_us = esp_timer_get_time();
                    } else {
                        target_edges_s[0] = command.right;
                        target_edges_s[1] = command.left;
                        last_command_us = esp_timer_get_time();
                    }
                    #ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
                    uint32_t accepted_seq = diagnostic_command_seq;
                    int64_t accepted_us = diagnostic_command_us;
                    int32_t accepted_right = diagnostic_requested[0];
                    int32_t accepted_left = diagnostic_requested[1];
                    #endif
                    xSemaphoreGive(control_lock);
                    const char *reply = !valid ? "REJECT command_or_nonce\n" : inhibited ?
                        "REJECT calibration_required\n" : command.stop ? "ACK STOP\n" : "ACK SET_EDGES\n";
                    stage5m_tx_enqueue(&tx, reply, strlen(reply));
                    #ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
                    if (diagnostic_enabled && valid && !inhibited) {
                        length = snprintf(line, sizeof(line),
                            "DIAG_CMD {\"cmd_seq\":%" PRIu32 ",\"cmd_us\":%" PRId64
                            ",\"target\":[%" PRId32 ",%" PRId32 "],\"stop\":%d}\n",
                            accepted_seq, accepted_us, accepted_right, accepted_left, command.stop);
                        if (length <= 0 || (size_t)length >= sizeof(line) ||
                            !stage5m_tx_enqueue(&tx, line, (size_t)length)) {
                            /* Never silently certify an incomplete diagnostic
                             * capture: the next sample exposes this loss. */
                            if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
                                ++diagnostic_event_dropped;
                                xSemaphoreGive(control_lock);
                            }
                        }
                    }
                    #endif
                    used = 0;
                }
            }
            int64_t now = esp_timer_get_time();
            if (now >= next_report) {
#ifdef STAGE5M_TRACKING_CONTROL
                /* Snapshot timestamp and both counts together; network send is
                 * outside the control lock. Never timestamp an old count now. */
                int32_t position[2]; int64_t sample_us; uint32_t seq;
                if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(10)) != pdTRUE) break;
                memcpy(position,timed_odom_position,sizeof(position));
                sample_us=timed_odom_us; seq=timed_odom_seq;
                xSemaphoreGive(control_lock);
                length=snprintf(line,sizeof(line),
                    "ODOM {\"v\":1,\"seq\":%" PRIu32 ",\"t_us\":%" PRId64
                    ",\"pos\":[%" PRId32 ",%" PRId32 "]}\n",seq,sample_us,position[0],position[1]);
                if (sample_us > 0) stage5m_tx_enqueue(&tx, line, (size_t)length);
#else
                int32_t position[2];
                stage5m_encoder_snapshot_signed(position);
#endif
                length = snprintf(line, sizeof(line),
                                  "TELEMETRY pos_right=%ld pos_left=%ld target_right=%ld target_left=%ld duty_right=%d duty_left=%d\n",
                                  (long)position[0], (long)position[1], (long)target_edges_s[0],
                                  (long)target_edges_s[1], duty_percent[0], duty_percent[1]);
                stage5m_tx_enqueue(&tx, line, (size_t)length);
                if (battery_monitor_format(line, sizeof(line)) > 0) {
                    stage5m_tx_enqueue(&tx, line, strlen(line));
                }
                next_report = now + TELEMETRY_PERIOD_MS * 1000LL;
            }
#ifdef STAGE5M_DIAGNOSTIC_TELEMETRY
            for (unsigned batch = 0; diagnostic_enabled && batch < 4; ++batch) {
                stage5m_diagnostic_t sample;
                bool queued = false;
                if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
                    if (diagnostic_read < diagnostic_write) {
                        sample = diagnostic_ring[diagnostic_read % DIAGNOSTIC_CAPACITY];
                        length = stage5m_format_diagnostic(line, sizeof(line), &sample);
                        /* Local formatting/copy only: never call send() while
                         * holding the controller lock. Consume only if queued. */
                        if (length > 0 && stage5m_tx_enqueue(&tx, line, (size_t)length)) {
                            ++diagnostic_read;
                            queued = true;
                        }
                    }
                    xSemaphoreGive(control_lock);
                }
                if (!queued) break;
            }
#endif
            if (stage5m_tx_flush(&tx, client) < 0) break;
            if (received != 1 || ++received_since_yield >= 64) {
                received_since_yield = 0;
                vTaskDelay(1);
            }
        }
        client_connected = false;
        target_edges_s[0] = target_edges_s[1] = 0;
        close(client);
        if (xSemaphoreTake(control_lock, pdMS_TO_TICKS(100)) == pdTRUE) {
            stop_outputs_locked("client_disconnect");
            xSemaphoreGive(control_lock);
        }
    }
}

esp_err_t stage5m_closed_loop_start(void)
{
    control_lock = xSemaphoreCreateMutex();
    if (control_lock == NULL) return ESP_ERR_NO_MEM;
#ifdef STAGE5M_TRACKING_CONTROL
    stage5m_tracking_init(&tracking[0],0);
    stage5m_tracking_init(&tracking[1],1);
#endif
    stage5m_pid_init(&speed_pid[0], RIGHT_PID_KP, RIGHT_PID_KI, RIGHT_PID_KD);
    stage5m_pid_init(&speed_pid[1], LEFT_PID_KP, LEFT_PID_KI, LEFT_PID_KD);
    ledc_timer_config_t timer = {.speed_mode = LEDC_LOW_SPEED_MODE,
                                 .duty_resolution = LEDC_TIMER_10_BIT,
                                 .timer_num = LEDC_TIMER_0, .freq_hz = PWM_FREQUENCY_HZ,
                                 .clk_cfg = LEDC_AUTO_CLK};
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), "stage5m", "LEDC timer");
    const ledc_channel_config_t channels[2] = {
        {.gpio_num = MOTOR_RIGHT_PWM, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_0,
         .intr_type = LEDC_INTR_DISABLE, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0},
        {.gpio_num = MOTOR_LEFT_PWM, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_1,
         .intr_type = LEDC_INTR_DISABLE, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0},
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&channels[0]), "stage5m", "LEDC right");
    ESP_RETURN_ON_ERROR(ledc_channel_config(&channels[1]), "stage5m", "LEDC left");
    control_running = true;
    last_command_us = esp_timer_get_time();
    last_sample_us = last_command_us;
    stop_outputs_locked("boot_safe");
    if (xTaskCreatePinnedToCore(control_task, "closed_loop_control", 4096, NULL, 8, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(closed_loop_server_task, "closed_loop_server", 6144, NULL, 6, NULL, 1) != pdPASS) {
        control_running = false;
        stop_outputs_locked("task_create_failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
