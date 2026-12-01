#ifndef STAGE5M_SPEED_PID_H
#define STAGE5M_SPEED_PID_H

#include <stdbool.h>
#include <stdint.h>

#define STAGE5M_PID_INTEGRAL_LIMIT 300.0f
#define STAGE5M_SPEED_FILTER_ALPHA 0.35f
#define STAGE5M_START_DUTY_PERCENT 20
#define STAGE5M_FEEDFORWARD_MAX_PERCENT 22
#define STAGE5M_START_SPEED_THRESHOLD 30.0f

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float previous_error;
} stage5m_speed_pid_t;

static inline void stage5m_pid_init(stage5m_speed_pid_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
}

static inline void stage5m_pid_reset(stage5m_speed_pid_t *pid)
{
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
}

static inline float stage5m_speed_filter(float previous, float measured)
{
    return STAGE5M_SPEED_FILTER_ALPHA * measured +
           (1.0f - STAGE5M_SPEED_FILTER_ALPHA) * previous;
}

static inline int stage5m_feedforward(float target, float measured, int base_percent,
                                      int edges_per_percent)
{
    if (measured < STAGE5M_START_SPEED_THRESHOLD) return STAGE5M_START_DUTY_PERCENT;
    int feedforward = base_percent + (int)(target / edges_per_percent);
    if (feedforward > STAGE5M_FEEDFORWARD_MAX_PERCENT) {
        feedforward = STAGE5M_FEEDFORWARD_MAX_PERCENT;
    }
    return feedforward;
}

static inline int stage5m_pid_step(stage5m_speed_pid_t *pid, float target, float measured,
                                   float dt, int feedforward, int min_duty, int max_duty)
{
    if (dt <= 0.0f) dt = 0.1f;
    float error = target - measured;
    float candidate_integral = pid->integral + error * dt;
    if (candidate_integral > STAGE5M_PID_INTEGRAL_LIMIT) candidate_integral = STAGE5M_PID_INTEGRAL_LIMIT;
    if (candidate_integral < -STAGE5M_PID_INTEGRAL_LIMIT) candidate_integral = -STAGE5M_PID_INTEGRAL_LIMIT;
    float derivative = (error - pid->previous_error) / dt;
    float output = (float)feedforward + pid->kp * error +
                   pid->ki * candidate_integral + pid->kd * derivative;
    bool saturating_high = output > (float)max_duty && error > 0.0f;
    bool saturating_low = output < (float)min_duty && error < 0.0f;
    if (!saturating_high && !saturating_low) pid->integral = candidate_integral;
    pid->previous_error = error;
    if (output > (float)max_duty) output = (float)max_duty;
    if (output < (float)min_duty) output = (float)min_duty;
    return (int)(output + 0.5f);
}

#endif
