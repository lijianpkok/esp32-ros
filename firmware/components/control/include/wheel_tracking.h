#ifndef STAGE5M_WHEEL_TRACKING_H
#define STAGE5M_WHEEL_TRACKING_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "speed_pid.h"
#include "command.h"

/* v9: encoder-count error survives same-direction target changes. No minimum
 * nonzero speed, no unconditional minimum PWM and no low-speed FF switching.
 * Low rate means paced finite motion packets, not a 100ms starting kick each
 * time a filtered velocity falls below 30. Physical tuning remains unaccepted. */
typedef struct {
    stage5m_speed_pid_t pid;
    int32_t previous_target;
    float speed, error_counts, quiet_s, pulse_s, rest_s, stalled_power_s, kick_s;
    bool reversing;
    int direction, duty, feedforward, mode;
    int start_duty[2];
} stage5m_wheel_tracking_t;

static inline float stage5m_clip(float value, float low, float high)
{ return fminf(high, fmaxf(low, value)); }

static inline void stage5m_tracking_init(stage5m_wheel_tracking_t *s, unsigned wheel)
{
    memset(s, 0, sizeof(*s));
    stage5m_pid_init(&s->pid, wheel == 0 ? 0.022f : 0.028f,
                    wheel == 0 ? 0.070f : 0.090f, 0.0f);
    s->start_duty[0]=s->start_duty[1]=20;
}

static inline void stage5m_tracking_stop(stage5m_wheel_tracking_t *s)
{
    stage5m_pid_reset(&s->pid);
    s->previous_target=0; s->error_counts=0; s->pulse_s=0; s->rest_s=0;
    s->stalled_power_s=0; s->kick_s=0; s->reversing=false;
    s->duty=0; s->direction=0; s->mode=0; s->feedforward=0;
    /* Keep physical signed velocity: STOP must not erase observed coasting. */
}

/* delta is signed displacement during the interval BEFORE this decision. */
static inline int stage5m_tracking_step(stage5m_wheel_tracking_t *s, unsigned wheel,
                                       int32_t target, int32_t delta, float dt)
{
    if (!(dt > 0.0f) || dt > 0.1f || abs(target) > STAGE5M_MAX_TARGET_EDGES_S) {
        stage5m_tracking_stop(s); return 0;
    }
    bool motion_onset=delta != 0 && s->quiet_s >= 0.06f;
    s->speed += dt/(0.05f+dt)*((float)delta/dt-s->speed);
    s->quiet_s = delta == 0 ? s->quiet_s+dt : 0.0f;
    if (target == 0) { stage5m_tracking_stop(s); return 0; }
    int direction=target > 0 ? 1 : -1;
    float wanted=(float)abs(target);
    bool changed_sign=s->previous_target != 0 &&
        ((s->previous_target > 0) != (target > 0));
    if (changed_sign || (s->previous_target == 0 && s->speed*direction < -5.0f)) {
        stage5m_pid_reset(&s->pid); s->error_counts=0; s->reversing=true;
        s->pulse_s=0; s->rest_s=0; s->stalled_power_s=0; s->kick_s=0;
    }
    if (s->reversing) {
        s->previous_target=target; s->duty=0; s->direction=0; s->mode=3;
        if (s->quiet_s < 0.06f) return 0;
        s->reversing=false; s->error_counts=0; s->kick_s=0.06f;
        /* New direction starts now; no catch-up for time spent coasting. */
        return 0;
    }
    if (s->previous_target == 0) {
        s->error_counts=0; s->kick_s=0.06f;
    } else {
        s->error_counts += (float)abs(s->previous_target)*dt - (float)delta*direction;
    }
    s->previous_target=target;
    /* Low-rate packets include a quiet interval, so retain up to 250ms of
     * positive debt there, 100ms in continuous PI. A stall cannot accumulate
     * seconds of later catch-up. Preserve real overshoot credit. */
    s->error_counts=fminf(s->error_counts,fmaxf(2.0f,wanted*(wanted<=60 ? 0.25f : 0.1f)));
    s->direction=direction;
    s->feedforward=0;
    unsigned sign_index=direction > 0 ? 0 : 1;
    if (motion_onset && delta*direction > 0 && s->duty > s->start_duty[sign_index])
        s->start_duty[sign_index]=s->duty;
    if (wanted <= 60.0f) {
        s->mode=1;
        stage5m_pid_reset(&s->pid);
        /* Retain the duty that actually overcame stiction, separately in each
         * direction. Repeating a known insufficient 20% pulse would otherwise
         * discard distance debt on every attempt under a higher load. */
        if (s->rest_s > 0) s->rest_s=fmaxf(0,s->rest_s-dt);
        /* A packet ends once motion pays its debt, budget exhaustion or 60ms.
         * Always observe a quiet interval before another packet. */
        if ((delta*direction > 0 && s->error_counts <= fmaxf(1.0f,wanted*0.04f)) ||
            s->error_counts <= 0 || s->pulse_s >= 0.06f) {
            if (s->pulse_s > 0) s->rest_s=0.06f;
            s->pulse_s=0; s->duty=0;
            if (delta != 0 || s->error_counts <= 0) s->stalled_power_s=0;
            return 0;
        }
        if (s->pulse_s == 0 && (s->error_counts < 1.0f || s->quiet_s < 0.06f || s->rest_s > 0)) {
            s->duty=0; return 0;
        }
        s->pulse_s+=dt; s->stalled_power_s+=dt;
        s->feedforward=20;
        s->duty=(int)stage5m_clip((float)s->start_duty[sign_index]+
            fmaxf(0,(s->stalled_power_s-0.12f)*30.0f),20,35);
        return s->duty;
    }
    s->mode=2; s->pulse_s=0; s->rest_s=0; s->stalled_power_s=0;
    float projected=s->speed*direction;
    float demand=stage5m_clip(wanted+4.0f*s->error_counts,0,STAGE5M_MAX_TARGET_EDGES_S);
    int base=wheel == 0 ? 9 : 11;
    int scale=wheel == 0 ? 55 : 45;
    s->feedforward=base+(int)(demand/(float)scale);
    if (s->feedforward > 22) s->feedforward=22;
    if (s->error_counts < -fmaxf(1.0f,wanted*0.04f)) {
        /* Already ahead: zero drive is legal even for nonzero targets. */
        stage5m_pid_reset(&s->pid); s->kick_s=0; s->duty=0; return 0;
    }
    s->duty=stage5m_pid_step(&s->pid,demand,projected,dt,s->feedforward,0,35);
    if (s->kick_s > 0) {
        s->kick_s=fmaxf(0,s->kick_s-dt);
        if (delta*direction > 0) s->kick_s=0;
        else s->duty=20; /* finite start, not filtered-speed-triggered reboost */
    }
    /* Genuine restart after braking/stiction: require encoder quiet AND real
     * distance debt. Stable low filter values alone never trigger a kick. */
    if (s->quiet_s >= 0.06f && s->error_counts >= 1.0f && s->duty < s->start_duty[sign_index])
        s->duty=s->start_duty[sign_index];
    return s->duty;
}
#endif
