#ifndef STAGE5M_MOTOR_DIAGNOSTICS_H
#define STAGE5M_MOTOR_DIAGNOSTICS_H
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    uint32_t seq, cmd_seq, dropped;
    uint32_t ring_dropped, event_dropped;
    int64_t t_us, dt_us, cmd_us;
    int32_t pos[2], delta[2], measured[2], requested[2], target[2];
    int32_t duty[2], filtered_mcps[2], integral_m[2], feedforward[2];
    unsigned stop_reason;
    int32_t error_mc[2], mode[2], direction[2];
} stage5m_diagnostic_t;

static inline int stage5m_format_diagnostic(char *buffer, size_t capacity,
                                           const stage5m_diagnostic_t *s)
{
    int n = snprintf(buffer, capacity,
        "DIAG {\"v\":1,\"seq\":%" PRIu32 ",\"t_us\":%" PRId64 ",\"dt_us\":%" PRId64
        ",\"cmd_seq\":%" PRIu32 ",\"cmd_us\":%" PRId64
        ",\"pos\":[%" PRId32 ",%" PRId32 "],\"delta\":[%" PRId32 ",%" PRId32 "]"
        ",\"measured\":[%" PRId32 ",%" PRId32 "],\"requested\":[%" PRId32 ",%" PRId32 "]"
        ",\"target\":[%" PRId32 ",%" PRId32 "],\"duty\":[%" PRId32 ",%" PRId32 "]"
        ",\"filtered_mcps\":[%" PRId32 ",%" PRId32 "],\"integral_m\":[%" PRId32 ",%" PRId32 "]"
        ",\"ff\":[%" PRId32 ",%" PRId32 "],\"stop\":%u,\"dropped\":%" PRIu32
        ",\"ring_dropped\":%" PRIu32 ",\"event_dropped\":%" PRIu32
        ",\"error_mc\":[%" PRId32 ",%" PRId32 "],\"mode\":[%" PRId32 ",%" PRId32
        "],\"direction\":[%" PRId32 ",%" PRId32 "]}\n",
        s->seq, s->t_us, s->dt_us, s->cmd_seq, s->cmd_us,
        s->pos[0], s->pos[1], s->delta[0], s->delta[1],
        s->measured[0], s->measured[1], s->requested[0], s->requested[1],
        s->target[0], s->target[1], s->duty[0], s->duty[1],
        s->filtered_mcps[0], s->filtered_mcps[1], s->integral_m[0], s->integral_m[1],
        s->feedforward[0], s->feedforward[1], s->stop_reason, s->dropped, s->ring_dropped, s->event_dropped,
        s->error_mc[0],s->error_mc[1],s->mode[0],s->mode[1],s->direction[0],s->direction[1]);
    return n > 0 && (size_t)n < capacity ? n : -1;
}
#endif
