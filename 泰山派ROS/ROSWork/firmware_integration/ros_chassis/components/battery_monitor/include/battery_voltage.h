#pragma once
#include <inttypes.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct {
    uint32_t seq, errors;
    int64_t t_us;
    int raw, adc_mv, input_mv, min_input_mv, reset_reason;
    bool valid, calibrated, saturated;
} battery_voltage_t;

static inline int battery_divider_input_mv(int adc_mv, uint32_t top_ohms, uint32_t bottom_ohms)
{
    if (adc_mv<0 || bottom_ohms==0) return -1;
    int64_t value=(int64_t)adc_mv*((int64_t)top_ohms+bottom_ohms)/bottom_ohms;
    return value<=INT_MAX ? (int)value : -1;
}

static inline int battery_format_voltage(char *buffer, size_t capacity, const battery_voltage_t *s)
{
    int length=snprintf(buffer,capacity,
        "BATTERY {\"v\":1,\"seq\":%" PRIu32 ",\"t_us\":%" PRId64
        ",\"raw\":%d,\"adc_mv\":%d,\"input_mv\":%d,\"min_input_mv\":%d"
        ",\"valid\":%u,\"calibrated\":%u,\"saturated\":%u,\"errors\":%" PRIu32
        ",\"reset_reason\":%d}\n",
        s->seq,s->t_us,s->raw,s->adc_mv,s->input_mv,s->min_input_mv,
        (unsigned)s->valid,(unsigned)s->calibrated,(unsigned)s->saturated,s->errors,s->reset_reason);
    return length>0 && (size_t)length<capacity ? length : -1;
}
