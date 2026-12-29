#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool     active;
    bool     inside;
    bool     masked;
    int16_t  x_mm;
    int16_t  y_mm;
    int16_t  speed_cms;
    uint16_t res_mm;
    uint16_t dist_mm;
    float    angle_deg;
} ld_target_t;

typedef struct {
    ld_target_t targets[3];
    uint8_t     active_count;
    uint8_t     inside_count;
    uint16_t    hz;
    uint32_t    frame_count;
    uint32_t    ovf_count;
    int64_t     last_frame_ms;
    bool        armed;
    bool        alarm_active;
} ld_snapshot_t;

void    ld2450_init(void);
void    ld2450_get_snapshot(ld_snapshot_t *out);
int64_t ld2450_last_frame_ms(void);
