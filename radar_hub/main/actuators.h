#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "sys_storage.h"

typedef enum {
    BUZ_OFF = 0,
    BUZ_ARM_CHIRP,
    BUZ_DISARM_CHIRP,
    BUZ_EXIT_TICK,
    BUZ_ENTRY_WARN,
    BUZ_ALARM_TONE,
    BUZ_FAULT_CHIRP,
} buzzer_mode_t;

void actuators_init(void);
void actuators_apply_polarity(const sec_config_t *cfg);

/* duration_s == 0 stays ON until manually turned OFF. >0 auto-turns OFF via esp_timer. */
void actuators_set_lamp(bool on, uint32_t duration_s);

/* Hard safety cutoff: siren duration is always clamped to [1, min(cfg.siren_max_s, 300)] s. */
void actuators_set_siren(bool on, uint32_t duration_s);

void actuators_set_buzzer(buzzer_mode_t mode);
void actuators_all_alarm_off(void);
void actuators_get_state(bool *out_lamp_on, bool *out_siren_on, buzzer_mode_t *out_buz);
