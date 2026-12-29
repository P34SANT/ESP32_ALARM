#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SENSOR_SRC_LD2450 = 1,
    SENSOR_SRC_CAM_AI = 2, /* Future ESP32-CAM on-device person detector */
    SENSOR_SRC_DOOR   = 3, /* Future GPIO36 magnetic reed switch */
    SENSOR_SRC_TAMPER = 4, /* Future GPIO39 enclosure tamper switch */
} sensor_src_t;

typedef struct {
    sensor_src_t src;
    uint8_t      confidence;   /* 0..100 */
    uint8_t      inside_count;
    int16_t      x_mm;
    int16_t      y_mm;
    int16_t      speed_cms;
    int64_t      ts_ms;
} sensor_event_t;

typedef enum {
    FSM_DISARMED = 0,
    FSM_EXIT_DELAY,
    FSM_ARMED,
    FSM_PRE_ALARM,
    FSM_ALARM_LATCHED,
} fsm_state_t;

typedef struct {
    int16_t  x_mm;
    int16_t  y_mm;
    uint8_t  inside_count;
    uint8_t  src;
    uint8_t  confidence;
} fsm_alert_info_t;

typedef void (*fsm_alert_cb_t)(const fsm_alert_info_t *info);

void        alarm_fsm_init(void);
void        alarm_fsm_set_alert_cb(fsm_alert_cb_t cb);
void        alarm_fsm_post_sensor(const sensor_event_t *ev);
void        alarm_fsm_arm(const char *actor);
void        alarm_fsm_disarm(const char *actor);
void        alarm_fsm_reset(const char *actor);
fsm_state_t alarm_fsm_get_state(void);
const char *alarm_fsm_state_name(fsm_state_t st);
