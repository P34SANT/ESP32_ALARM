#include "alarm_fsm.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "sys_storage.h"
#include "sys_supervisor.h"
#include "actuators.h"
#include "cam_spi.h"

typedef enum {
    MSG_SENSOR = 1,
    MSG_ARM,
    MSG_DISARM,
    MSG_RESET,
} fsm_msg_type_t;

typedef struct {
    fsm_msg_type_t type;
    sensor_event_t sev;
    char           actor[20];
} fsm_msg_t;

static QueueHandle_t         s_q = NULL;
static volatile fsm_state_t  s_state = FSM_DISARMED;
static fsm_alert_cb_t        s_alert_cb = NULL;

const char *alarm_fsm_state_name(fsm_state_t st)
{
    switch (st) {
        case FSM_DISARMED:      return "DISARMED";
        case FSM_EXIT_DELAY:    return "EXIT_DELAY";
        case FSM_ARMED:         return "ARMED";
        case FSM_PRE_ALARM:     return "PRE_ALARM";
        case FSM_ALARM_LATCHED: return "ALARM";
        default:                return "UNKNOWN";
    }
}

fsm_state_t alarm_fsm_get_state(void)
{
    return s_state;
}

void alarm_fsm_set_alert_cb(fsm_alert_cb_t cb)
{
    s_alert_cb = cb;
}

void alarm_fsm_post_sensor(const sensor_event_t *ev)
{
    if (!s_q || !ev) return;
    fsm_msg_t m = { .type = MSG_SENSOR, .sev = *ev };
    /* Drop oldest-style non-blocking so radar task never stalls */
    xQueueSend(s_q, &m, 0);
}

static void post_ctrl(fsm_msg_type_t t, const char *actor)
{
    if (!s_q) return;
    fsm_msg_t m;
    memset(&m, 0, sizeof(m));
    m.type = t;
    if (actor) strlcpy(m.actor, actor, sizeof(m.actor));
    xQueueSend(s_q, &m, pdMS_TO_TICKS(100));
}

void alarm_fsm_arm(const char *actor)    { post_ctrl(MSG_ARM, actor); }
void alarm_fsm_disarm(const char *actor) { post_ctrl(MSG_DISARM, actor); }
void alarm_fsm_reset(const char *actor)  { post_ctrl(MSG_RESET, actor); }

static void trigger_alarm(const sec_config_t *cfg, const sensor_event_t *ev,
                          int64_t now_ms, int64_t *last_alert_ms)
{
    s_state = FSM_ALARM_LATCHED;
    char msg[36];
    snprintf(msg, sizeof(msg), "src=%u n=%u (%d,%d)",
             (unsigned)ev->src, (unsigned)ev->inside_count, (int)ev->x_mm, (int)ev->y_mm);
    evlog_append(EV_INTRUSION, ev->x_mm, ev->y_mm, msg);

    if (cfg->auto_lamp) actuators_set_lamp(true, cfg->lamp_alarm_s);
    if (cfg->auto_buzzer) actuators_set_buzzer(BUZ_ALARM_TONE);
    if (cfg->auto_siren) actuators_set_siren(true, cfg->siren_max_s);
    cam_spi_sync_led_state();

    int64_t cd_ms = (int64_t)cfg->alert_cooldown_s * 1000LL;
    if ((now_ms - *last_alert_ms) >= cd_ms) {
        *last_alert_ms = now_ms;
        if (s_alert_cb) {
            fsm_alert_info_t info = {
                .x_mm = ev->x_mm,
                .y_mm = ev->y_mm,
                .inside_count = ev->inside_count,
                .src = (uint8_t)ev->src,
                .confidence = ev->confidence,
            };
            s_alert_cb(&info);
        }
    }
}

static void alarm_fsm_task(void *arg)
{
    (void)arg;
    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);
    s_state = cfg.armed ? FSM_ARMED : FSM_DISARMED;

    int64_t exit_done_ms = 0;
    int64_t breach_since_ms = 0;
    int64_t entry_done_ms = 0;
    int64_t latch_until_ms = 0;
    int64_t last_alert_ms = -1000000000LL;
    int64_t last_ai_ms = 0;
    sensor_event_t last_ev;
    memset(&last_ev, 0, sizeof(last_ev));

    fsm_msg_t msg;
    while (1) {
        sup_kick(SUP_FSM);
        bool got = (xQueueReceive(s_q, &msg, pdMS_TO_TICKS(150)) == pdTRUE);
        int64_t now_ms = esp_timer_get_time() / 1000LL;
        sec_cfg_get_copy(&cfg);

        if (got) {
            if (msg.type == MSG_ARM) {
                cfg.armed = true;
                sec_cfg_set_and_save(&cfg);
                breach_since_ms = 0;
                entry_done_ms = 0;
                evlog_append(EV_ARM, (int16_t)cfg.exit_delay_s, 0, msg.actor);
                if (cfg.exit_delay_s > 0) {
                    s_state = FSM_EXIT_DELAY;
                    exit_done_ms = now_ms + (int64_t)cfg.exit_delay_s * 1000LL;
                    actuators_set_buzzer(BUZ_EXIT_TICK);
                } else {
                    s_state = FSM_ARMED;
                    actuators_set_buzzer(BUZ_ARM_CHIRP);
                }
                cam_spi_sync_led_state();
            } else if (msg.type == MSG_DISARM) {
                cfg.armed = false;
                sec_cfg_set_and_save(&cfg);
                s_state = FSM_DISARMED;
                breach_since_ms = 0;
                entry_done_ms = 0;
                latch_until_ms = 0;
                actuators_all_alarm_off();
                actuators_set_buzzer(BUZ_DISARM_CHIRP);
                cam_spi_sync_led_state();
                evlog_append(EV_DISARM, 0, 0, msg.actor);
            } else if (msg.type == MSG_RESET) {
                breach_since_ms = 0;
                entry_done_ms = 0;
                latch_until_ms = 0;
                actuators_all_alarm_off();
                s_state = cfg.armed ? FSM_ARMED : FSM_DISARMED;
                cam_spi_sync_led_state();
                evlog_append(EV_ALARM_RESET, 0, 0, msg.actor);
            } else if (msg.type == MSG_SENSOR) {
                if (msg.sev.src == SENSOR_SRC_CAM_AI && msg.sev.confidence >= 60) {
                    last_ai_ms = now_ms;
                }
                bool breach = false;
                if (msg.sev.src == SENSOR_SRC_LD2450 && msg.sev.inside_count > 0) {
                    if (cfg.fusion_mode == FUSION_RADAR_ONLY) {
                        breach = true;
                    } else if (cfg.fusion_mode == FUSION_RADAR_AND_AI ||
                               cfg.fusion_mode == FUSION_RADAR_FAST_AI_CONFIRM) {
                        /* Future AI hook: require recent ESP32-CAM person detection confirmation */
                        breach = ((now_ms - last_ai_ms) < 5000);
                    }
                    last_ev = msg.sev;
                } else if (msg.sev.src == SENSOR_SRC_TAMPER) {
                    /* Tamper triggers even while disarmed (logged & notified) */
                    trigger_alarm(&cfg, &msg.sev, now_ms, &last_alert_ms);
                    latch_until_ms = now_ms + (int64_t)cfg.latch_ms;
                    continue;
                } else if (msg.sev.src == SENSOR_SRC_DOOR && s_state == FSM_ARMED) {
                    breach = true;
                    last_ev = msg.sev;
                }

                if (s_state == FSM_ARMED) {
                    if (breach) {
                        if (breach_since_ms == 0) breach_since_ms = now_ms;
                        if ((now_ms - breach_since_ms) >= (int64_t)cfg.hold_ms) {
                            if (cfg.entry_delay_s > 0) {
                                s_state = FSM_PRE_ALARM;
                                entry_done_ms = now_ms + (int64_t)cfg.entry_delay_s * 1000LL;
                                actuators_set_buzzer(BUZ_ENTRY_WARN);
                            } else {
                                trigger_alarm(&cfg, &last_ev, now_ms, &last_alert_ms);
                                latch_until_ms = now_ms + (int64_t)cfg.latch_ms;
                            }
                        }
                    } else {
                        breach_since_ms = 0;
                    }
                } else if (s_state == FSM_ALARM_LATCHED && breach) {
                    latch_until_ms = now_ms + (int64_t)cfg.latch_ms;
                }
            }
        }

        /* Timer-driven state transitions */
        if (s_state == FSM_EXIT_DELAY && now_ms >= exit_done_ms) {
            s_state = FSM_ARMED;
            actuators_set_buzzer(BUZ_ARM_CHIRP);
            cam_spi_sync_led_state();
        } else if (s_state == FSM_PRE_ALARM && now_ms >= entry_done_ms) {
            trigger_alarm(&cfg, &last_ev, now_ms, &last_alert_ms);
            latch_until_ms = now_ms + (int64_t)cfg.latch_ms;
        } else if (s_state == FSM_ALARM_LATCHED && now_ms >= latch_until_ms) {
            actuators_all_alarm_off();
            s_state = cfg.armed ? FSM_ARMED : FSM_DISARMED;
            cam_spi_sync_led_state();
            breach_since_ms = 0;
        }
    }
}

void alarm_fsm_init(void)
{
    s_q = xQueueCreate(16, sizeof(fsm_msg_t));
    xTaskCreatePinnedToCore(alarm_fsm_task, "alarm_fsm", 4096, NULL, 5, NULL, 1);
}
