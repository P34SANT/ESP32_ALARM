#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define SEC_MAX_ADMINS      8

/* Admin permission/alert bitmask */
#define ADM_F_ACTIVE        (1U << 0)
#define ADM_F_OWNER         (1U << 1)
#define ADM_F_CAN_CTRL      (1U << 2)
#define ADM_F_ALERT_SMS     (1U << 3)
#define ADM_F_ALERT_CALL    (1U << 4)
#define ADM_F_ALERT_BALE    (1U << 5)
#define ADM_F_CAN_ANSWER    (1U << 6)
#define ADM_F_ALL_OWNER     (0x7FU)
#define ADM_F_DEFAULT_ADMIN (ADM_F_ACTIVE | ADM_F_CAN_CTRL | ADM_F_ALERT_SMS | ADM_F_ALERT_CALL | ADM_F_ALERT_BALE | ADM_F_CAN_ANSWER)

/* Future AI sensor fusion modes */
enum {
    FUSION_RADAR_ONLY = 0,
    FUSION_RADAR_AND_AI = 1,
    FUSION_RADAR_FAST_AI_CONFIRM = 2,
};

/* Boot notification modes & channels */
enum {
    BOOT_OFF = 0,
    BOOT_ERR = 1,
    BOOT_ALL = 2,
};

enum {
    BOOT_CH_AUTO = 0,
    BOOT_CH_BALE = 1,
    BOOT_CH_SMS  = 2,
    BOOT_CH_BOTH = 3,
};

/* Raw flash circular event log types */
enum {
    EV_BOOT = 1,
    EV_ARM = 2,
    EV_DISARM = 3,
    EV_INTRUSION = 4,
    EV_ALARM_RESET = 5,
    EV_LAMP = 6,
    EV_SIREN = 7,
    EV_SMS_IN = 8,
    EV_SMS_OUT = 9,
    EV_SMS_BLK = 10,
    EV_BALE_BLK = 11,
    EV_CALL_OUT = 12,
    EV_CALL_IN_ANS = 13,
    EV_CALL_IN_REJ = 14,
    EV_FAULT = 15,
    EV_RECOVERY = 16,
    EV_CFG_SAVE = 17,
    EV_HEARTBEAT = 18,
};

typedef struct {
    char     name[16];
    char     phone[20];
    char     bale_user[24];
    int64_t  bale_id;
    uint8_t  flags;
    uint8_t  call_priority; /* 1..8 (lower called first; 0 = do not call) */
    uint8_t  reserved[2];
} admin_entry_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t seq;

    /* Room wall zone & false-alarm filter (mm) */
    int32_t  zone_xmin_mm;
    int32_t  zone_xmax_mm;
    int32_t  zone_ymin_mm;
    int32_t  zone_ymax_mm;
    bool     mask_enabled;
    int32_t  mask_xmin_mm;
    int32_t  mask_xmax_mm;
    int32_t  mask_ymin_mm;
    int32_t  mask_ymax_mm;
    int16_t  min_speed_cms;
    uint32_t hold_ms;
    uint32_t latch_ms;
    uint16_t exit_delay_s;
    uint16_t entry_delay_s;

    /* Alarm & actuator policy */
    bool     armed;
    bool     auto_lamp;
    bool     auto_buzzer;
    bool     auto_siren;        /* DEFAULT false: never auto-fire loud siren */
    bool     auto_call;
    bool     auto_sms;
    bool     auto_bale;
    bool     auto_answer;       /* DEFAULT false: future SIM800C mic auto-answer */
    bool     lamp_active_low;
    bool     siren_active_low;
    uint16_t siren_max_s;
    uint16_t lamp_alarm_s;
    uint16_t call_ring_s;
    uint16_t alert_cooldown_s;
    uint16_t heartbeat_hours;
    uint8_t  fusion_mode;
    uint8_t  boot_mode;         /* BOOT_OFF / BOOT_ERR / BOOT_ALL */
    uint8_t  boot_ch;           /* BOOT_CH_AUTO / BALE / SMS / BOTH */
    bool     cam_led_en;        /* ESP32-CAM red status LED (GPIO33, no flashlight) */

    /* v5: Daily IRST schedule (OFF by default), fault alerts, pre-trigger ring photo */
    bool     sched_en;
    uint16_t sched_arm_min;     /* Minutes after midnight IRST (default 23:00 = 1380) */
    uint16_t sched_disarm_min;  /* Minutes after midnight IRST (default 07:00 = 420) */
    bool     fault_alerts;
    bool     pre_photo_en;

    /* Irancell 2G GPRS + Bale Bot */
    char     apn[32];
    bool     bale_enabled;
    char     bale_token[80];

    /* Multi-admin & call escalation table */
    admin_entry_t admins[SEC_MAX_ADMINS];

    uint32_t crc32;
} sec_config_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;     /* 0x45564C31 */
    uint32_t seq;
    uint32_t ts_unix;
    uint32_t uptime_s;
    uint8_t  type;
    uint8_t  flags;
    int16_t  arg1;
    int16_t  arg2;
    uint16_t pad;
    char     text[36];
    uint32_t crc32;
} evlog_rec_t;

_Static_assert(sizeof(evlog_rec_t) == 64, "evlog_rec_t must be 64 bytes");
_Static_assert(sizeof(sec_config_t) <= 4096, "sec_config_t must fit in one 4KB sector");

esp_err_t sec_storage_init(void);
void      sec_cfg_defaults(sec_config_t *cfg);
esp_err_t sec_cfg_load(void);
esp_err_t sec_cfg_save(void);
void      sec_cfg_get_copy(sec_config_t *out);
esp_err_t sec_cfg_set_and_save(const sec_config_t *next);
int       sec_cfg_active_slot(void);
uint32_t  sec_cfg_seq(void);

/* Thread-safe admin & call-list helpers */
bool sec_cfg_phone_match(const char *a, const char *b);
bool sec_cfg_find_by_phone(const char *phone, admin_entry_t *out, int *out_idx);
bool sec_cfg_find_by_bale(int64_t bale_id, const char *username, admin_entry_t *out, int *out_idx);
bool sec_cfg_get_owner(admin_entry_t *out);
bool sec_cfg_add_admin(const char *name, const char *phone, const char *bale_user,
                       int64_t bale_id, uint8_t flags, uint8_t call_prio, char *err, size_t err_sz);
bool sec_cfg_remove_admin(const char *identifier, char *err, size_t err_sz);
bool sec_cfg_set_call_list(const char *const *phones, int count, char *err, size_t err_sz);

/* Raw flash circular event log (no LittleFS) */
esp_err_t   evlog_init(void);
void        evlog_append(uint8_t type, int16_t arg1, int16_t arg2, const char *text);
int         evlog_read_recent(evlog_rec_t *out, int max_n);
void        evlog_get_stats(uint32_t *out_used, uint32_t *out_cap, uint32_t *out_kb, uint32_t *out_last_seq);
const char *evlog_type_name(uint8_t type);
