#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "alarm_fsm.h"

typedef struct {
    bool     online;
    int      vbat_mv;
    int      csq;
    bool     cpin_ready;
    int      creg_stat;
    bool     gprs_up;
    char     ip[20];
    bool     bale_online;
    bool     tls_ok;
    bool     boot_sent;
    bool     live_active;
    uint32_t live_edits;
    uint32_t fault_alerts_sent;
    char     bale_user[24];
    uint32_t sms_sent;
    uint32_t sms_blocked;
    uint32_t bale_blocked;
    uint32_t calls_out;
    uint32_t calls_in_ans;
    uint32_t calls_in_rej;
    char     state[24];
    char     last_err[48];
} modem_status_t;

void sim800_modem_init(void);
void sim800_modem_pause(void);
void sim800_modem_resume(void);
void sim800_modem_trigger_intrusion(const fsm_alert_info_t *info);
void sim800_modem_notify_fault(const char *key, const char *msg);
void sim800_modem_force_bale_test(void);
void sim800_modem_start_live_test(void);
void sim800_modem_stop_live(void);
void sim800_modem_get_status(modem_status_t *out);
bool sim800_modem_send_at(const char *cmd, char *resp, size_t resp_sz);
