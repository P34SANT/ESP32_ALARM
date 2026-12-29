#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "sys_storage.h"

typedef enum {
    CMD_ACT_REPLY_TEXT = 0,
    CMD_ACT_SEND_RADAR_PNG,
    CMD_ACT_SEND_CAM_PHOTO,
    CMD_ACT_SEND_CAM_FLASH,
    CMD_ACT_SEND_PRE_PHOTO,
    CMD_ACT_LIVE_START,
    CMD_ACT_LIVE_STOP,
    CMD_ACT_REBOOT,
} cmd_action_t;

typedef enum {
    KB_NONE = 0,
    KB_MAIN = 1,
    KB_SETTINGS = 2,
    KB_LIVE = 3,
} bale_kb_t;

typedef struct {
    cmd_action_t action;
    bale_kb_t    kb;
    char         text[768];
} cmd_reply_t;

/* Shared command processor for SMS, Bale (including one-tap buttons), and serial CLI. */
bool cmd_dispatch_exec(const char *src_tag,
                       const admin_entry_t *admin,
                       const char *raw_cmd,
                       bool compact_sms,
                       cmd_reply_t *out);
