#include "cmd_dispatch.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "esp_system.h"
#include "sys_rtc.h"
#include "actuators.h"
#include "alarm_fsm.h"
#include "ld2450.h"
#include "cam_spi.h"

static bool is_on_word(const char *s)
{
    return strcasecmp(s, "on") == 0 || strcmp(s, "1") == 0 || strcasecmp(s, "true") == 0;
}

static bool is_off_word(const char *s)
{
    return strcasecmp(s, "off") == 0 || strcmp(s, "0") == 0 || strcasecmp(s, "false") == 0;
}

static const char *boot_mode_name(uint8_t m)
{
    if (m == BOOT_OFF) return "OFF";
    if (m == BOOT_ERR) return "ERR";
    return "ALL";
}

static const char *boot_ch_name(uint8_t c)
{
    if (c == BOOT_CH_BALE) return "BALE";
    if (c == BOOT_CH_SMS)  return "SMS";
    if (c == BOOT_CH_BOTH) return "BOTH";
    return "AUTO";
}

static void fmt_actor(char *dst, size_t dst_sz, const char *src, const admin_entry_t *adm)
{
    snprintf(dst, dst_sz, "%s:%s", src ? src : "SYS", (adm && adm->name[0]) ? adm->name : "?");
}

static void fmt_status(bool compact_sms, cmd_reply_t *out)
{
    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);
    ld_snapshot_t ls;
    ld2450_get_snapshot(&ls);
    bool lamp = false, siren = false;
    buzzer_mode_t buz = BUZ_OFF;
    actuators_get_state(&lamp, &siren, &buz);
    bool cam_ok = false;
    uint32_t cam_up = 0;
    bool cam_on = cam_spi_ping(&cam_ok, &cam_up);
    cam_vision_t vis;
    cam_spi_get_cached_vision(&vis);
    char tstr[24];
    sys_rtc_fmt((uint32_t)sys_rtc_now_unix(), 0, tstr, sizeof(tstr));

    if (compact_sms) {
        snprintf(out->text, sizeof(out->text),
            "%s %s(%s) LD:%uHz IN:%u CAM:%s/R%u L:%d S:%d Sch:%d",
            alarm_fsm_state_name(alarm_fsm_get_state()),
            tstr, sys_rtc_time_src(),
            (unsigned)ls.hz, (unsigned)ls.inside_count,
            cam_on ? (cam_ok ? "OK" : "ER") : "NO", (unsigned)vis.ring_count,
            lamp ? 1 : 0, siren ? 1 : 0, cfg.sched_en ? 1 : 0);
        out->text[155] = '\0';
        return;
    }

    uint32_t ev_used = 0, ev_cap = 0, ev_kb = 0, ev_seq = 0;
    evlog_get_stats(&ev_used, &ev_cap, &ev_kb, &ev_seq);
    rtc_boot_info_t bi;
    sys_rtc_get_boot_info(&bi);

    snprintf(out->text, sizeof(out->text),
        "ESP_RADAR v3.2 (2G Only, No WiFi/BT)\n"
        "State: %s | IRST: %s (%s)\n"
        "Boots: %lu (%s) | Heap: %luB\n"
        "LD2450: %uHz | %u inside / %u active | T1:(%d,%d)mm\n"
        "CAM: %s | Ring:%u | Vis L:%u C:%u R:%u | Y:%u%s%s\n"
        "RedLED: %s | Lamp: %s | Siren: %s\n"
        "Auto: Lamp=%d Buz=%d Siren=%d Call=%d SMS=%d Bale=%d Ans=%d\n"
        "Sched: %s (%02u:%02u->%02u:%02u) | Faults:%d | Pre:%d\n"
        "Boot: %s via %s | Fusion:%u | Log:%lu/%lu",
        alarm_fsm_state_name(alarm_fsm_get_state()),
        tstr, sys_rtc_time_src(),
        (unsigned long)bi.boot_count, sys_rtc_reset_name(bi.last_reset_reason),
        (unsigned long)esp_get_free_heap_size(),
        (unsigned)ls.hz, (unsigned)ls.inside_count, (unsigned)ls.active_count,
        (int)ls.targets[0].x_mm, (int)ls.targets[0].y_mm,
        cam_on ? (cam_ok ? "OK" : "ERR") : "OFF",
        (unsigned)vis.ring_count,
        (unsigned)vis.vis_left, (unsigned)vis.vis_center, (unsigned)vis.vis_right,
        (unsigned)vis.luma_mean, vis.dark_flag ? " DARK" : "", vis.tamper_flag ? " TAMPER!" : "",
        cfg.cam_led_en ? "ON" : "OFF",
        lamp ? "ON" : "OFF", siren ? "ON" : "OFF",
        cfg.auto_lamp, cfg.auto_buzzer, cfg.auto_siren,
        cfg.auto_call, cfg.auto_sms, cfg.auto_bale, cfg.auto_answer,
        cfg.sched_en ? "ON" : "OFF",
        cfg.sched_arm_min / 60, cfg.sched_arm_min % 60,
        cfg.sched_disarm_min / 60, cfg.sched_disarm_min % 60,
        cfg.fault_alerts ? 1 : 0, cfg.pre_photo_en ? 1 : 0,
        boot_mode_name(cfg.boot_mode), boot_ch_name(cfg.boot_ch),
        (unsigned)cfg.fusion_mode,
        (unsigned long)ev_used, (unsigned long)ev_cap);
}

static void fmt_settings(const sec_config_t *cfg, bool compact_sms, cmd_reply_t *out)
{
    if (compact_sms) {
        snprintf(out->text, sizeof(out->text),
            "L:%d B:%d S:%d C:%d M:%d G:%d Ans:%d LED:%d Boot:%s/%s HB:%uh",
            cfg->auto_lamp, cfg->auto_buzzer, cfg->auto_siren,
            cfg->auto_call, cfg->auto_sms, cfg->auto_bale,
            cfg->auto_answer, cfg->cam_led_en,
            boot_mode_name(cfg->boot_mode), boot_ch_name(cfg->boot_ch),
            cfg->heartbeat_hours);
        out->text[155] = '\0';
        return;
    }
    snprintf(out->text, sizeof(out->text),
        "Settings (slot %c #%lu):\n"
        "siren: %s (max %us) | lamp: %s | buzzer: %s\n"
        "call: %s (%us) | sms: %s | bale: %s | answer: %s\n"
        "camled: %s | faults: %s | prephoto: %s\n"
        "sched: %s (%02u:%02u->%02u:%02u) | fusion: %s\n"
        "boot: %s | bootch: %s | hb: %uh | apn: %s\n"
        "zone: [%.2f,%.2f]x[%.2f,%.2f]m | mask: %s",
        sec_cfg_active_slot() ? 'B' : 'A', (unsigned long)sec_cfg_seq(),
        cfg->auto_siren ? "ON" : "OFF", cfg->siren_max_s,
        cfg->auto_lamp ? "ON" : "OFF", cfg->auto_buzzer ? "ON" : "OFF",
        cfg->auto_call ? "ON" : "OFF", cfg->call_ring_s,
        cfg->auto_sms ? "ON" : "OFF", cfg->auto_bale ? "ON" : "OFF",
        cfg->auto_answer ? "ON" : "OFF",
        cfg->cam_led_en ? "ON" : "OFF",
        cfg->fault_alerts ? "ON" : "OFF", cfg->pre_photo_en ? "ON" : "OFF",
        cfg->sched_en ? "ON" : "OFF",
        cfg->sched_arm_min / 60, cfg->sched_arm_min % 60,
        cfg->sched_disarm_min / 60, cfg->sched_disarm_min % 60,
        cfg->fusion_mode == FUSION_RADAR_ONLY ? "radar" : "verify",
        boot_mode_name(cfg->boot_mode), boot_ch_name(cfg->boot_ch),
        cfg->heartbeat_hours, cfg->apn,
        (double)cfg->zone_xmin_mm / 1000.0, (double)cfg->zone_xmax_mm / 1000.0,
        (double)cfg->zone_ymin_mm / 1000.0, (double)cfg->zone_ymax_mm / 1000.0,
        cfg->mask_enabled ? "ON" : "OFF");
}

static void toggle_bool_setting(const char *label, bool *field, sec_config_t *cfg,
                                const char *ev_key, bool sync_led, cmd_reply_t *out)
{
    bool old_v = *field;
    *field = !old_v;
    sec_cfg_set_and_save(cfg);
    if (sync_led) cam_spi_sync_led_state();
    evlog_append(EV_CFG_SAVE, *field ? 1 : 0, 0, ev_key);
    snprintf(out->text, sizeof(out->text), "%s: %s -> %s (saved #%lu)",
             label, old_v ? "ON" : "OFF", *field ? "ON" : "OFF",
             (unsigned long)sec_cfg_seq());
    out->kb = KB_SETTINGS;
}

static bool handle_set(const char *args, bool compact_sms, cmd_reply_t *out)
{
    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);
    if (!args || !args[0]) {
        fmt_settings(&cfg, compact_sms, out);
        if (!compact_sms) out->kb = KB_SETTINGS;
        return true;
    }
    char key[20] = "";
    const char *p = args;
    size_t ki = 0;
    while (*p && !isspace((unsigned char)*p) && ki + 1 < sizeof(key)) key[ki++] = *p++;
    key[ki] = '\0';
    while (*p && isspace((unsigned char)*p)) p++;
    const char *val = p;

    if (strcasecmp(key, "siren") == 0 || strcasecmp(key, "lamp") == 0 ||
        strcasecmp(key, "buzzer") == 0 || strcasecmp(key, "buz") == 0 ||
        strcasecmp(key, "answer") == 0 || strcasecmp(key, "ans") == 0 ||
        strcasecmp(key, "call") == 0 || strcasecmp(key, "sms") == 0 ||
        strcasecmp(key, "bale") == 0 || strcasecmp(key, "camled") == 0 ||
        strcasecmp(key, "faults") == 0 || strcasecmp(key, "prephoto") == 0 ||
        strcasecmp(key, "lamppol") == 0 || strcasecmp(key, "sirenpol") == 0) {
        if (!is_on_word(val) && !is_off_word(val)) {
            snprintf(out->text, sizeof(out->text), "Usage: SET %s on|off", key);
            return true;
        }
        bool nv = is_on_word(val);
        bool ov = false;
        if (strcasecmp(key, "siren") == 0) { ov = cfg.auto_siren; cfg.auto_siren = nv; }
        else if (strcasecmp(key, "lamp") == 0) { ov = cfg.auto_lamp; cfg.auto_lamp = nv; }
        else if (strcasecmp(key, "buzzer") == 0 || strcasecmp(key, "buz") == 0) { ov = cfg.auto_buzzer; cfg.auto_buzzer = nv; }
        else if (strcasecmp(key, "answer") == 0 || strcasecmp(key, "ans") == 0) { ov = cfg.auto_answer; cfg.auto_answer = nv; }
        else if (strcasecmp(key, "call") == 0) { ov = cfg.auto_call; cfg.auto_call = nv; }
        else if (strcasecmp(key, "sms") == 0) { ov = cfg.auto_sms; cfg.auto_sms = nv; }
        else if (strcasecmp(key, "bale") == 0) { ov = cfg.auto_bale; cfg.auto_bale = nv; }
        else if (strcasecmp(key, "camled") == 0) { ov = cfg.cam_led_en; cfg.cam_led_en = nv; }
        else if (strcasecmp(key, "faults") == 0) { ov = cfg.fault_alerts; cfg.fault_alerts = nv; }
        else if (strcasecmp(key, "prephoto") == 0) { ov = cfg.pre_photo_en; cfg.pre_photo_en = nv; }
        else if (strcasecmp(key, "lamppol") == 0) { ov = cfg.lamp_active_low; cfg.lamp_active_low = nv; }
        else if (strcasecmp(key, "sirenpol") == 0) { ov = cfg.siren_active_low; cfg.siren_active_low = nv; }

        sec_cfg_set_and_save(&cfg);
        if (strcasecmp(key, "camled") == 0) cam_spi_sync_led_state();
        if (strcasecmp(key, "lamppol") == 0 || strcasecmp(key, "sirenpol") == 0) actuators_apply_polarity(&cfg);
        evlog_append(EV_CFG_SAVE, nv ? 1 : 0, 0, key);
        snprintf(out->text, sizeof(out->text), "%s: %s -> %s (saved #%lu)",
                 key, ov ? "ON" : "OFF", nv ? "ON" : "OFF", (unsigned long)sec_cfg_seq());
        return true;
    }

    if (strcasecmp(key, "sched") == 0) {
        int h1 = 0, m1 = 0, h2 = 0, m2 = 0;
        if (is_on_word(val)) {
            cfg.sched_en = true;
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, 1, 0, "sched");
        } else if (is_off_word(val)) {
            cfg.sched_en = false;
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, 0, 0, "sched");
        } else if (sscanf(val, "%d:%d %d:%d", &h1, &m1, &h2, &m2) == 4 &&
                   h1 >= 0 && h1 <= 23 && m1 >= 0 && m1 <= 59 &&
                   h2 >= 0 && h2 <= 23 && m2 >= 0 && m2 <= 59) {
            cfg.sched_arm_min = (uint16_t)(h1 * 60 + m1);
            cfg.sched_disarm_min = (uint16_t)(h2 * 60 + m2);
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, (int16_t)cfg.sched_arm_min, (int16_t)cfg.sched_disarm_min, "sched_tm");
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET sched on|off OR HH:MM HH:MM");
            return true;
        }
        snprintf(out->text, sizeof(out->text), "sched: %s (%02u:%02u -> %02u:%02u IRST, saved #%lu)",
                 cfg.sched_en ? "ON" : "OFF",
                 cfg.sched_arm_min / 60, cfg.sched_arm_min % 60,
                 cfg.sched_disarm_min / 60, cfg.sched_disarm_min % 60,
                 (unsigned long)sec_cfg_seq());
        return true;
    }

    if (strcasecmp(key, "fusion") == 0) {
        if (strcasecmp(val, "radar") == 0) cfg.fusion_mode = FUSION_RADAR_ONLY;
        else if (strcasecmp(val, "verify") == 0 || strcasecmp(val, "ai") == 0) cfg.fusion_mode = FUSION_RADAR_AND_AI;
        else { snprintf(out->text, sizeof(out->text), "Usage: SET fusion radar|verify"); return true; }
        sec_cfg_set_and_save(&cfg);
        evlog_append(EV_CFG_SAVE, cfg.fusion_mode, 0, "fusion");
        snprintf(out->text, sizeof(out->text), "fusion: %s (saved #%lu)",
                 cfg.fusion_mode == FUSION_RADAR_ONLY ? "radar" : "verify",
                 (unsigned long)sec_cfg_seq());
        return true;
    }

    if (strcasecmp(key, "boot") == 0) {
        uint8_t ov = cfg.boot_mode;
        if (strcasecmp(val, "off") == 0) cfg.boot_mode = BOOT_OFF;
        else if (strcasecmp(val, "err") == 0) cfg.boot_mode = BOOT_ERR;
        else if (strcasecmp(val, "all") == 0) cfg.boot_mode = BOOT_ALL;
        else { snprintf(out->text, sizeof(out->text), "Usage: SET boot off|err|all"); return true; }
        sec_cfg_set_and_save(&cfg);
        evlog_append(EV_CFG_SAVE, cfg.boot_mode, 0, "boot_mode");
        snprintf(out->text, sizeof(out->text), "boot: %s -> %s (saved #%lu)",
                 boot_mode_name(ov), boot_mode_name(cfg.boot_mode), (unsigned long)sec_cfg_seq());
        return true;
    }

    if (strcasecmp(key, "bootch") == 0) {
        uint8_t ov = cfg.boot_ch;
        if (strcasecmp(val, "auto") == 0) cfg.boot_ch = BOOT_CH_AUTO;
        else if (strcasecmp(val, "bale") == 0) cfg.boot_ch = BOOT_CH_BALE;
        else if (strcasecmp(val, "sms") == 0) cfg.boot_ch = BOOT_CH_SMS;
        else if (strcasecmp(val, "both") == 0) cfg.boot_ch = BOOT_CH_BOTH;
        else { snprintf(out->text, sizeof(out->text), "Usage: SET bootch auto|bale|sms|both"); return true; }
        sec_cfg_set_and_save(&cfg);
        evlog_append(EV_CFG_SAVE, cfg.boot_ch, 0, "boot_ch");
        snprintf(out->text, sizeof(out->text), "bootch: %s -> %s (saved #%lu)",
                 boot_ch_name(ov), boot_ch_name(cfg.boot_ch), (unsigned long)sec_cfg_seq());
        return true;
    }

    if (strcasecmp(key, "zone") == 0) {
        double a, b, c, d;
        if (sscanf(val, "%lf %lf %lf %lf", &a, &b, &c, &d) == 4) {
            double mul = (fabs(a) <= 20.0 && fabs(b) <= 20.0 && fabs(c) <= 20.0 && fabs(d) <= 20.0) ? 1000.0 : 1.0;
            cfg.zone_xmin_mm = (int32_t)lround(a * mul);
            cfg.zone_xmax_mm = (int32_t)lround(b * mul);
            cfg.zone_ymin_mm = (int32_t)lround(c * mul);
            cfg.zone_ymax_mm = (int32_t)lround(d * mul);
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, 0, 0, "zone");
            snprintf(out->text, sizeof(out->text), "zone: [%.2f,%.2f]x[%.2f,%.2f]m (saved #%lu)",
                     (double)cfg.zone_xmin_mm / 1000.0, (double)cfg.zone_xmax_mm / 1000.0,
                     (double)cfg.zone_ymin_mm / 1000.0, (double)cfg.zone_ymax_mm / 1000.0,
                     (unsigned long)sec_cfg_seq());
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET zone -2.5 2.5 0.2 4.5");
        }
        return true;
    }

    if (strcasecmp(key, "mask") == 0) {
        double a, b, c, d;
        if (is_off_word(val)) {
            cfg.mask_enabled = false;
            sec_cfg_set_and_save(&cfg);
        } else if (is_on_word(val)) {
            cfg.mask_enabled = true;
            sec_cfg_set_and_save(&cfg);
        } else if (sscanf(val, "%lf %lf %lf %lf", &a, &b, &c, &d) == 4) {
            double mul = (fabs(a) <= 20.0 && fabs(b) <= 20.0 && fabs(c) <= 20.0 && fabs(d) <= 20.0) ? 1000.0 : 1.0;
            cfg.mask_xmin_mm = (int32_t)lround(a * mul);
            cfg.mask_xmax_mm = (int32_t)lround(b * mul);
            cfg.mask_ymin_mm = (int32_t)lround(c * mul);
            cfg.mask_ymax_mm = (int32_t)lround(d * mul);
            cfg.mask_enabled = true;
            sec_cfg_set_and_save(&cfg);
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET mask off | x0 x1 y0 y1");
            return true;
        }
        evlog_append(EV_CFG_SAVE, cfg.mask_enabled ? 1 : 0, 0, "mask");
        snprintf(out->text, sizeof(out->text), "mask: %s [%.2f,%.2f]x[%.2f,%.2f]m",
                 cfg.mask_enabled ? "ON" : "OFF",
                 (double)cfg.mask_xmin_mm / 1000.0, (double)cfg.mask_xmax_mm / 1000.0,
                 (double)cfg.mask_ymin_mm / 1000.0, (double)cfg.mask_ymax_mm / 1000.0);
        return true;
    }

    if (strcasecmp(key, "apn") == 0 && val[0]) {
        strlcpy(cfg.apn, val, sizeof(cfg.apn));
        sec_cfg_set_and_save(&cfg);
        evlog_append(EV_CFG_SAVE, 0, 0, cfg.apn);
        snprintf(out->text, sizeof(out->text), "apn: %s (saved #%lu)", cfg.apn, (unsigned long)sec_cfg_seq());
        return true;
    }

    if (strcasecmp(key, "delay") == 0) {
        unsigned int ex = 0, en = 0;
        if (sscanf(val, "%u %u", &ex, &en) == 2 && ex <= 180 && en <= 180) {
            cfg.exit_delay_s = (uint16_t)ex;
            cfg.entry_delay_s = (uint16_t)en;
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, (int16_t)ex, (int16_t)en, "delay");
            snprintf(out->text, sizeof(out->text), "delay: exit=%us entry=%us (saved #%lu)",
                     ex, en, (unsigned long)sec_cfg_seq());
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET delay <exit_s> <entry_s>");
        }
        return true;
    }

    if (strcasecmp(key, "hb") == 0) {
        int h = atoi(val);
        if (h >= 0 && h <= 168) {
            cfg.heartbeat_hours = (uint16_t)h;
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, (int16_t)h, 0, "hb_hours");
            snprintf(out->text, sizeof(out->text), "hb: %uh (saved #%lu)", h, (unsigned long)sec_cfg_seq());
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET hb 0..168 (hours)");
        }
        return true;
    }

    if (strcasecmp(key, "sirenmax") == 0) {
        int s = atoi(val);
        if (s >= 5 && s <= 300) {
            cfg.siren_max_s = (uint16_t)s;
            sec_cfg_set_and_save(&cfg);
            actuators_apply_polarity(&cfg);
            evlog_append(EV_CFG_SAVE, (int16_t)s, 0, "sirenmax");
            snprintf(out->text, sizeof(out->text), "sirenmax: %us (saved #%lu)", s, (unsigned long)sec_cfg_seq());
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET sirenmax 5..300");
        }
        return true;
    }

    if (strcasecmp(key, "ring") == 0) {
        int s = atoi(val);
        if (s >= 10 && s <= 60) {
            cfg.call_ring_s = (uint16_t)s;
            sec_cfg_set_and_save(&cfg);
            evlog_append(EV_CFG_SAVE, (int16_t)s, 0, "ring");
            snprintf(out->text, sizeof(out->text), "ring: %us (saved #%lu)", s, (unsigned long)sec_cfg_seq());
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET ring 10..60");
        }
        return true;
    }

    if (strcasecmp(key, "time") == 0) {
        int64_t utc = 0;
        if (sys_rtc_parse_irst(val, &utc)) {
            sys_rtc_set_unix(utc, "MANUAL");
            char ts[24];
            sys_rtc_fmt((uint32_t)utc, 0, ts, sizeof(ts));
            evlog_append(EV_CFG_SAVE, 0, 0, "manual_time");
            snprintf(out->text, sizeof(out->text), "IRST set: %s (MANUAL)", ts);
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: SET time YYYY-MM-DD HH:MM");
        }
        return true;
    }

    snprintf(out->text, sizeof(out->text), "Unknown setting '%s'. Send SET", key);
    return true;
}

static bool handle_user(bool is_owner, const char *args, bool compact_sms, cmd_reply_t *out)
{
    if (!is_owner) {
        snprintf(out->text, sizeof(out->text), "OWNER permission required.");
        return true;
    }
    char sub[16] = "";
    const char *q = args ? args : "";
    size_t si = 0;
    while (*q && !isspace((unsigned char)*q) && si + 1 < sizeof(sub)) sub[si++] = *q++;
    sub[si] = '\0';
    while (*q && isspace((unsigned char)*q)) q++;

    if (strcasecmp(sub, "add") == 0) {
        char name[16] = "", phone[20] = "", buser[24] = "";
        long long bid = 0;
        int n = sscanf(q, "%15s %19s %23s %lld", name, phone, buser, &bid);
        if (n < 2) {
            snprintf(out->text, sizeof(out->text), "Usage: USER add Name +989... [@bale] [id]");
            return true;
        }
        char err[48] = "";
        bool ok = sec_cfg_add_admin(name, phone, (n >= 3) ? buser : "", (n >= 4) ? (int64_t)bid : 0,
                                    ADM_F_DEFAULT_ADMIN, 0, err, sizeof(err));
        if (ok) evlog_append(EV_CFG_SAVE, 1, 0, "user_add");
        snprintf(out->text, sizeof(out->text), ok ? "User saved: %s (%s)" : "Error: %s",
                 ok ? name : err, phone);
        return true;
    }
    if (strcasecmp(sub, "del") == 0 || strcasecmp(sub, "rm") == 0) {
        char err[48] = "";
        bool ok = sec_cfg_remove_admin(q, err, sizeof(err));
        if (ok) evlog_append(EV_CFG_SAVE, 0, 0, "user_del");
        snprintf(out->text, sizeof(out->text), ok ? "User removed: %s" : "Error: %s",
                 ok ? q : err);
        return true;
    }
    if (strcasecmp(sub, "call") == 0) {
        if (q[0]) {
            char copy[96];
            strlcpy(copy, q, sizeof(copy));
            const char *ptrs[SEC_MAX_ADMINS];
            int cnt = 0;
            char *tk = strtok(copy, " ,");
            while (tk && cnt < SEC_MAX_ADMINS) { ptrs[cnt++] = tk; tk = strtok(NULL, " ,"); }
            char err[48] = "";
            if (!sec_cfg_set_call_list(ptrs, cnt, err, sizeof(err))) {
                snprintf(out->text, sizeof(out->text), "Error: %s", err);
                return true;
            }
            evlog_append(EV_CFG_SAVE, cnt, 0, "calllist");
        }
        sec_config_t cfg;
        sec_cfg_get_copy(&cfg);
        int pos = snprintf(out->text, sizeof(out->text), "Call Order:\n");
        for (int pr = 1; pr <= SEC_MAX_ADMINS; ++pr) {
            for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
                const admin_entry_t *a = &cfg.admins[i];
                if ((a->flags & (ADM_F_ACTIVE | ADM_F_ALERT_CALL)) == (ADM_F_ACTIVE | ADM_F_ALERT_CALL) &&
                    a->call_priority == pr && pos < (int)sizeof(out->text) - 40) {
                    pos += snprintf(out->text + pos, sizeof(out->text) - pos, "%d. %s %s\n", pr, a->name, a->phone);
                }
            }
        }
        if (compact_sms) out->text[155] = '\0';
        return true;
    }

    /* Default: list users */
    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);
    int pos = snprintf(out->text, sizeof(out->text), compact_sms ? "Users:" : "Users (slot %c #%lu):\n",
                       sec_cfg_active_slot() ? 'B' : 'A', (unsigned long)sec_cfg_seq());
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        const admin_entry_t *a = &cfg.admins[i];
        if (!(a->flags & ADM_F_ACTIVE)) continue;
        if (compact_sms) {
            pos += snprintf(out->text + pos, sizeof(out->text) - pos, " %s(%s)P%u",
                            a->name, a->phone + (strlen(a->phone) > 4 ? strlen(a->phone) - 4 : 0),
                            (unsigned)a->call_priority);
            if (pos >= 150) break;
        } else {
            pos += snprintf(out->text + pos, sizeof(out->text) - pos,
                "%d:%s %s %s%s P:%u%s\n",
                i, a->name, a->phone,
                a->bale_user[0] ? "@" : "", a->bale_user,
                (unsigned)a->call_priority,
                (a->flags & ADM_F_OWNER) ? " [OWNER]" : "");
            if (pos >= (int)sizeof(out->text) - 64) break;
        }
    }
    if (compact_sms) out->text[155] = '\0';
    return true;
}

bool cmd_dispatch_exec(const char *src_tag,
                       const admin_entry_t *admin,
                       const char *raw_cmd,
                       bool compact_sms,
                       cmd_reply_t *out)
{
    if (!out || !raw_cmd) return false;
    memset(out, 0, sizeof(*out));
    out->action = CMD_ACT_REPLY_TEXT;
    out->kb = compact_sms ? KB_NONE : KB_MAIN;

    if (!admin || !(admin->flags & ADM_F_ACTIVE) || !(admin->flags & ADM_F_CAN_CTRL)) {
        return false;
    }
    bool is_owner = (admin->flags & ADM_F_OWNER) != 0;

    char line[160];
    strlcpy(line, raw_cmd, sizeof(line));
    char *s = line;
    while (*s && isspace((unsigned char)*s)) s++;
    size_t slen = strlen(s);
    while (slen > 0 && isspace((unsigned char)s[slen - 1])) s[--slen] = '\0';
    if (!*s) return false;

    char actor[20];
    fmt_actor(actor, sizeof(actor), src_tag, admin);

    /* One-tap Bale reply keyboard button labels */
    if (strcasecmp(s, "Settings") == 0 || strcasecmp(s, "Show Settings") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        fmt_settings(&cfg, compact_sms, out);
        out->kb = KB_SETTINGS;
        return true;
    }
    if (strcasecmp(s, "Back") == 0) {
        snprintf(out->text, sizeof(out->text), "Main menu");
        out->kb = KB_MAIN;
        return true;
    }
    if (strcasecmp(s, "Siren 30s") == 0) {
        actuators_set_siren(true, 30);
        evlog_append(EV_SIREN, 1, 30, actor);
        snprintf(out->text, sizeof(out->text), "Siren ON for 30s");
        return true;
    }
    if (strcasecmp(s, "Users") == 0) return handle_user(is_owner, "list", compact_sms, out);
    if (strcasecmp(s, "Auto-Siren") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-Siren", &cfg.auto_siren, &cfg, "auto_siren", false, out); return true;
    }
    if (strcasecmp(s, "Auto-Lamp") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-Lamp", &cfg.auto_lamp, &cfg, "auto_lamp", false, out); return true;
    }
    if (strcasecmp(s, "Auto-Buzzer") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-Buzzer", &cfg.auto_buzzer, &cfg, "auto_buzzer", false, out); return true;
    }
    if (strcasecmp(s, "Auto-Answer") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-Answer", &cfg.auto_answer, &cfg, "auto_answer", false, out); return true;
    }
    if (strcasecmp(s, "Auto-Call") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-Call", &cfg.auto_call, &cfg, "auto_call", false, out); return true;
    }
    if (strcasecmp(s, "Auto-SMS") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-SMS", &cfg.auto_sms, &cfg, "auto_sms", false, out); return true;
    }
    if (strcasecmp(s, "Auto-Bale") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Auto-Bale", &cfg.auto_bale, &cfg, "auto_bale", false, out); return true;
    }
    if (strcasecmp(s, "CAM LED") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("CAM Red LED", &cfg.cam_led_en, &cfg, "cam_led_en", true, out); return true;
    }
    if (strcasecmp(s, "Schedule") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        toggle_bool_setting("Schedule", &cfg.sched_en, &cfg, "sched_en", false, out); return true;
    }
    if (strcasecmp(s, "Live") == 0) {
        out->action = CMD_ACT_LIVE_START;
        out->kb = KB_LIVE;
        return true;
    }
    if (strcasecmp(s, "Stop Live") == 0) {
        out->action = CMD_ACT_LIVE_STOP;
        out->kb = KB_MAIN;
        return true;
    }
    if (strcasecmp(s, "Boot Notify") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        uint8_t ov = cfg.boot_mode;
        cfg.boot_mode = (uint8_t)((cfg.boot_mode + 1) % 3); /* OFF -> ERR -> ALL -> OFF */
        sec_cfg_set_and_save(&cfg);
        evlog_append(EV_CFG_SAVE, cfg.boot_mode, 0, "boot_mode");
        snprintf(out->text, sizeof(out->text), "Boot Notify: %s -> %s (saved #%lu)",
                 boot_mode_name(ov), boot_mode_name(cfg.boot_mode), (unsigned long)sec_cfg_seq());
        out->kb = KB_SETTINGS;
        return true;
    }
    if (strcasecmp(s, "Boot Channel") == 0) {
        sec_config_t cfg; sec_cfg_get_copy(&cfg);
        uint8_t ov = cfg.boot_ch;
        cfg.boot_ch = (uint8_t)((cfg.boot_ch + 1) % 4); /* AUTO -> BALE -> SMS -> BOTH -> AUTO */
        sec_cfg_set_and_save(&cfg);
        evlog_append(EV_CFG_SAVE, cfg.boot_ch, 0, "boot_ch");
        snprintf(out->text, sizeof(out->text), "Boot Channel: %s -> %s (saved #%lu)",
                 boot_ch_name(ov), boot_ch_name(cfg.boot_ch), (unsigned long)sec_cfg_seq());
        out->kb = KB_SETTINGS;
        return true;
    }

    /* Strip leading '/' and optional @botname suffix */
    if (*s == '/') s++;
    char tok[24];
    size_t ti = 0;
    const char *p = s;
    while (*p && !isspace((unsigned char)*p) && *p != '@' && ti + 1 < sizeof(tok)) {
        tok[ti++] = (char)tolower((unsigned char)*p++);
    }
    tok[ti] = '\0';
    while (*p && !isspace((unsigned char)*p)) p++;
    while (*p && isspace((unsigned char)*p)) p++;
    const char *args = p;

    if (strcmp(tok, "start") == 0 || strcmp(tok, "help") == 0) {
        if (compact_sms) {
            snprintf(out->text, sizeof(out->text),
                "A=Arm D=Disarm Q=Silence S=Status L=Lamp | SET key val | USER list|add|del|call | SIREN on 30|off | LOGS");
        } else {
            snprintf(out->text, sizeof(out->text),
                "ESP_RADAR v3.1 Commands (use buttons or type):\n"
                "arm | disarm | silence | status | radar | photo | flash\n"
                "lamp [on|off] [sec] | siren on [sec]|off | buzzer on|off\n"
                "set (lists all) | set <key> <val>\n"
                "  keys: siren lamp buzzer answer call sms bale camled\n"
                "  boot(off|err|all) bootch(auto|bale|sms|both)\n"
                "  zone mask apn delay hb sirenmax ring time\n"
                "user list | add Name +989.. [@user] [id] | del <id> | call <p1..>\n"
                "logs [n] | reboot");
        }
        return true;
    }
    if (strcmp(tok, "arm") == 0 || strcmp(tok, "a") == 0) {
        alarm_fsm_arm(actor);
        snprintf(out->text, sizeof(out->text), "ARMED (alarm & CAM red LED updated).");
        return true;
    }
    if (strcmp(tok, "disarm") == 0 || strcmp(tok, "d") == 0) {
        alarm_fsm_disarm(actor);
        snprintf(out->text, sizeof(out->text), "DISARMED (alarm cleared).");
        return true;
    }
    if (strcmp(tok, "silence") == 0 || strcmp(tok, "reset") == 0 || strcmp(tok, "q") == 0) {
        alarm_fsm_reset(actor);
        snprintf(out->text, sizeof(out->text), "Silenced (siren, buzzer & latch reset).");
        return true;
    }
    if (strcmp(tok, "status") == 0 || strcmp(tok, "s") == 0) {
        fmt_status(compact_sms, out);
        return true;
    }
    if (strcmp(tok, "radar") == 0) { out->action = CMD_ACT_SEND_RADAR_PNG; return true; }
    if (strcmp(tok, "live") == 0) { out->action = CMD_ACT_LIVE_START; out->kb = KB_LIVE; return true; }
    if (strcmp(tok, "stop") == 0) { out->action = CMD_ACT_LIVE_STOP; out->kb = KB_MAIN; return true; }
    if (strcmp(tok, "prephoto") == 0 || strcmp(tok, "ring") == 0) { out->action = CMD_ACT_SEND_PRE_PHOTO; return true; }
    if (strcmp(tok, "photo") == 0 || strcmp(tok, "pic") == 0 || strcmp(tok, "cam") == 0) {
        out->action = CMD_ACT_SEND_CAM_PHOTO; return true;
    }
    if (strcmp(tok, "flash") == 0) { out->action = CMD_ACT_SEND_CAM_FLASH; return true; }
    if (strcmp(tok, "lamp") == 0 || strcmp(tok, "l") == 0) {
        char a1[16] = "";
        unsigned long dur = 0;
        int n = sscanf(args, "%15s %lu", a1, &dur);
        if (n <= 0) {
            bool l = false, sr = false;
            actuators_get_state(&l, &sr, NULL);
            actuators_set_lamp(!l, 0);
            evlog_append(EV_LAMP, !l ? 1 : 0, 0, actor);
            snprintf(out->text, sizeof(out->text), "Lamp %s", !l ? "ON" : "OFF");
        } else if (is_on_word(a1)) {
            actuators_set_lamp(true, (uint32_t)dur);
            evlog_append(EV_LAMP, 1, (int16_t)dur, actor);
            snprintf(out->text, sizeof(out->text), dur ? "Lamp ON for %lus" : "Lamp ON", dur);
        } else if (is_off_word(a1)) {
            actuators_set_lamp(false, 0);
            evlog_append(EV_LAMP, 0, 0, actor);
            snprintf(out->text, sizeof(out->text), "Lamp OFF");
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: LAMP [on|off] [sec]");
        }
        return true;
    }
    if (strcmp(tok, "siren") == 0) {
        char a1[16] = "";
        unsigned long dur = 0;
        int n = sscanf(args, "%15s %lu", a1, &dur);
        if (n >= 1 && is_on_word(a1)) {
            sec_config_t cfg; sec_cfg_get_copy(&cfg);
            uint32_t d = dur ? (uint32_t)dur : cfg.siren_max_s;
            if (d > cfg.siren_max_s) d = cfg.siren_max_s;
            actuators_set_siren(true, d);
            evlog_append(EV_SIREN, 1, (int16_t)d, actor);
            snprintf(out->text, sizeof(out->text), "Siren ON for %lus (max %us)", (unsigned long)d, cfg.siren_max_s);
        } else if (n >= 1 && is_off_word(a1)) {
            actuators_set_siren(false, 0);
            evlog_append(EV_SIREN, 0, 0, actor);
            snprintf(out->text, sizeof(out->text), "Siren OFF");
        } else {
            bool l = false, sr = false;
            actuators_get_state(&l, &sr, NULL);
            snprintf(out->text, sizeof(out->text), "Siren is %s. Usage: SIREN on [sec]|off", sr ? "ON" : "OFF");
        }
        return true;
    }
    if (strcmp(tok, "buzzer") == 0) {
        if (is_on_word(args)) {
            actuators_set_buzzer(BUZ_ARM_CHIRP);
            snprintf(out->text, sizeof(out->text), "Buzzer chirp played.");
        } else if (is_off_word(args)) {
            actuators_set_buzzer(BUZ_OFF);
            snprintf(out->text, sizeof(out->text), "Buzzer OFF.");
        } else {
            snprintf(out->text, sizeof(out->text), "Usage: BUZZER on|off");
        }
        return true;
    }
    if (strcmp(tok, "set") == 0) return handle_set(args, compact_sms, out);
    if (strcmp(tok, "user") == 0 || strcmp(tok, "admin") == 0) return handle_user(is_owner, args, compact_sms, out);
    if (strcmp(tok, "calllist") == 0) {
        char buf[192];
        snprintf(buf, sizeof(buf), "call %s", args);
        return handle_user(is_owner, buf, compact_sms, out);
    }
    /* Backward-compatible aliases routed into unified SET */
    if (strcmp(tok, "policy") == 0) return handle_set(args, compact_sms, out);
    if (strcmp(tok, "answer") == 0 || strcmp(tok, "zone") == 0 ||
        strcmp(tok, "mask") == 0 || strcmp(tok, "apn") == 0) {
        char buf[192];
        snprintf(buf, sizeof(buf), "%s %s", tok, args);
        return handle_set(buf, compact_sms, out);
    }
    if (strcmp(tok, "logs") == 0) {
        int n = args[0] ? atoi(args) : (compact_sms ? 4 : 8);
        if (n < 1) n = 1;
        if (n > 10) n = 10;
        evlog_rec_t recs[10];
        int got = evlog_read_recent(recs, n);
        int pos = snprintf(out->text, sizeof(out->text), compact_sms ? "Log:" : "Logs (IRST +03:30):\n");
        for (int i = 0; i < got; ++i) {
            char ts[24];
            sys_rtc_fmt(recs[i].ts_unix, recs[i].uptime_s, ts, sizeof(ts));
            if (compact_sms) {
                const char *short_t = (strlen(ts) >= 16) ? (ts + 11) : ts;
                pos += snprintf(out->text + pos, sizeof(out->text) - pos, " %s-%s",
                                short_t, evlog_type_name(recs[i].type));
                if (pos >= 145) break;
            } else {
                pos += snprintf(out->text + pos, sizeof(out->text) - pos,
                                "#%lu %s %s %s\n",
                                (unsigned long)recs[i].seq, ts,
                                evlog_type_name(recs[i].type), recs[i].text);
                if (pos >= (int)sizeof(out->text) - 64) break;
            }
        }
        if (compact_sms) out->text[155] = '\0';
        return true;
    }
    if (strcmp(tok, "reboot") == 0) {
        if (!is_owner) {
            snprintf(out->text, sizeof(out->text), "OWNER permission required.");
            return true;
        }
        out->action = CMD_ACT_REBOOT;
        snprintf(out->text, sizeof(out->text), "Rebooting ESP_RADAR...");
        return true;
    }

    snprintf(out->text, sizeof(out->text), "Unknown cmd. Send HELP");
    return true;
}
