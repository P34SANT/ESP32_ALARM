#include "sys_storage.h"

#include <ctype.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "sys_rtc.h"

#if defined(__has_include) && __has_include("secrets.h")
#include "secrets.h"
#else
#include "secrets.h.example"
#endif

#define SEC_CFG_MAGIC       0x53454333UL /* "SEC3" */
#define SEC_CFG_VERSION     5
#define CFG_SLOT_A_OFF      0x0000
#define CFG_SLOT_B_OFF      0x4000
#define CFG_SECTOR_SZ       4096

#define EVLOG_MAGIC         0x45564C31UL /* "EVL1" */
#define EVLOG_SECTOR_SZ     4096
#define EVLOG_RECS_PER_SEC  (EVLOG_SECTOR_SZ / sizeof(evlog_rec_t))

static const esp_partition_t *s_cfg_part = NULL;
static const esp_partition_t *s_ev_part = NULL;
static SemaphoreHandle_t      s_cfg_mux = NULL;
static SemaphoreHandle_t      s_ev_mux = NULL;

static sec_config_t s_cfg;
static int          s_active_slot = 0; /* 0 = A, 1 = B */

static uint32_t s_ev_cap = 0;
static uint32_t s_ev_next_idx = 0;
static uint32_t s_ev_last_seq = 0;
static uint32_t s_ev_used = 0;

static void extract_digits(const char *src, char *dst, size_t dst_sz)
{
    size_t n = 0;
    if (src) {
        for (const char *p = src; *p && n + 1 < dst_sz; ++p) {
            if (isdigit((unsigned char)*p)) dst[n++] = *p;
        }
    }
    dst[n] = '\0';
}

bool sec_cfg_phone_match(const char *a, const char *b)
{
    if (!a || !b || !a[0] || !b[0]) return false;
    char da[24], db[24];
    extract_digits(a, da, sizeof(da));
    extract_digits(b, db, sizeof(db));
    size_t la = strlen(da), lb = strlen(db);
    if (la < 10 || lb < 10) return false;
    return strcmp(da + la - 10, db + lb - 10) == 0;
}

void sec_cfg_defaults(sec_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->magic = SEC_CFG_MAGIC;
    cfg->version = SEC_CFG_VERSION;
    cfg->seq = 1;

    cfg->zone_xmin_mm = -2500;
    cfg->zone_xmax_mm =  2500;
    cfg->zone_ymin_mm =   200;
    cfg->zone_ymax_mm =  4500;
    cfg->mask_enabled = false;
    cfg->mask_xmin_mm = -500;
    cfg->mask_xmax_mm =  500;
    cfg->mask_ymin_mm =  200;
    cfg->mask_ymax_mm =  900;
    cfg->min_speed_cms = 0;
    cfg->hold_ms = 600;
    cfg->latch_ms = 15000;
    cfg->exit_delay_s = 0;
    cfg->entry_delay_s = 0;

    cfg->armed = false;
    cfg->auto_lamp = true;
    cfg->auto_buzzer = true;
    cfg->auto_siren = false;     /* Never auto-fire loud siren by default */
    cfg->auto_call = true;
    cfg->auto_sms = true;
    cfg->auto_bale = true;
    cfg->auto_answer = false;    /* Future SIM800C mic auto-answer */
    cfg->lamp_active_low = false;
    cfg->siren_active_low = false;
    cfg->siren_max_s = 120;
    cfg->lamp_alarm_s = 60;
    cfg->call_ring_s = 25;
    cfg->alert_cooldown_s = 45;
    cfg->heartbeat_hours = 24;
    cfg->fusion_mode = FUSION_RADAR_ONLY;
    cfg->boot_mode = BOOT_ALL;
    cfg->boot_ch = BOOT_CH_AUTO;
    cfg->cam_led_en = true;
    cfg->sched_en = false;       /* Daily IRST schedule OFF by default */
    cfg->sched_arm_min = 23 * 60;
    cfg->sched_disarm_min = 7 * 60;
    cfg->fault_alerts = true;
    cfg->pre_photo_en = true;

    strlcpy(cfg->apn, SEC_DEFAULT_APN, sizeof(cfg->apn));
    cfg->bale_enabled = true;
    strlcpy(cfg->bale_token, SEC_DEFAULT_BALE_TOKEN, sizeof(cfg->bale_token));

    /* Admin #0: Protected Owner */
    admin_entry_t *o = &cfg->admins[0];
    strlcpy(o->name, SEC_DEFAULT_OWNER_NAME, sizeof(o->name));
    strlcpy(o->phone, SEC_DEFAULT_OWNER_PHONE, sizeof(o->phone));
    strlcpy(o->bale_user, SEC_DEFAULT_OWNER_USER, sizeof(o->bale_user));
    o->bale_id = SEC_DEFAULT_OWNER_BALEID;
    o->flags = ADM_F_ALL_OWNER;
    o->call_priority = 1;

    cfg->crc32 = sys_crc32(cfg, offsetof(sec_config_t, crc32));
}

esp_err_t sec_storage_init(void)
{
    if (!s_cfg_mux) s_cfg_mux = xSemaphoreCreateMutex();
    if (!s_ev_mux) s_ev_mux = xSemaphoreCreateMutex();
    s_cfg_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "cfg_ab");
    s_ev_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x41, "evlog");
    return (s_cfg_part && s_ev_part) ? ESP_OK : ESP_ERR_NOT_FOUND;
}

static bool slot_valid(const sec_config_t *c)
{
    if (c->magic != SEC_CFG_MAGIC || c->version != SEC_CFG_VERSION) return false;
    return c->crc32 == sys_crc32(c, offsetof(sec_config_t, crc32));
}

static esp_err_t write_slot_verified_locked(int slot, sec_config_t *cfg)
{
    if (!s_cfg_part) return ESP_ERR_NOT_FOUND;
    size_t off = (slot == 0) ? CFG_SLOT_A_OFF : CFG_SLOT_B_OFF;
    cfg->magic = SEC_CFG_MAGIC;
    cfg->version = SEC_CFG_VERSION;
    cfg->crc32 = sys_crc32(cfg, offsetof(sec_config_t, crc32));

    esp_err_t err = esp_partition_erase_range(s_cfg_part, off, CFG_SECTOR_SZ);
    if (err != ESP_OK) return err;
    err = esp_partition_write(s_cfg_part, off, cfg, sizeof(*cfg));
    if (err != ESP_OK) return err;

    static sec_config_t verify;
    err = esp_partition_read(s_cfg_part, off, &verify, sizeof(verify));
    if (err != ESP_OK) return err;
    if (!slot_valid(&verify) || verify.crc32 != cfg->crc32 || verify.seq != cfg->seq) {
        return ESP_ERR_INVALID_CRC;
    }
    s_active_slot = slot;
    return ESP_OK;
}

esp_err_t sec_cfg_load(void)
{
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    sec_cfg_defaults(&s_cfg);

    if (s_cfg_part) {
        static sec_config_t sa, sb;
        bool va = (esp_partition_read(s_cfg_part, CFG_SLOT_A_OFF, &sa, sizeof(sa)) == ESP_OK) && slot_valid(&sa);
        bool vb = (esp_partition_read(s_cfg_part, CFG_SLOT_B_OFF, &sb, sizeof(sb)) == ESP_OK) && slot_valid(&sb);

        if (va && (!vb || sa.seq >= sb.seq)) {
            s_cfg = sa;
            s_active_slot = 0;
        } else if (vb) {
            s_cfg = sb;
            s_active_slot = 1;
        } else {
            s_cfg.seq = 1;
            write_slot_verified_locked(0, &s_cfg);
        }
    }
    if (s_cfg.hold_ms < 100) s_cfg.hold_ms = 100;
    if (s_cfg.latch_ms < 1000) s_cfg.latch_ms = 1000;
    if (s_cfg.siren_max_s < 5 || s_cfg.siren_max_s > 300) s_cfg.siren_max_s = 120;
    if (s_cfg.call_ring_s < 10 || s_cfg.call_ring_s > 60) s_cfg.call_ring_s = 25;
    xSemaphoreGive(s_cfg_mux);
    return ESP_OK;
}

esp_err_t sec_cfg_save(void)
{
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    s_cfg.seq++;
    int target_slot = s_active_slot ^ 1;
    esp_err_t err = write_slot_verified_locked(target_slot, &s_cfg);
    xSemaphoreGive(s_cfg_mux);
    return err;
}

void sec_cfg_get_copy(sec_config_t *out)
{
    if (!out) return;
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    *out = s_cfg;
    xSemaphoreGive(s_cfg_mux);
}

esp_err_t sec_cfg_set_and_save(const sec_config_t *next)
{
    if (!next) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    uint32_t next_seq = s_cfg.seq + 1;
    s_cfg = *next;
    s_cfg.seq = next_seq;
    int target_slot = s_active_slot ^ 1;
    esp_err_t err = write_slot_verified_locked(target_slot, &s_cfg);
    xSemaphoreGive(s_cfg_mux);
    return err;
}

int sec_cfg_active_slot(void)
{
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    int s = s_active_slot;
    xSemaphoreGive(s_cfg_mux);
    return s;
}

uint32_t sec_cfg_seq(void)
{
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    uint32_t q = s_cfg.seq;
    xSemaphoreGive(s_cfg_mux);
    return q;
}

bool sec_cfg_find_by_phone(const char *phone, admin_entry_t *out, int *out_idx)
{
    if (!phone || !phone[0]) return false;
    bool found = false;
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        const admin_entry_t *a = &s_cfg.admins[i];
        if ((a->flags & ADM_F_ACTIVE) && sec_cfg_phone_match(a->phone, phone)) {
            if (out) *out = *a;
            if (out_idx) *out_idx = i;
            found = true;
            break;
        }
    }
    xSemaphoreGive(s_cfg_mux);
    return found;
}

bool sec_cfg_find_by_bale(int64_t bale_id, const char *username, admin_entry_t *out, int *out_idx)
{
    bool found = false;
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        const admin_entry_t *a = &s_cfg.admins[i];
        if (!(a->flags & ADM_F_ACTIVE)) continue;
        bool id_ok = (bale_id != 0 && a->bale_id != 0 && a->bale_id == bale_id);
        bool u_ok = (username && username[0] && a->bale_user[0] &&
                     strcasecmp(a->bale_user, username) == 0);
        if (id_ok || u_ok) {
            if (out) *out = *a;
            if (out_idx) *out_idx = i;
            found = true;
            break;
        }
    }
    xSemaphoreGive(s_cfg_mux);
    return found;
}

bool sec_cfg_get_owner(admin_entry_t *out)
{
    bool found = false;
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        if ((s_cfg.admins[i].flags & (ADM_F_ACTIVE | ADM_F_OWNER)) == (ADM_F_ACTIVE | ADM_F_OWNER)) {
            if (out) *out = s_cfg.admins[i];
            found = true;
            break;
        }
    }
    xSemaphoreGive(s_cfg_mux);
    return found;
}

bool sec_cfg_add_admin(const char *name, const char *phone, const char *bale_user,
                       int64_t bale_id, uint8_t flags, uint8_t call_prio, char *err, size_t err_sz)
{
    if (!phone || strlen(phone) < 10) {
        if (err) snprintf(err, err_sz, "Phone must have >=10 digits");
        return false;
    }
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    int free_idx = -1;
    int match_idx = -1;
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        if (!(s_cfg.admins[i].flags & ADM_F_ACTIVE)) {
            if (free_idx < 0) free_idx = i;
        } else if (sec_cfg_phone_match(s_cfg.admins[i].phone, phone)) {
            match_idx = i;
        }
    }
    int idx = (match_idx >= 0) ? match_idx : free_idx;
    if (idx < 0) {
        xSemaphoreGive(s_cfg_mux);
        if (err) snprintf(err, err_sz, "Admin table full (%d)", SEC_MAX_ADMINS);
        return false;
    }
    admin_entry_t *a = &s_cfg.admins[idx];
    uint8_t keep_owner = (a->flags & ADM_F_OWNER);
    if (match_idx < 0) memset(a, 0, sizeof(*a));
    if (name && name[0]) strlcpy(a->name, name, sizeof(a->name));
    strlcpy(a->phone, phone, sizeof(a->phone));
    if (bale_user && bale_user[0]) {
        const char *u = (bale_user[0] == '@') ? (bale_user + 1) : bale_user;
        strlcpy(a->bale_user, u, sizeof(a->bale_user));
    }
    if (bale_id != 0) a->bale_id = bale_id;
    a->flags = (uint8_t)((flags | ADM_F_ACTIVE | keep_owner));
    if (call_prio > 0) a->call_priority = call_prio;
    else if (match_idx < 0) a->call_priority = (uint8_t)(idx + 1);

    s_cfg.seq++;
    esp_err_t rc = write_slot_verified_locked(s_active_slot ^ 1, &s_cfg);
    xSemaphoreGive(s_cfg_mux);
    if (rc != ESP_OK && err) snprintf(err, err_sz, "Flash save err %d", (int)rc);
    return rc == ESP_OK;
}

bool sec_cfg_remove_admin(const char *identifier, char *err, size_t err_sz)
{
    if (!identifier || !identifier[0]) {
        if (err) snprintf(err, err_sz, "Missing admin identifier");
        return false;
    }
    const char *id_clean = (identifier[0] == '@') ? (identifier + 1) : identifier;
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    int idx = -1;
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        const admin_entry_t *a = &s_cfg.admins[i];
        if (!(a->flags & ADM_F_ACTIVE)) continue;
        if (sec_cfg_phone_match(a->phone, id_clean) ||
            (a->name[0] && strcasecmp(a->name, id_clean) == 0) ||
            (a->bale_user[0] && strcasecmp(a->bale_user, id_clean) == 0)) {
            idx = i;
            break;
        }
    }
    if (idx < 0) {
        xSemaphoreGive(s_cfg_mux);
        if (err) snprintf(err, err_sz, "Admin not found");
        return false;
    }
    if (s_cfg.admins[idx].flags & ADM_F_OWNER) {
        xSemaphoreGive(s_cfg_mux);
        if (err) snprintf(err, err_sz, "Cannot remove OWNER");
        return false;
    }
    memset(&s_cfg.admins[idx], 0, sizeof(s_cfg.admins[idx]));
    s_cfg.seq++;
    esp_err_t rc = write_slot_verified_locked(s_active_slot ^ 1, &s_cfg);
    xSemaphoreGive(s_cfg_mux);
    if (rc != ESP_OK && err) snprintf(err, err_sz, "Flash save err %d", (int)rc);
    return rc == ESP_OK;
}

bool sec_cfg_set_call_list(const char *const *phones, int count, char *err, size_t err_sz)
{
    xSemaphoreTake(s_cfg_mux, portMAX_DELAY);
    /* Clear existing call priorities */
    for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
        if (s_cfg.admins[i].flags & ADM_F_ACTIVE) {
            s_cfg.admins[i].call_priority = 0;
            s_cfg.admins[i].flags &= (uint8_t)~ADM_F_ALERT_CALL;
        }
    }
    int matched = 0;
    for (int p = 0; p < count; ++p) {
        for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
            admin_entry_t *a = &s_cfg.admins[i];
            if ((a->flags & ADM_F_ACTIVE) &&
                (sec_cfg_phone_match(a->phone, phones[p]) ||
                 (a->name[0] && strcasecmp(a->name, phones[p]) == 0))) {
                a->flags |= ADM_F_ALERT_CALL;
                a->call_priority = (uint8_t)(matched + 1);
                matched++;
                break;
            }
        }
    }
    if (count > 0 && matched == 0) {
        xSemaphoreGive(s_cfg_mux);
        if (err) snprintf(err, err_sz, "No matching admins found");
        return false;
    }
    s_cfg.seq++;
    esp_err_t rc = write_slot_verified_locked(s_active_slot ^ 1, &s_cfg);
    xSemaphoreGive(s_cfg_mux);
    if (rc != ESP_OK && err) snprintf(err, err_sz, "Flash save err %d", (int)rc);
    return rc == ESP_OK;
}

/* ---------- Raw Flash Circular Event Log (no LittleFS) ---------- */

static bool ev_rec_valid(const evlog_rec_t *r)
{
    if (r->magic != EVLOG_MAGIC) return false;
    return r->crc32 == sys_crc32(r, offsetof(evlog_rec_t, crc32));
}

esp_err_t evlog_init(void)
{
    if (!s_ev_part) return ESP_ERR_NOT_FOUND;
    xSemaphoreTake(s_ev_mux, portMAX_DELAY);

    s_ev_cap = (uint32_t)(s_ev_part->size / sizeof(evlog_rec_t));
    uint32_t num_secs = (uint32_t)(s_ev_part->size / EVLOG_SECTOR_SZ);
    uint32_t best_sec = 0;
    uint32_t best_s0_seq = 0;
    uint32_t valid_secs = 0;

    evlog_rec_t r;
    for (uint32_t s = 0; s < num_secs; ++s) {
        if (esp_partition_read(s_ev_part, s * EVLOG_SECTOR_SZ, &r, sizeof(r)) == ESP_OK &&
            ev_rec_valid(&r)) {
            valid_secs++;
            if (r.seq >= best_s0_seq) {
                best_s0_seq = r.seq;
                best_sec = s;
            }
        }
    }

    if (valid_secs == 0) {
        s_ev_last_seq = 0;
        s_ev_next_idx = 0;
        s_ev_used = 0;
    } else {
        uint32_t max_seq = best_s0_seq;
        uint32_t max_slot = 0;
        for (uint32_t k = 0; k < EVLOG_RECS_PER_SEC; ++k) {
            size_t off = best_sec * EVLOG_SECTOR_SZ + k * sizeof(evlog_rec_t);
            if (esp_partition_read(s_ev_part, off, &r, sizeof(r)) == ESP_OK &&
                ev_rec_valid(&r) && r.seq >= max_seq) {
                max_seq = r.seq;
                max_slot = k;
            }
        }
        s_ev_last_seq = max_seq;
        s_ev_next_idx = (best_sec * EVLOG_RECS_PER_SEC + max_slot + 1) % s_ev_cap;
        s_ev_used = (max_seq < s_ev_cap) ? max_seq : s_ev_cap;
    }

    xSemaphoreGive(s_ev_mux);
    return ESP_OK;
}

void evlog_append(uint8_t type, int16_t arg1, int16_t arg2, const char *text)
{
    if (!s_ev_part || s_ev_cap == 0) return;
    xSemaphoreTake(s_ev_mux, portMAX_DELAY);

    uint32_t idx = s_ev_next_idx;
    if ((idx % EVLOG_RECS_PER_SEC) == 0) {
        size_t sec_off = (idx / EVLOG_RECS_PER_SEC) * EVLOG_SECTOR_SZ;
        esp_partition_erase_range(s_ev_part, sec_off, EVLOG_SECTOR_SZ);
    }

    evlog_rec_t r;
    memset(&r, 0, sizeof(r));
    r.magic = EVLOG_MAGIC;
    r.seq = ++s_ev_last_seq;
    int64_t ux = sys_rtc_now_unix();
    r.ts_unix = (ux > 0) ? (uint32_t)ux : 0;
    r.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    r.type = type;
    r.arg1 = arg1;
    r.arg2 = arg2;
    if (text) strlcpy(r.text, text, sizeof(r.text));
    r.crc32 = sys_crc32(&r, offsetof(evlog_rec_t, crc32));

    esp_partition_write(s_ev_part, idx * sizeof(evlog_rec_t), &r, sizeof(r));
    s_ev_next_idx = (idx + 1) % s_ev_cap;
    if (s_ev_used < s_ev_cap) s_ev_used++;

    xSemaphoreGive(s_ev_mux);
}

int evlog_read_recent(evlog_rec_t *out, int max_n)
{
    if (!s_ev_part || !out || max_n <= 0 || s_ev_cap == 0) return 0;
    xSemaphoreTake(s_ev_mux, portMAX_DELAY);

    int count = 0;
    uint32_t walk = s_ev_used;
    if (walk > (uint32_t)max_n) walk = (uint32_t)max_n;
    uint32_t idx = s_ev_next_idx;

    for (uint32_t i = 0; i < walk; ++i) {
        idx = (idx == 0) ? (s_ev_cap - 1) : (idx - 1);
        evlog_rec_t r;
        if (esp_partition_read(s_ev_part, idx * sizeof(evlog_rec_t), &r, sizeof(r)) == ESP_OK &&
            ev_rec_valid(&r)) {
            out[count++] = r;
        }
    }

    xSemaphoreGive(s_ev_mux);
    return count;
}

void evlog_get_stats(uint32_t *out_used, uint32_t *out_cap, uint32_t *out_kb, uint32_t *out_last_seq)
{
    xSemaphoreTake(s_ev_mux, portMAX_DELAY);
    if (out_used) *out_used = s_ev_used;
    if (out_cap) *out_cap = s_ev_cap;
    if (out_kb) *out_kb = s_ev_part ? (uint32_t)(s_ev_part->size / 1024U) : 0;
    if (out_last_seq) *out_last_seq = s_ev_last_seq;
    xSemaphoreGive(s_ev_mux);
}

const char *evlog_type_name(uint8_t type)
{
    switch (type) {
        case EV_BOOT:        return "BOOT";
        case EV_ARM:         return "ARM";
        case EV_DISARM:      return "DISARM";
        case EV_INTRUSION:   return "INTRUSION";
        case EV_ALARM_RESET: return "RESET";
        case EV_LAMP:        return "LAMP";
        case EV_SIREN:       return "SIREN";
        case EV_SMS_IN:      return "SMS_IN";
        case EV_SMS_OUT:     return "SMS_OUT";
        case EV_SMS_BLK:     return "SMS_BLK";
        case EV_BALE_BLK:    return "BALE_BLK";
        case EV_CALL_OUT:    return "CALL_OUT";
        case EV_CALL_IN_ANS: return "CALL_ANS";
        case EV_CALL_IN_REJ: return "CALL_REJ";
        case EV_FAULT:       return "FAULT";
        case EV_RECOVERY:    return "RECOVERY";
        case EV_CFG_SAVE:    return "CFG_SAVE";
        case EV_HEARTBEAT:   return "HEARTBEAT";
        default:             return "EV";
    }
}
