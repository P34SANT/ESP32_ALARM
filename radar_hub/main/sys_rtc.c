#include "sys_rtc.h"

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"

#define RTC_STATE_MAGIC 0x52544333UL /* "RTC3" */

typedef struct {
    uint32_t magic;
    uint32_t boot_count;
    uint32_t wdt_resets;
    uint32_t brownout_resets;
    uint32_t panic_resets;
    int32_t  last_reset_reason;
    int64_t  bale_offset;
    uint32_t crc32;
} rtc_persist_t;

RTC_NOINIT_ATTR static rtc_persist_t s_rtc;
static rtc_boot_info_t s_boot_info;

static portMUX_TYPE s_time_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t      s_unix_base = 0;
static int64_t      s_mono_base_s = 0;
static bool         s_time_synced = false;
static char         s_time_src[8] = "NONE";

uint32_t sys_crc32(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; ++i) {
        crc ^= p[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1UL) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
        }
    }
    return ~crc;
}

const char *sys_rtc_reset_name(int reason)
{
    switch ((esp_reset_reason_t)reason) {
        case ESP_RST_POWERON:   return "PWR_ON";
        case ESP_RST_EXT:       return "EXT_RST";
        case ESP_RST_SW:        return "SW_RST";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT";
        case ESP_RST_DEEPSLEEP: return "DSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

void sys_rtc_init_on_boot(void)
{
    uint32_t calc = sys_crc32(&s_rtc, offsetof(rtc_persist_t, crc32));
    bool valid = (s_rtc.magic == RTC_STATE_MAGIC && s_rtc.crc32 == calc);
    if (!valid) {
        memset(&s_rtc, 0, sizeof(s_rtc));
        s_rtc.magic = RTC_STATE_MAGIC;
    }

    esp_reset_reason_t r = esp_reset_reason();
    s_rtc.boot_count++;
    s_rtc.last_reset_reason = (int32_t)r;

    bool abnormal = false;
    if (r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) {
        s_rtc.wdt_resets++;
        abnormal = true;
    } else if (r == ESP_RST_BROWNOUT) {
        s_rtc.brownout_resets++;
        abnormal = true;
    } else if (r == ESP_RST_PANIC) {
        s_rtc.panic_resets++;
        abnormal = true;
    }
    s_rtc.crc32 = sys_crc32(&s_rtc, offsetof(rtc_persist_t, crc32));

    s_boot_info.boot_count = s_rtc.boot_count;
    s_boot_info.wdt_resets = s_rtc.wdt_resets;
    s_boot_info.brownout_resets = s_rtc.brownout_resets;
    s_boot_info.panic_resets = s_rtc.panic_resets;
    s_boot_info.last_reset_reason = s_rtc.last_reset_reason;
    s_boot_info.abnormal_reset = abnormal;
}

void sys_rtc_get_boot_info(rtc_boot_info_t *out)
{
    if (out) *out = s_boot_info;
}

void sys_rtc_set_unix(int64_t epoch_s, const char *src)
{
    if (epoch_s < 1735689600LL) return; /* Reject bogus pre-2025 timestamps */
    int64_t mono_s = esp_timer_get_time() / 1000000LL;
    portENTER_CRITICAL(&s_time_lock);
    s_unix_base = epoch_s;
    s_mono_base_s = mono_s;
    s_time_synced = true;
    strlcpy(s_time_src, (src && src[0]) ? src : "SYNC", sizeof(s_time_src));
    portEXIT_CRITICAL(&s_time_lock);
}

int64_t sys_rtc_now_unix(void)
{
    int64_t mono_s = esp_timer_get_time() / 1000000LL;
    int64_t ts = 0;
    portENTER_CRITICAL(&s_time_lock);
    if (s_time_synced) ts = s_unix_base + (mono_s - s_mono_base_s);
    portEXIT_CRITICAL(&s_time_lock);
    return ts;
}

bool sys_rtc_is_synced(void)
{
    bool s;
    portENTER_CRITICAL(&s_time_lock);
    s = s_time_synced;
    portEXIT_CRITICAL(&s_time_lock);
    return s;
}

const char *sys_rtc_time_src(void)
{
    static char copy[8];
    portENTER_CRITICAL(&s_time_lock);
    strlcpy(copy, s_time_src, sizeof(copy));
    portEXIT_CRITICAL(&s_time_lock);
    return copy;
}

int64_t sys_rtc_sync_age_s(void)
{
    int64_t mono_s = esp_timer_get_time() / 1000000LL;
    int64_t age = -1;
    portENTER_CRITICAL(&s_time_lock);
    if (s_time_synced) age = mono_s - s_mono_base_s;
    portEXIT_CRITICAL(&s_time_lock);
    return age;
}

void sys_rtc_fmt(uint32_t ts_unix, uint32_t uptime_s, char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return;
    if (ts_unix >= 1735689600UL) {
        /* Format UTC internally as Iran Standard Time (UTC+03:30) */
        time_t t = (time_t)(ts_unix + IRST_OFFSET_S);
        struct tm tm_buf;
        gmtime_r(&t, &tm_buf);
        snprintf(out, out_sz, "%04d-%02d-%02d %02d:%02d:%02d",
                 tm_buf.tm_year + 1900, tm_buf.tm_mon + 1, tm_buf.tm_mday,
                 tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec);
    } else {
        snprintf(out, out_sz, "UP+%lus", (unsigned long)uptime_s);
    }
}

bool sys_rtc_parse_irst(const char *str, int64_t *out_utc)
{
    if (!str || !out_utc) return false;
    int year = 0, mo = 0, dd = 0, hh = 0, mm = 0, ss = 0;
    int n = sscanf(str, "%d-%d-%d %d:%d:%d", &year, &mo, &dd, &hh, &mm, &ss);
    if (n < 5 || year < 2025 || year > 2099 || mo < 1 || mo > 12 ||
        dd < 1 || dd > 31 || hh < 0 || hh > 23 || mm < 0 || mm > 59 || ss < 0 || ss > 59) {
        return false;
    }
    int y = year - (mo <= 2 ? 1 : 0);
    int era = y / 400;
    int yoe = y - era * 400;
    int doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + dd - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int64_t days = (int64_t)era * 146097LL + (int64_t)doe - 719468LL;
    int64_t irst_epoch = days * 86400LL + hh * 3600LL + mm * 60LL + ss;
    *out_utc = irst_epoch - IRST_OFFSET_S;
    return true;
}

bool sys_rtc_get_irst_hm(int *out_yday, int *out_min_of_day)
{
    int64_t now = sys_rtc_now_unix();
    if (now < 1735689600LL) return false;
    time_t t = (time_t)(now + IRST_OFFSET_S);
    struct tm tm_buf;
    gmtime_r(&t, &tm_buf);
    if (out_yday) *out_yday = tm_buf.tm_yday;
    if (out_min_of_day) *out_min_of_day = tm_buf.tm_hour * 60 + tm_buf.tm_min;
    return true;
}

int64_t sys_rtc_get_bale_offset(void)
{
    uint32_t calc = sys_crc32(&s_rtc, offsetof(rtc_persist_t, crc32));
    if (s_rtc.magic == RTC_STATE_MAGIC && s_rtc.crc32 == calc) {
        return s_rtc.bale_offset;
    }
    return 0;
}

void sys_rtc_set_bale_offset(int64_t offset)
{
    if (offset < 0) return;
    s_rtc.bale_offset = offset;
    s_rtc.crc32 = sys_crc32(&s_rtc, offsetof(rtc_persist_t, crc32));
}
