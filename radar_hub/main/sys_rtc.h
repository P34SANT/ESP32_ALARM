#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Iran Standard Time (permanent UTC+03:30, no DST) */
#define IRST_OFFSET_S (3 * 3600 + 30 * 60)

typedef struct {
    uint32_t boot_count;
    uint32_t wdt_resets;
    uint32_t brownout_resets;
    uint32_t panic_resets;
    int32_t  last_reset_reason;
    bool     abnormal_reset;
} rtc_boot_info_t;

uint32_t sys_crc32(const void *data, size_t len);

void        sys_rtc_init_on_boot(void);
void        sys_rtc_get_boot_info(rtc_boot_info_t *out);
const char *sys_rtc_reset_name(int reason);

void        sys_rtc_set_unix(int64_t epoch_s, const char *src);
int64_t     sys_rtc_now_unix(void);
bool        sys_rtc_is_synced(void);
const char *sys_rtc_time_src(void);
int64_t     sys_rtc_sync_age_s(void);
void        sys_rtc_fmt(uint32_t ts_unix, uint32_t uptime_s, char *out, size_t out_sz);
bool        sys_rtc_parse_irst(const char *str, int64_t *out_utc);
bool        sys_rtc_get_irst_hm(int *out_yday, int *out_min_of_day);

int64_t     sys_rtc_get_bale_offset(void);
void        sys_rtc_set_bale_offset(int64_t offset);
