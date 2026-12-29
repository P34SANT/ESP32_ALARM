#include "sim800_modem.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "pin_map.h"
#include "sys_rtc.h"
#include "sys_storage.h"
#include "sys_supervisor.h"
#include "actuators.h"
#include "ld2450.h"
#include "cam_spi.h"
#include "radar_png.h"
#include "bale_tls.h"
#include "cmd_dispatch.h"

typedef struct {
    char phone[24];
    char text[160];
} sms_job_t;

typedef struct {
    char key[12];
    char msg[128];
} fault_item_t;

typedef struct {
    char    key[12];
    int64_t last_ms;
} fault_cd_t;

static QueueHandle_t      s_sms_q = NULL;
static QueueHandle_t      s_fault_q = NULL;
static SemaphoreHandle_t  s_uart_mux = NULL;
static portMUX_TYPE       s_stat_lock = portMUX_INITIALIZER_UNLOCKED;

static volatile bool      s_paused = false;
static bool               s_uart_installed = false;
static bool               s_modem_inited = false;
static bool               s_gprs_up = false;
static bool               s_tcp_open = false;

static volatile bool      s_ring_pending = false;
static volatile bool      s_clip_ready = false;
static volatile bool      s_sms_pending = false;
static volatile bool      s_intrusion_pending = false;
static volatile bool      s_force_bale_test = false;
static volatile bool      s_req_live_start = false;
static volatile bool      s_req_live_stop = false;
static volatile fsm_alert_info_t s_last_alert;
static char               s_clip_num[28] = "";

static bool               s_live_active = false;
static int64_t            s_live_chat_id = 0;
static int64_t            s_live_msg_id = 0;
static int64_t            s_live_end_ms = 0;
static int64_t            s_live_next_edit_ms = 0;
static int                s_low_vbat_streak = 0;
static fault_cd_t         s_fault_cds[6];

static modem_status_t     s_stat = { .state = "INIT", .last_err = "BOOT" };

static void set_err(const char *e)
{
    portENTER_CRITICAL(&s_stat_lock);
    strlcpy(s_stat.last_err, e ? e : "", sizeof(s_stat.last_err));
    portEXIT_CRITICAL(&s_stat_lock);
}

static void attach_uart(void)
{
    if (s_uart_installed) return;
    uart_config_t ucfg = {
        .baud_rate = SIM800_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(SIM800_UART_NUM, 4096, 2048, 0, NULL, 0) == ESP_OK) {
        uart_param_config(SIM800_UART_NUM, &ucfg);
        uart_set_pin(SIM800_UART_NUM, PIN_SIM800_TX, PIN_SIM800_RX,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        s_uart_installed = true;
    }
}

static void detach_uart(void)
{
    if (!s_uart_installed) return;
    uart_driver_delete(SIM800_UART_NUM);
    s_uart_installed = false;
    gpio_reset_pin(PIN_SIM800_TX);
    gpio_reset_pin(PIN_SIM800_RX);
    gpio_set_direction(PIN_SIM800_TX, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_SIM800_TX, GPIO_PULLUP_ONLY);
    gpio_set_direction(PIN_SIM800_RX, GPIO_MODE_INPUT);
    gpio_set_pull_mode(PIN_SIM800_RX, GPIO_FLOATING);
}

/* Watch for asynchronous URCs inside line responses */
static void inspect_urc_line(const char *line)
{
    if (strstr(line, "RING")) {
        s_ring_pending = true;
    } else if (strncmp(line, "+CLIP:", 6) == 0) {
        const char *q1 = strchr(line, '"');
        if (q1) {
            const char *q2 = strchr(q1 + 1, '"');
            if (q2 && q2 > q1 + 1) {
                size_t l = (size_t)(q2 - (q1 + 1));
                if (l >= sizeof(s_clip_num)) l = sizeof(s_clip_num) - 1;
                memcpy(s_clip_num, q1 + 1, l);
                s_clip_num[l] = '\0';
                s_clip_ready = true;
            }
        }
    } else if (strstr(line, "+CMTI:")) {
        s_sms_pending = true;
    } else if (strcmp(line, "CLOSED") == 0 || strstr(line, "+PDP: DEACT")) {
        s_tcp_open = false;
        if (strstr(line, "DEACT")) s_gprs_up = false;
    } else if (strcmp(line, "RDY") == 0) {
        s_modem_inited = false;
        s_gprs_up = false;
        s_tcp_open = false;
    }
}

static int uart_read_line(char *out, size_t max_len, int timeout_ms)
{
    size_t pos = 0;
    int64_t end_ms = esp_timer_get_time() / 1000LL + timeout_ms;
    while ((esp_timer_get_time() / 1000LL) < end_ms) {
        uint8_t b = 0;
        int n = uart_read_bytes(SIM800_UART_NUM, &b, 1, pdMS_TO_TICKS(25));
        if (n <= 0) {
            sup_kick(SUP_MODEM);
            continue;
        }
        if (b == '\r') continue;
        if (b == '\n') {
            out[pos] = '\0';
            if (pos > 0) {
                inspect_urc_line(out);
                return (int)pos;
            }
            continue;
        }
        if (pos + 1 < max_len) out[pos++] = (char)b;
    }
    out[pos] = '\0';
    return (int)pos;
}

static void drain_pending_urcs(void)
{
    char line[160];
    while (1) {
        size_t avail = 0;
        uart_get_buffered_data_len(SIM800_UART_NUM, &avail);
        if (avail == 0) break;
        if (uart_read_line(line, sizeof(line), 40) <= 0) break;
    }
}

static int at_cmd(const char *cmd, const char *expect, char *resp, int resp_sz, int timeout_ms)
{
    drain_pending_urcs();
    if (cmd && cmd[0]) {
        uart_write_bytes(SIM800_UART_NUM, cmd, strlen(cmd));
        uart_write_bytes(SIM800_UART_NUM, "\r\n", 2);
    }
    int total = 0;
    resp[0] = '\0';
    int64_t end_ms = esp_timer_get_time() / 1000LL + timeout_ms;
    while ((esp_timer_get_time() / 1000LL) < end_ms && total < resp_sz - 1) {
        sup_kick(SUP_MODEM);
        int n = uart_read_bytes(SIM800_UART_NUM, (uint8_t *)resp + total,
                                resp_sz - 1 - total, pdMS_TO_TICKS(40));
        if (n > 0) {
            total += n;
            resp[total] = '\0';
            if (strstr(resp, "RING")) s_ring_pending = true;
            if (strstr(resp, "+CMTI:")) s_sms_pending = true;
            if (expect && strstr(resp, expect)) return total;
            if (strstr(resp, "ERROR")) return total;
        }
    }
    return total;
}

/* ---------- Raw TCP Transport Callbacks for bale_tls ---------- */

static bool sim_tcp_open(void *ctx, const char *host, uint16_t port)
{
    (void)ctx;
    if (!s_gprs_up) return false;
    char cmd[96], resp[160];
    snprintf(cmd, sizeof(cmd), "AT+CIPSTART=\"TCP\",\"%s\",\"%u\"", host, (unsigned)port);
    at_cmd("AT+CIPCLOSE=1", "OK", resp, sizeof(resp), 1000);
    s_tcp_open = false;
    uart_flush_input(SIM800_UART_NUM);
    uart_write_bytes(SIM800_UART_NUM, cmd, strlen(cmd));
    uart_write_bytes(SIM800_UART_NUM, "\r\n", 2);

    char line[160];
    int64_t end_ms = esp_timer_get_time() / 1000LL + 20000;
    while ((esp_timer_get_time() / 1000LL) < end_ms) {
        sup_kick(SUP_MODEM);
        if (uart_read_line(line, sizeof(line), 500) <= 0) continue;
        if (strstr(line, "CONNECT OK") || strstr(line, "ALREADY CONNECT")) {
            s_tcp_open = true;
            return true;
        }
        if (strstr(line, "CONNECT FAIL") || strstr(line, "ERROR") || strstr(line, "CLOSED")) {
            return false;
        }
    }
    return false;
}

static int sim_tcp_send(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    if (!s_tcp_open || !data || len == 0) return -1;
    size_t sent = 0;
    char cmd[32], line[96];

    while (sent < len) {
        size_t chunk = len - sent;
        if (chunk > 512) chunk = 512; /* Safe chunk for SIM800C 2G buffer */
        drain_pending_urcs();
        snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%u\r\n", (unsigned)chunk);
        uart_write_bytes(SIM800_UART_NUM, cmd, strlen(cmd));

        /* Wait for '>' prompt (raw char check because '>' has no newline!) */
        bool got_prompt = false;
        int64_t p_end = esp_timer_get_time() / 1000LL + 5000;
        char pbuf[64] = "";
        int ppos = 0;
        while ((esp_timer_get_time() / 1000LL) < p_end) {
            sup_kick(SUP_MODEM);
            uint8_t b = 0;
            if (uart_read_bytes(SIM800_UART_NUM, &b, 1, pdMS_TO_TICKS(30)) > 0) {
                if (b == '>') { got_prompt = true; break; }
                if (ppos + 1 < (int)sizeof(pbuf)) { pbuf[ppos++] = (char)b; pbuf[ppos] = '\0'; }
                if (strstr(pbuf, "ERROR") || strstr(pbuf, "CLOSED") || strstr(pbuf, "FAIL")) {
                    s_tcp_open = false;
                    return -1;
                }
            }
        }
        if (!got_prompt) { s_tcp_open = false; return -1; }

        uart_write_bytes(SIM800_UART_NUM, data + sent, chunk);

        bool send_ok = false;
        int64_t s_end = esp_timer_get_time() / 1000LL + 15000;
        while ((esp_timer_get_time() / 1000LL) < s_end) {
            sup_kick(SUP_MODEM);
            if (uart_read_line(line, sizeof(line), 400) <= 0) continue;
            if (strstr(line, "SEND OK")) { send_ok = true; break; }
            if (strstr(line, "SEND FAIL") || strstr(line, "CLOSED") || strstr(line, "ERROR")) {
                s_tcp_open = false;
                return -1;
            }
        }
        if (!send_ok) { s_tcp_open = false; return -1; }
        sent += chunk;
    }
    return (int)sent;
}

/* CRITICAL: Binary-safe AT+CIPRXGET=2 reader (NEVER treats TLS bytes as C strings!) */
static int sim_tcp_recv(void *ctx, uint8_t *buf, size_t max_len, int timeout_ms)
{
    (void)ctx;
    if (!s_tcp_open) return -1;
    size_t want = (max_len > 512) ? 512 : max_len;
    char cmd[32], line[128];
    int64_t end_ms = esp_timer_get_time() / 1000LL + timeout_ms;

    while ((esp_timer_get_time() / 1000LL) < end_ms) {
        sup_kick(SUP_MODEM);
        if (!s_tcp_open) return -1;

        drain_pending_urcs();
        snprintf(cmd, sizeof(cmd), "AT+CIPRXGET=2,%u\r\n", (unsigned)want);
        uart_write_bytes(SIM800_UART_NUM, cmd, strlen(cmd));

        int got = -1;
        int64_t h_end = esp_timer_get_time() / 1000LL + 1500;
        while ((esp_timer_get_time() / 1000LL) < h_end) {
            sup_kick(SUP_MODEM);
            int l = uart_read_line(line, sizeof(line), 150);
            if (l <= 0) continue;
            if (strncmp(line, "+CIPRXGET: 2,", 13) == 0) {
                int rem = 0;
                sscanf(line + 13, "%d,%d", &got, &rem);
                break;
            }
            if (strcmp(line, "OK") == 0) { got = 0; break; }
            if (strstr(line, "CLOSED") || strstr(line, "ERROR")) {
                s_tcp_open = false;
                return -1;
            }
        }

        if (got < 0) continue;
        if (got == 0) {
            vTaskDelay(pdMS_TO_TICKS(80));
            continue;
        }
        if ((size_t)got > want) got = (int)want;

        /* Read exact raw binary bytes! */
        int read_total = 0;
        int64_t d_end = esp_timer_get_time() / 1000LL + 3000;
        while (read_total < got && (esp_timer_get_time() / 1000LL) < d_end) {
            int n = uart_read_bytes(SIM800_UART_NUM, buf + read_total,
                                    (size_t)(got - read_total), pdMS_TO_TICKS(100));
            if (n > 0) read_total += n;
        }

        /* Drain trailing \r\nOK\r\n */
        int64_t ok_end = esp_timer_get_time() / 1000LL + 400;
        while ((esp_timer_get_time() / 1000LL) < ok_end) {
            if (uart_read_line(line, sizeof(line), 80) <= 0) continue;
            if (strcmp(line, "OK") == 0) break;
        }
        return (read_total == got) ? read_total : -1;
    }
    return 0; /* No data within timeout (normal WANT_READ) */
}

static void sim_tcp_close(void *ctx)
{
    (void)ctx;
    if (s_tcp_open && s_uart_installed) {
        char resp[96];
        at_cmd("AT+CIPCLOSE=1", "OK", resp, sizeof(resp), 1200);
    }
    s_tcp_open = false;
}

static void sim_kick(void *ctx)
{
    (void)ctx;
    sup_kick(SUP_MODEM);
}

/* ---------- Modem Init, Health, RTC Sync & GPRS ---------- */

static void sync_rtc_from_cclk(const char *src_tag)
{
    char resp[128];
    at_cmd("AT+CCLK?", "OK", resp, sizeof(resp), 500);
    const char *p = strstr(resp, "+CCLK: \"");
    if (!p) return;
    int yy = 0, mo = 0, dd = 0, hh = 0, mm = 0, ss = 0;
    if (sscanf(p + 8, "%d/%d/%d,%d:%d:%d", &yy, &mo, &dd, &hh, &mm, &ss) == 6 && yy >= 25 && yy <= 99) {
        int year = 2000 + yy;
        int y = year - (mo <= 2 ? 1 : 0);
        int era = y / 400;
        int yoe = y - era * 400;
        int doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + dd - 1;
        int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        int64_t days = (int64_t)era * 146097LL + (int64_t)doe - 719468LL;
        /* Adjust Irancell local +03:30 quarter-hours (+14) if present */
        int tz_q = 0;
        const char *qsign = strpbrk(p + 25, "+-");
        if (qsign) tz_q = atoi(qsign);
        int64_t epoch = days * 86400LL + hh * 3600LL + mm * 60LL + ss - (int64_t)tz_q * 900LL;
        sys_rtc_set_unix(epoch, src_tag);
    }
}

static void try_sntp_fallback_locked(const char *apn)
{
    char resp[192], cmd[96];
    at_cmd("AT+SAPBR=3,1,\"CONTYPE\",\"GPRS\"", "OK", resp, sizeof(resp), 1000);
    snprintf(cmd, sizeof(cmd), "AT+SAPBR=3,1,\"APN\",\"%s\"", (apn && apn[0]) ? apn : "mtnirancell");
    at_cmd(cmd, "OK", resp, sizeof(resp), 1000);
    at_cmd("AT+SAPBR=1,1", "OK", resp, sizeof(resp), 8000);
    at_cmd("AT+CNTPCID=1", "OK", resp, sizeof(resp), 1000);
    at_cmd("AT+CNTP=\"ir.pool.ntp.org\",14", "OK", resp, sizeof(resp), 1000);
    at_cmd("AT+CNTP", "+CNTP:", resp, sizeof(resp), 7000);
    if (strstr(resp, "+CNTP: 1")) {
        sync_rtc_from_cclk("SNTP");
    }
    at_cmd("AT+SAPBR=0,1", "OK", resp, sizeof(resp), 2000);
}

static bool init_modem_locked(void)
{
    char resp[160];
    bool ok = false;
    for (int i = 0; i < 3; ++i) {
        at_cmd("AT", "OK", resp, sizeof(resp), 400);
        if (strstr(resp, "OK")) { ok = true; break; }
    }
    if (!ok) {
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.online = false;
        strlcpy(s_stat.state, "OFFLINE", sizeof(s_stat.state));
        portEXIT_CRITICAL(&s_stat_lock);
        return false;
    }
    at_cmd("ATE0", "OK", resp, sizeof(resp), 400);
    at_cmd("AT+CMEE=1", "OK", resp, sizeof(resp), 400);
    at_cmd("AT+CMGF=1", "OK", resp, sizeof(resp), 400);
    at_cmd("AT+CLIP=1", "OK", resp, sizeof(resp), 400);
    /* Persist Iranian NITZ enable once (AT+CLTS=1 + AT&W) */
    at_cmd("AT+CLTS?", "OK", resp, sizeof(resp), 400);
    if (!strstr(resp, "+CLTS: 1")) {
        at_cmd("AT+CLTS=1", "OK", resp, sizeof(resp), 500);
        at_cmd("AT&W", "OK", resp, sizeof(resp), 800);
    }
    at_cmd("AT+CNMI=2,1,0,0,0", "OK", resp, sizeof(resp), 400);
    at_cmd("AT+CIPRXGET=1", "OK", resp, sizeof(resp), 400);
    s_modem_inited = true;
    return true;
}

static void poll_health_locked(void)
{
    char resp[160];
    if (!s_modem_inited && !init_modem_locked()) return;
    at_cmd("AT", "OK", resp, sizeof(resp), 400);
    if (!strstr(resp, "OK")) {
        s_modem_inited = false;
        s_gprs_up = false;
        s_tcp_open = false;
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.online = false;
        s_stat.gprs_up = false;
        strlcpy(s_stat.state, "OFFLINE", sizeof(s_stat.state));
        portEXIT_CRITICAL(&s_stat_lock);
        return;
    }

    int vbat = 0, csq = 0, creg = -1;
    at_cmd("AT+CBC", "OK", resp, sizeof(resp), 400);
    const char *p = strstr(resp, "+CBC:");
    if (p) { int a = 0, b = 0; if (sscanf(p, "+CBC: %d,%d,%d", &a, &b, &vbat) < 3) vbat = 0; }
    at_cmd("AT+CPIN?", "OK", resp, sizeof(resp), 400);
    bool cpin = (strstr(resp, "READY") != NULL);
    at_cmd("AT+CSQ", "OK", resp, sizeof(resp), 400);
    p = strstr(resp, "+CSQ:");
    if (p) sscanf(p, "+CSQ: %d", &csq);
    at_cmd("AT+CREG?", "OK", resp, sizeof(resp), 400);
    p = strstr(resp, "+CREG:");
    if (p) { int n = 0; sscanf(p, "+CREG: %d,%d", &n, &creg); }

    if (!sys_rtc_is_synced() && (creg == 1 || creg == 5)) {
        sync_rtc_from_cclk("NITZ");
    }

    if (vbat > 0 && vbat < 3600) {
        s_low_vbat_streak++;
        if (s_low_vbat_streak == 2) {
            char vmsg[64];
            snprintf(vmsg, sizeof(vmsg), "FAULT: Low SIM800 VBAT (%dmV)", vbat);
            sim800_modem_notify_fault("vbat", vmsg);
        }
    } else {
        s_low_vbat_streak = 0;
    }

    portENTER_CRITICAL(&s_stat_lock);
    s_stat.online = true;
    s_stat.vbat_mv = vbat;
    s_stat.csq = csq;
    s_stat.cpin_ready = cpin;
    s_stat.creg_stat = creg;
    strlcpy(s_stat.state, (creg == 1 || creg == 5) ? "REG_OK" : "NO_NET", sizeof(s_stat.state));
    portEXIT_CRITICAL(&s_stat_lock);
}

static bool bring_up_gprs_locked(const char *apn)
{
    char resp[192], cmd[96];
    bale_tls_reset();
    s_gprs_up = false;

    at_cmd("AT+CGATT?", "OK", resp, sizeof(resp), 1500);
    if (!strstr(resp, "+CGATT: 1")) {
        at_cmd("AT+CGATT=1", "OK", resp, sizeof(resp), 15000);
        if (!strstr(resp, "OK")) {
            set_err("CGATT_FAIL");
            portENTER_CRITICAL(&s_stat_lock);
            s_stat.gprs_up = false;
            s_stat.ip[0] = '\0';
            portEXIT_CRITICAL(&s_stat_lock);
            return false;
        }
    }

    at_cmd("AT+CIPSHUT", "SHUT OK", resp, sizeof(resp), 5000);
    at_cmd("AT+CIPMUX=0", "OK", resp, sizeof(resp), 1000);
    at_cmd("AT+CIPRXGET=1", "OK", resp, sizeof(resp), 1000);
    snprintf(cmd, sizeof(cmd), "AT+CSTT=\"%s\",\"\",\"\"", (apn && apn[0]) ? apn : "mtnirancell");
    at_cmd(cmd, "OK", resp, sizeof(resp), 3000);
    if (!strstr(resp, "OK")) { set_err("CSTT_FAIL"); return false; }

    at_cmd("AT+CIICR", "OK", resp, sizeof(resp), 25000);
    if (!strstr(resp, "OK")) { set_err("CIICR_FAIL"); return false; }

    at_cmd("AT+CIFSR", ".", resp, sizeof(resp), 2500);
    char ip[20] = "";
    const char *p = resp;
    while (*p && !isdigit((unsigned char)*p)) p++;
    size_t i = 0;
    while (*p && (isdigit((unsigned char)*p) || *p == '.') && i + 1 < sizeof(ip)) ip[i++] = *p++;
    ip[i] = '\0';
    if (strlen(ip) < 7 || strstr(resp, "ERROR")) {
        set_err("CIFSR_FAIL");
        return false;
    }

    s_gprs_up = true;
    portENTER_CRITICAL(&s_stat_lock);
    s_stat.gprs_up = true;
    strlcpy(s_stat.ip, ip, sizeof(s_stat.ip));
    portEXIT_CRITICAL(&s_stat_lock);
    set_err("GPRS_OK");
    return true;
}

/* ---------- SMS Send / Receive ---------- */

static bool send_sms_locked(const char *phone, const char *text)
{
    if (!phone || !phone[0] || !text) return false;
    char resp[192], cmd[48];
    at_cmd("AT+CMGF=1", "OK", resp, sizeof(resp), 600);
    snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"", phone);
    at_cmd(cmd, ">", resp, sizeof(resp), 3500);
    if (!strchr(resp, '>')) return false;
    uart_write_bytes(SIM800_UART_NUM, text, strlen(text));
    uint8_t cz = 0x1A;
    uart_write_bytes(SIM800_UART_NUM, &cz, 1);
    at_cmd("", "+CMGS:", resp, sizeof(resp), 12000);
    bool ok = (strstr(resp, "+CMGS:") != NULL);
    if (ok) {
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.sms_sent++;
        portEXIT_CRITICAL(&s_stat_lock);
        evlog_append(EV_SMS_OUT, 1, 0, phone);
    }
    return ok;
}

static void queue_sms(const char *phone, const char *text)
{
    if (!s_sms_q || !phone || !phone[0] || !text) return;
    sms_job_t j;
    memset(&j, 0, sizeof(j));
    strlcpy(j.phone, phone, sizeof(j.phone));
    strlcpy(j.text, text, sizeof(j.text));
    xQueueSend(s_sms_q, &j, 0);
}

static void poll_sms_locked(void)
{
    static char resp[1536];
    s_sms_pending = false;
    at_cmd("AT+CMGF=1", "OK", resp, 128, 500);
    if (!strstr(resp, "OK")) return;
    at_cmd("AT+CMGL=\"REC UNREAD\"", "\r\nOK", resp, sizeof(resp), 2500);
    if (!strstr(resp, "+CMGL:")) return;

    bool saw_any = false;
    const char *p = resp;
    while ((p = strstr(p, "+CMGL:")) != NULL) {
        saw_any = true;
        const char *eol = strchr(p, '\n');
        if (!eol) break;
        char sender[32] = "";
        int qc = 0;
        const char *s = p;
        while (s < eol) {
            if (*s == '"') {
                qc++; s++;
                if (qc == 3) {
                    size_t i = 0;
                    while (s < eol && *s != '"' && i + 1 < sizeof(sender)) sender[i++] = *s++;
                    sender[i] = '\0';
                    break;
                }
            } else s++;
        }
        const char *bs = eol + 1;
        while (*bs == '\r' || *bs == ' ' || *bs == '\t') bs++;
        const char *be = bs;
        while (*be && *be != '\r' && *be != '\n') be++;
        char body[128];
        size_t bl = (size_t)(be - bs);
        if (bl >= sizeof(body)) bl = sizeof(body) - 1;
        memcpy(body, bs, bl);
        body[bl] = '\0';
        while (bl > 0 && isspace((unsigned char)body[bl - 1])) body[--bl] = '\0';

        admin_entry_t adm;
        if (sec_cfg_find_by_phone(sender, &adm, NULL) && (adm.flags & ADM_F_CAN_CTRL)) {
            evlog_append(EV_SMS_IN, 1, 0, body);
            cmd_reply_t rep;
            if (cmd_dispatch_exec("SMS", &adm, body, true, &rep)) {
                if (rep.action == CMD_ACT_REBOOT) {
                    send_sms_locked(adm.phone, rep.text);
                    at_cmd("AT+CMGD=1,4", "OK", resp, 128, 2000);
                    vTaskDelay(pdMS_TO_TICKS(500));
                    esp_restart();
                } else if (rep.action == CMD_ACT_REPLY_TEXT && rep.text[0]) {
                    /* Truncate to single GSM SMS segment safely */
                    rep.text[156] = '\0';
                    queue_sms(adm.phone, rep.text);
                } else {
                    queue_sms(adm.phone, "Use Bale bot for /radar and /photo.");
                }
            }
        } else {
            portENTER_CRITICAL(&s_stat_lock);
            s_stat.sms_blocked++;
            portEXIT_CRITICAL(&s_stat_lock);
            evlog_append(EV_SMS_BLK, 0, 0, sender);
        }
        p = (*be) ? (be + 1) : be;
    }

    if (saw_any) at_cmd("AT+CMGD=1,4", "OK", resp, 128, 2500);
}

/* ---------- Voice Call Handling (Admin Auto-Answer + Escalation) ---------- */

static void handle_incoming_call_locked(const sec_config_t *cfg)
{
    int64_t wait_end = esp_timer_get_time() / 1000LL + 1500;
    while (!s_clip_ready && (esp_timer_get_time() / 1000LL) < wait_end) {
        char line[128];
        uart_read_line(line, sizeof(line), 120);
    }

    char num[28];
    strlcpy(num, s_clip_num, sizeof(num));
    s_ring_pending = false;
    s_clip_ready = false;
    s_clip_num[0] = '\0';

    admin_entry_t adm;
    bool allowed = sec_cfg_find_by_phone(num, &adm, NULL);
    char resp[192];

    if (cfg->auto_answer && allowed && (adm.flags & ADM_F_CAN_ANSWER)) {
        bale_tls_reset();
        at_cmd("ATA", "OK", resp, sizeof(resp), 3000);
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.calls_in_ans++;
        portEXIT_CRITICAL(&s_stat_lock);
        evlog_append(EV_CALL_IN_ANS, 1, 0, adm.name);

        int64_t max_end = esp_timer_get_time() / 1000LL + 180000;
        while ((esp_timer_get_time() / 1000LL) < max_end && !s_paused) {
            sup_kick(SUP_MODEM);
            vTaskDelay(pdMS_TO_TICKS(1000));
            at_cmd("AT+CLCC", "OK", resp, sizeof(resp), 600);
            if (!strstr(resp, "+CLCC:")) break;
        }
        at_cmd("ATH", "OK", resp, sizeof(resp), 1500);
    } else {
        at_cmd("ATH", "OK", resp, sizeof(resp), 1500);
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.calls_in_rej++;
        portEXIT_CRITICAL(&s_stat_lock);
        evlog_append(EV_CALL_IN_REJ, allowed ? 1 : 0, 0, num);
    }
}

static void place_escalation_calls_locked(const sec_config_t *cfg)
{
    bale_tls_reset();
    char cmd[40], resp[192];

    for (int pr = 1; pr <= SEC_MAX_ADMINS; ++pr) {
        for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
            const admin_entry_t *a = &cfg->admins[i];
            if ((a->flags & (ADM_F_ACTIVE | ADM_F_ALERT_CALL)) != (ADM_F_ACTIVE | ADM_F_ALERT_CALL)) continue;
            if (a->call_priority != pr || !a->phone[0]) continue;

            snprintf(cmd, sizeof(cmd), "ATD%s;", a->phone);
            at_cmd(cmd, "OK", resp, sizeof(resp), 3000);
            portENTER_CRITICAL(&s_stat_lock);
            s_stat.calls_out++;
            portEXIT_CRITICAL(&s_stat_lock);

            bool answered = false;
            int64_t end_ms = esp_timer_get_time() / 1000LL + (int64_t)cfg->call_ring_s * 1000LL;
            while ((esp_timer_get_time() / 1000LL) < end_ms && !s_paused) {
                sup_kick(SUP_MODEM);
                vTaskDelay(pdMS_TO_TICKS(1000));
                at_cmd("AT+CLCC", "OK", resp, sizeof(resp), 700);
                const char *cl = strstr(resp, "+CLCC:");
                if (!cl) break;
                int id = 0, dir = 0, stat = -1;
                if (sscanf(cl, "+CLCC: %d,%d,%d", &id, &dir, &stat) == 3 && stat == 0) {
                    answered = true;
                    break;
                }
            }
            at_cmd("ATH", "OK", resp, sizeof(resp), 1500);
            evlog_append(EV_CALL_OUT, (int16_t)pr, answered ? 1 : 0, a->name);
            if (answered) return;
        }
    }
}

static void handle_intrusion_locked(const sec_config_t *cfg)
{
    fsm_alert_info_t info = s_last_alert;
    s_intrusion_pending = false;
    /* Yield live view immediately on intrusion */
    if (s_live_active) {
        s_live_active = false;
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.live_active = false;
        portEXIT_CRITICAL(&s_stat_lock);
    }

    /* Check AE/AWB-invariant visual column score against LD2450 target angle */
    cam_vision_t vis;
    memset(&vis, 0, sizeof(vis));
    bool has_vis = cam_spi_get_vision(&vis);
    const char *vis_tag = "VIS:--";
    if (has_vis && vis.bg_frames >= 2) {
        float ang = (info.y_mm > 0) ? (atan2f((float)info.x_mm, (float)info.y_mm) * 57.29578f) : 0.0f;
        uint8_t col_score = (ang < -15.0f) ? vis.vis_left : ((ang > 15.0f) ? vis.vis_right : vis.vis_center);
        vis_tag = (col_score >= 25) ? "VIS:MATCH" : "VIS:LOW";
    }

    char cap[168];
    snprintf(cap, sizeof(cap), "INTRUSION! src=%u n=%u pos=(%d,%d)mm %s",
             (unsigned)info.src, (unsigned)info.inside_count,
             (int)info.x_mm, (int)info.y_mm, vis_tag);

    /* Step A: Bale Radar PNG + Pre-Trigger Ring Photo + Lamp Pre-Warm + Live Photo */
    if (cfg->auto_bale && cfg->bale_enabled && cfg->bale_token[0] && s_gprs_up) {
        ld_snapshot_t ls;
        ld2450_get_snapshot(&ls);
        modem_status_t ms;
        sim800_modem_get_status(&ms);
        bool lamp = false, siren = false;
        actuators_get_state(&lamp, &siren, NULL);

        const uint8_t *png = NULL;
        size_t png_len = 0;
        bool has_png = radar_png_build(&ls, cfg, ms.csq, ms.online, lamp, siren, &png, &png_len);

        for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
            const admin_entry_t *a = &cfg->admins[i];
            if ((a->flags & (ADM_F_ACTIVE | ADM_F_ALERT_BALE)) != (ADM_F_ACTIVE | ADM_F_ALERT_BALE)) continue;
            if (a->bale_id == 0) continue;
            if (has_png) bale_tls_send_photo_buf(cfg->bale_token, a->bale_id, "radar.png", "image/png", png, png_len, cap);
            if (cfg->pre_photo_en && has_vis && vis.ring_count > 0) {
                bale_tls_send_ring_photo(cfg->bale_token, a->bale_id, 2, "Pre-trigger (T-1.5s)");
            }
        }

        /* 500 ms lamp pre-warm so OV2640 AE settles for a clear intrusion shot */
        vTaskDelay(pdMS_TO_TICKS(500));
        bool use_flash = (!lamp && vis.dark_flag);
        for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
            const admin_entry_t *a = &cfg->admins[i];
            if ((a->flags & (ADM_F_ACTIVE | ADM_F_ALERT_BALE)) != (ADM_F_ACTIVE | ADM_F_ALERT_BALE)) continue;
            if (a->bale_id == 0) continue;
            bale_tls_send_cam_photo(cfg->bale_token, a->bale_id, use_flash, "INTRUSION live photo");
        }
    }

    /* Step B: SMS Alerts */
    if (cfg->auto_sms) {
        for (int i = 0; i < SEC_MAX_ADMINS; ++i) {
            const admin_entry_t *a = &cfg->admins[i];
            if ((a->flags & (ADM_F_ACTIVE | ADM_F_ALERT_SMS)) != (ADM_F_ACTIVE | ADM_F_ALERT_SMS)) continue;
            if (a->phone[0]) send_sms_locked(a->phone, cap);
        }
    }

    /* Step C: Escalating Voice Calls */
    if (cfg->auto_call) {
        place_escalation_calls_locked(cfg);
    }
}

static void start_live_view_locked(const sec_config_t *cfg, int64_t chat_id)
{
    if (!cfg || !cfg->bale_token[0] || chat_id == 0) return;
    ld_snapshot_t ls;
    ld2450_get_snapshot(&ls);
    modem_status_t ms;
    sim800_modem_get_status(&ms);
    bool lamp = false, siren = false;
    actuators_get_state(&lamp, &siren, NULL);
    cam_vision_t vis;
    cam_spi_get_cached_vision(&vis);

    static char lbuf[1024];
    radar_format_live_blocks(&ls, cfg, ms.csq, lamp, siren, &vis, lbuf, sizeof(lbuf));
    int64_t mid = 0;
    if (bale_tls_send_text_id(cfg->bale_token, chat_id, lbuf, KB_LIVE, &mid) && mid > 0) {
        int64_t now_ms = esp_timer_get_time() / 1000LL;
        s_live_active = true;
        s_live_chat_id = chat_id;
        s_live_msg_id = mid;
        s_live_end_ms = now_ms + 300000LL; /* 5-min safety auto-stop */
        s_live_next_edit_ms = now_ms + 1800LL;
        portENTER_CRITICAL(&s_stat_lock);
        s_stat.live_active = true;
        portEXIT_CRITICAL(&s_stat_lock);
    } else {
        bale_tls_send_text(cfg->bale_token, chat_id, "Failed starting live view.", KB_MAIN);
    }
}

static void stop_live_view_locked(const sec_config_t *cfg, const char *reason)
{
    int64_t cid = s_live_chat_id;
    s_live_active = false;
    s_live_msg_id = 0;
    portENTER_CRITICAL(&s_stat_lock);
    s_stat.live_active = false;
    portEXIT_CRITICAL(&s_stat_lock);
    if (cid && cfg && cfg->bale_token[0] && s_gprs_up) {
        bale_tls_send_text(cfg->bale_token, cid, reason ? reason : "Live radar stopped.", KB_MAIN);
    }
}

static void fulfill_bale_cmd_locked(const sec_config_t *cfg, const bale_cmd_t *bc)
{
    cmd_reply_t rep;
    if (!cmd_dispatch_exec("BALE", &bc->admin, bc->text, false, &rep)) return;

    if (rep.action == CMD_ACT_LIVE_START) {
        start_live_view_locked(cfg, bc->chat_id);
        return;
    }
    if (rep.action == CMD_ACT_LIVE_STOP) {
        stop_live_view_locked(cfg, "Live radar stopped.");
        return;
    }
    if (rep.action == CMD_ACT_REPLY_TEXT) {
        bale_tls_send_text(cfg->bale_token, bc->chat_id, rep.text, s_live_active ? KB_LIVE : rep.kb);
    } else if (rep.action == CMD_ACT_SEND_RADAR_PNG) {
        ld_snapshot_t ls;
        ld2450_get_snapshot(&ls);
        modem_status_t ms;
        sim800_modem_get_status(&ms);
        bool lamp = false, siren = false;
        actuators_get_state(&lamp, &siren, NULL);
        const uint8_t *png = NULL;
        size_t png_len = 0;
        if (radar_png_build(&ls, cfg, ms.csq, ms.online, lamp, siren, &png, &png_len)) {
            char cap[96];
            snprintf(cap, sizeof(cap), "LD2450 %uHz | %s | %uB PNG",
                     (unsigned)ls.hz, alarm_fsm_state_name(alarm_fsm_get_state()), (unsigned)png_len);
            if (!bale_tls_send_photo_buf(cfg->bale_token, bc->chat_id, "radar.png", "image/png", png, png_len, cap)) {
                bale_tls_send_text(cfg->bale_token, bc->chat_id, "Failed uploading radar PNG.", KB_MAIN);
            }
        } else {
            bale_tls_send_text(cfg->bale_token, bc->chat_id, "Radar PNG encode overflow.", KB_MAIN);
        }
    } else if (rep.action == CMD_ACT_SEND_PRE_PHOTO) {
        if (!bale_tls_send_ring_photo(cfg->bale_token, bc->chat_id, 2, "Pre-trigger ring frame")) {
            bale_tls_send_text(cfg->bale_token, bc->chat_id, "No pre-trigger frame available.", KB_MAIN);
        }
    } else if (rep.action == CMD_ACT_SEND_CAM_PHOTO || rep.action == CMD_ACT_SEND_CAM_FLASH) {
        bool flash = (rep.action == CMD_ACT_SEND_CAM_FLASH);
        if (!bale_tls_send_cam_photo(cfg->bale_token, bc->chat_id, flash, flash ? "OV2640 (flash)" : "OV2640 live")) {
            bale_tls_send_text(cfg->bale_token, bc->chat_id, "Camera capture/upload failed.", KB_MAIN);
        }
    } else if (rep.action == CMD_ACT_REBOOT) {
        bale_tls_send_text(cfg->bale_token, bc->chat_id, rep.text, KB_NONE);
        vTaskDelay(pdMS_TO_TICKS(400));
        esp_restart();
    }
}

/* ---------- Main Single-Owner SIM800C Task ---------- */

static void build_boot_msg(const modem_status_t *st, char *out, size_t out_sz)
{
    rtc_boot_info_t bi;
    sys_rtc_get_boot_info(&bi);
    char tstr[24];
    sys_rtc_fmt((uint32_t)sys_rtc_now_unix(), (uint32_t)(esp_timer_get_time() / 1000000LL), tstr, sizeof(tstr));
    snprintf(out, out_sz,
             "ESP_RADAR BOOT #%lu (%s)\n%s (%s) | %s\nV:%dmV CSQ:%d",
             (unsigned long)bi.boot_count, sys_rtc_reset_name(bi.last_reset_reason),
             tstr, sys_rtc_time_src(),
             alarm_fsm_state_name(alarm_fsm_get_state()),
             st->vbat_mv, st->csq);
}

static void modem_task(void *arg)
{
    (void)arg;
    int64_t next_health_ms = esp_timer_get_time() / 1000LL + 1500;
    int64_t next_sms_ms = next_health_ms + 2500;
    int64_t next_gprs_retry_ms = next_health_ms + 4000;
    int64_t gsm_reg_ms = 0;
    int64_t gprs_up_ms = 0;
    int64_t next_hb_ms = 0;
    int64_t bale_offset = sys_rtc_get_bale_offset();
    bool boot_sms_done = false;
    bool boot_bale_done = false;
    bool sntp_tried = false;
    sms_job_t sjob;
    fault_item_t fitem;

    while (1) {
        sup_kick(SUP_MODEM);
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }

        if (xSemaphoreTake(s_uart_mux, pdMS_TO_TICKS(300)) != pdTRUE) continue;
        attach_uart();
        drain_pending_urcs();

        sec_config_t cfg;
        sec_cfg_get_copy(&cfg);
        int64_t now_ms = esp_timer_get_time() / 1000LL;

        /* 1. Highest priority: incoming call */
        if (s_ring_pending) {
            handle_incoming_call_locked(&cfg);
        }

        /* 2. Health poll (fast 4 s until GSM registers, then 30 s) */
        if (now_ms >= next_health_ms) {
            poll_health_locked();
            modem_status_t hst;
            sim800_modem_get_status(&hst);
            bool hreg = hst.online && (hst.creg_stat == 1 || hst.creg_stat == 5);
            next_health_ms = now_ms + (hreg ? 30000 : 4000);
            if (hreg && gsm_reg_ms == 0) gsm_reg_ms = now_ms;
            if (next_hb_ms == 0 && cfg.heartbeat_hours > 0) {
                next_hb_ms = now_ms + (int64_t)cfg.heartbeat_hours * 3600000LL;
            }
        }

        modem_status_t st;
        sim800_modem_get_status(&st);
        bool reg_ok = st.online && (st.creg_stat == 1 || st.creg_stat == 5);

        /* 3. Configurable boot notification (respects boot_mode & boot_ch) */
        if (reg_ok && (!boot_sms_done || !boot_bale_done)) {
            rtc_boot_info_t bi;
            sys_rtc_get_boot_info(&bi);
            bool should_notify = (cfg.boot_mode == BOOT_ALL) ||
                                 (cfg.boot_mode == BOOT_ERR && bi.abnormal_reset);
            if (!should_notify) {
                boot_sms_done = true;
                boot_bale_done = true;
            } else {
                admin_entry_t owner;
                bool has_owner = sec_cfg_get_owner(&owner);
                int64_t since_reg = gsm_reg_ms ? (now_ms - gsm_reg_ms) : 0;
                char bmsg[160];
                if (has_owner && cfg.boot_ch == BOOT_CH_SMS && !boot_sms_done) {
                    if (sys_rtc_is_synced() || since_reg >= 4000) {
                        build_boot_msg(&st, bmsg, sizeof(bmsg));
                        send_sms_locked(owner.phone, bmsg);
                        boot_sms_done = true;
                        boot_bale_done = true;
                        portENTER_CRITICAL(&s_stat_lock); s_stat.boot_sent = true; portEXIT_CRITICAL(&s_stat_lock);
                    }
                } else if (has_owner && cfg.boot_ch == BOOT_CH_BALE && !boot_bale_done) {
                    if (st.bale_online && owner.bale_id) {
                        build_boot_msg(&st, bmsg, sizeof(bmsg));
                        if (bale_tls_send_text(cfg.bale_token, owner.bale_id, bmsg, KB_MAIN)) {
                            boot_sms_done = true;
                            boot_bale_done = true;
                            portENTER_CRITICAL(&s_stat_lock); s_stat.boot_sent = true; portEXIT_CRITICAL(&s_stat_lock);
                        }
                    } else if (since_reg >= 90000) {
                        boot_sms_done = true;
                        boot_bale_done = true;
                    }
                } else if (has_owner && cfg.boot_ch == BOOT_CH_BOTH) {
                    if (!boot_sms_done && (sys_rtc_is_synced() || since_reg >= 4000)) {
                        build_boot_msg(&st, bmsg, sizeof(bmsg));
                        send_sms_locked(owner.phone, bmsg);
                        boot_sms_done = true;
                        portENTER_CRITICAL(&s_stat_lock); s_stat.boot_sent = true; portEXIT_CRITICAL(&s_stat_lock);
                    }
                    if (!boot_bale_done && st.bale_online && owner.bale_id) {
                        build_boot_msg(&st, bmsg, sizeof(bmsg));
                        if (bale_tls_send_text(cfg.bale_token, owner.bale_id, bmsg, KB_MAIN)) {
                            boot_bale_done = true;
                        }
                    } else if (since_reg >= 90000) {
                        boot_bale_done = true;
                    }
                } else if (has_owner && cfg.boot_ch == BOOT_CH_AUTO && !boot_bale_done) {
                    if (st.bale_online && owner.bale_id) {
                        build_boot_msg(&st, bmsg, sizeof(bmsg));
                        if (bale_tls_send_text(cfg.bale_token, owner.bale_id, bmsg, KB_MAIN)) {
                            boot_sms_done = true;
                            boot_bale_done = true;
                            portENTER_CRITICAL(&s_stat_lock); s_stat.boot_sent = true; portEXIT_CRITICAL(&s_stat_lock);
                        }
                    } else if (since_reg >= 45000) {
                        build_boot_msg(&st, bmsg, sizeof(bmsg));
                        send_sms_locked(owner.phone, bmsg);
                        boot_sms_done = true;
                        boot_bale_done = true;
                        portENTER_CRITICAL(&s_stat_lock); s_stat.boot_sent = true; portEXIT_CRITICAL(&s_stat_lock);
                    }
                }
            }
        }

        /* 4. Pending intrusion escalation */
        if (reg_ok && s_intrusion_pending) {
            if (cfg.auto_bale && cfg.bale_enabled && !s_gprs_up) {
                if (bring_up_gprs_locked(cfg.apn)) gprs_up_ms = now_ms;
            }
            handle_intrusion_locked(&cfg);
        }

        /* 5. Outgoing queued SMS */
        while (reg_ok && xQueueReceive(s_sms_q, &sjob, 0) == pdTRUE) {
            send_sms_locked(sjob.phone, sjob.text);
        }

        /* 5b. Active Fault Alerts (rate-limited to 1 per 15 min per fault key) */
        while (reg_ok && xQueueReceive(s_fault_q, &fitem, 0) == pdTRUE) {
            if (!cfg.fault_alerts) continue;
            admin_entry_t owner;
            if (!sec_cfg_get_owner(&owner)) continue;
            bool delivered = false;
            if (s_gprs_up && cfg.bale_enabled && owner.bale_id) {
                delivered = bale_tls_send_text(cfg.bale_token, owner.bale_id, fitem.msg,
                                               s_live_active ? KB_LIVE : KB_MAIN);
            }
            if (!delivered && owner.phone[0]) {
                delivered = send_sms_locked(owner.phone, fitem.msg);
            }
            if (delivered) {
                portENTER_CRITICAL(&s_stat_lock);
                s_stat.fault_alerts_sent++;
                portEXIT_CRITICAL(&s_stat_lock);
            }
        }

        /* 6. Incoming SMS check */
        if (reg_ok && (s_sms_pending || now_ms >= next_sms_ms)) {
            poll_sms_locked();
            next_sms_ms = now_ms + 6000;
        }

        /* 7. Heartbeat */
        if (reg_ok && cfg.heartbeat_hours > 0 && next_hb_ms > 0 && now_ms >= next_hb_ms) {
            next_hb_ms = now_ms + (int64_t)cfg.heartbeat_hours * 3600000LL;
            admin_entry_t owner;
            if (sec_cfg_get_owner(&owner)) {
                char hb[140];
                snprintf(hb, sizeof(hb), "HEARTBEAT OK | %s | V:%dmV CSQ:%d Heap:%lu",
                         alarm_fsm_state_name(alarm_fsm_get_state()),
                         st.vbat_mv, st.csq, (unsigned long)esp_get_free_heap_size());
                evlog_append(EV_HEARTBEAT, (int16_t)st.vbat_mv, (int16_t)st.csq, "ok");
                if (!(s_gprs_up && cfg.bale_enabled && owner.bale_id &&
                      bale_tls_send_text(cfg.bale_token, owner.bale_id, hb, KB_MAIN))) {
                    send_sms_locked(owner.phone, hb);
                }
            }
        }

        /* 8. Irancell 2G GPRS + SNTP fallback + Raw-TCP Mbed TLS 4.1 Bale polling */
        if (reg_ok && cfg.bale_enabled && cfg.bale_token[0]) {
            if (s_force_bale_test) {
                s_force_bale_test = false;
                if (bring_up_gprs_locked(cfg.apn)) {
                    gprs_up_ms = now_ms;
                    char bot_u[24] = "";
                    bool ok = bale_tls_get_me(cfg.bale_token, bot_u, sizeof(bot_u));
                    char berr[48];
                    bale_tls_last_err(berr, sizeof(berr));
                    portENTER_CRITICAL(&s_stat_lock);
                    s_stat.bale_online = ok;
                    s_stat.tls_ok = ok;
                    if (bot_u[0]) strlcpy(s_stat.bale_user, bot_u, sizeof(s_stat.bale_user));
                    strlcpy(s_stat.last_err, berr, sizeof(s_stat.last_err));
                    portEXIT_CRITICAL(&s_stat_lock);
                }
            } else if (!s_gprs_up && now_ms >= next_gprs_retry_ms) {
                if (bring_up_gprs_locked(cfg.apn)) {
                    gprs_up_ms = now_ms;
                } else {
                    next_gprs_retry_ms = now_ms + 15000;
                }
            } else if (s_gprs_up && !s_ring_pending && !s_intrusion_pending) {
                /* Tier 3 SNTP fallback only if neither NITZ nor Bale HTTPS Date synced after 20 s */
                if (!sntp_tried && !sys_rtc_is_synced() && gprs_up_ms > 0 && (now_ms - gprs_up_ms) >= 20000) {
                    sntp_tried = true;
                    try_sntp_fallback_locked(cfg.apn);
                }

                /* CLI live start/stop hooks */
                if (s_req_live_start) {
                    s_req_live_start = false;
                    admin_entry_t owner;
                    if (sec_cfg_get_owner(&owner) && owner.bale_id) {
                        start_live_view_locked(&cfg, owner.bale_id);
                    }
                }
                if (s_req_live_stop) {
                    s_req_live_stop = false;
                    if (s_live_active) stop_live_view_locked(&cfg, "Live radar stopped.");
                }

                /* Live radar Option A editMessageText loop (manual ON/OFF, 5-min safety cutoff) */
                if (s_live_active) {
                    if (now_ms >= s_live_end_ms) {
                        stop_live_view_locked(&cfg, "Live radar auto-stopped (5 min limit).");
                    } else if (now_ms >= s_live_next_edit_ms) {
                        ld_snapshot_t ls;
                        ld2450_get_snapshot(&ls);
                        bool lamp = false, siren = false;
                        actuators_get_state(&lamp, &siren, NULL);
                        cam_vision_t vis;
                        cam_spi_get_cached_vision(&vis);
                        static char lbuf[1024];
                        radar_format_live_blocks(&ls, &cfg, st.csq, lamp, siren, &vis, lbuf, sizeof(lbuf));
                        if (bale_tls_edit_text(cfg.bale_token, s_live_chat_id, s_live_msg_id, lbuf)) {
                            portENTER_CRITICAL(&s_stat_lock);
                            s_stat.live_edits++;
                            portEXIT_CRITICAL(&s_stat_lock);
                        }
                        s_live_next_edit_ms = (esp_timer_get_time() / 1000LL) + 1800LL;
                    }
                }

                bale_cmd_t cmds[2];
                uint32_t blk_inc = 0;
                int64_t prev_off = bale_offset;
                int n = bale_tls_get_updates(cfg.bale_token, &bale_offset, s_live_active ? 1 : 8, cmds, 2, &blk_inc);
                if (bale_offset != prev_off) {
                    sys_rtc_set_bale_offset(bale_offset);
                }
                char berr[48];
                bale_tls_last_err(berr, sizeof(berr));
                if (blk_inc > 0) {
                    portENTER_CRITICAL(&s_stat_lock);
                    s_stat.bale_blocked += blk_inc;
                    portEXIT_CRITICAL(&s_stat_lock);
                    evlog_append(EV_BALE_BLK, (int16_t)blk_inc, 0, "non_admin");
                }
                if (n >= 0) {
                    portENTER_CRITICAL(&s_stat_lock);
                    s_stat.bale_online = true;
                    s_stat.tls_ok = true;
                    strlcpy(s_stat.last_err, "OK", sizeof(s_stat.last_err));
                    portEXIT_CRITICAL(&s_stat_lock);
                    for (int i = 0; i < n; ++i) {
                        fulfill_bale_cmd_locked(&cfg, &cmds[i]);
                    }
                } else {
                    portENTER_CRITICAL(&s_stat_lock);
                    s_stat.bale_online = false;
                    strlcpy(s_stat.last_err, berr, sizeof(s_stat.last_err));
                    portEXIT_CRITICAL(&s_stat_lock);
                    if (!s_gprs_up) next_gprs_retry_ms = now_ms + 15000;
                }
            }
        }

        xSemaphoreGive(s_uart_mux);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

void sim800_modem_init(void)
{
    s_uart_mux = xSemaphoreCreateMutex();
    s_sms_q = xQueueCreate(6, sizeof(sms_job_t));
    s_fault_q = xQueueCreate(4, sizeof(fault_item_t));
    memset(s_fault_cds, 0, sizeof(s_fault_cds));

    bale_transport_t tr = {
        .tcp_open = sim_tcp_open,
        .tcp_send = sim_tcp_send,
        .tcp_recv = sim_tcp_recv,
        .tcp_close = sim_tcp_close,
        .kick = sim_kick,
        .ctx = NULL,
    };
    bale_tls_init(&tr);

    xTaskCreatePinnedToCore(modem_task, "sim800_modem", 14336, NULL, 3, NULL, 0);
}

void sim800_modem_notify_fault(const char *key, const char *msg)
{
    if (!s_fault_q || !key || !msg) return;
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    int free_i = -1;
    for (int i = 0; i < 6; ++i) {
        if (s_fault_cds[i].key[0] && strcmp(s_fault_cds[i].key, key) == 0) {
            if ((now_ms - s_fault_cds[i].last_ms) < 900000LL) return; /* 15-min rate limit */
            s_fault_cds[i].last_ms = now_ms;
            free_i = i;
            break;
        }
        if (free_i < 0 && !s_fault_cds[i].key[0]) free_i = i;
    }
    if (free_i >= 0 && !s_fault_cds[free_i].key[0]) {
        strlcpy(s_fault_cds[free_i].key, key, sizeof(s_fault_cds[free_i].key));
        s_fault_cds[free_i].last_ms = now_ms;
    }
    fault_item_t f;
    memset(&f, 0, sizeof(f));
    strlcpy(f.key, key, sizeof(f.key));
    strlcpy(f.msg, msg, sizeof(f.msg));
    xQueueSend(s_fault_q, &f, 0);
}

void sim800_modem_start_live_test(void)
{
    s_req_live_start = true;
}

void sim800_modem_stop_live(void)
{
    s_req_live_stop = true;
}

void sim800_modem_pause(void)
{
    s_paused = true;
    xSemaphoreTake(s_uart_mux, portMAX_DELAY);
    bale_tls_reset();
    s_gprs_up = false;
    s_tcp_open = false;
    detach_uart();
    xSemaphoreGive(s_uart_mux);
}

void sim800_modem_resume(void)
{
    xSemaphoreTake(s_uart_mux, portMAX_DELAY);
    s_paused = false;
    s_modem_inited = false;
    attach_uart();
    xSemaphoreGive(s_uart_mux);
}

void sim800_modem_trigger_intrusion(const fsm_alert_info_t *info)
{
    if (info) s_last_alert = *info;
    s_intrusion_pending = true;
}

void sim800_modem_force_bale_test(void)
{
    s_force_bale_test = true;
}

void sim800_modem_get_status(modem_status_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_stat_lock);
    *out = s_stat;
    portEXIT_CRITICAL(&s_stat_lock);
}

bool sim800_modem_send_at(const char *cmd, char *resp, size_t resp_sz)
{
    if (!s_uart_mux || !cmd || !resp || resp_sz == 0) return false;
    if (xSemaphoreTake(s_uart_mux, pdMS_TO_TICKS(3000)) != pdTRUE) {
        snprintf(resp, resp_sz, "MODEM_BUSY");
        return false;
    }
    attach_uart();
    at_cmd(cmd, "OK", resp, (int)resp_sz, 3000);
    xSemaphoreGive(s_uart_mux);
    return true;
}
