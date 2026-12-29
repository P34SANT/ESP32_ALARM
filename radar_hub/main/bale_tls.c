#include "bale_tls.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

#include "psa/crypto.h"
#include "mbedtls/ssl.h"
#include "esp_crt_bundle.h"
#include "esp_timer.h"

#include "sys_rtc.h"
#include "cam_spi.h"

#define BALE_HOST     "tapi.bale.ai"
#define BALE_PORT     443
#define BALE_BOUNDARY "----ESPRADAR3TLS7MA4YWXK"

static bale_transport_t   s_tr;
static bool               s_psa_inited = false;
static bool               s_ssl_inited = false;
static bool               s_tls_up = false;
static mbedtls_ssl_context s_ssl;
static mbedtls_ssl_config  s_conf;
static char               s_last_err[48] = "INIT";

/* Static shared scratch buffers (single modem task owns bale_tls) */
static char s_hdr[1024];
static char s_resp[4096];
static char s_body[2048];
static char s_esc[1280];
static char s_mhdr[640];

static void set_err(const char *e)
{
    strlcpy(s_last_err, e ? e : "", sizeof(s_last_err));
}

void bale_tls_last_err(char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return;
    strlcpy(out, s_last_err, out_sz);
}

bool bale_tls_is_connected(void)
{
    return s_tls_up;
}

/* ---------- mbedTLS 4.1 BIO adapters over SIM800C raw AT TCP ---------- */

static int bio_send(void *ctx, const unsigned char *buf, size_t len)
{
    (void)ctx;
    if (!s_tr.tcp_send) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    int r = s_tr.tcp_send(s_tr.ctx, buf, len);
    if (r > 0) return r;
    if (r == 0) return MBEDTLS_ERR_SSL_WANT_WRITE;
    return MBEDTLS_ERR_SSL_CONN_EOF;
}

static int bio_recv(void *ctx, unsigned char *buf, size_t len)
{
    (void)ctx;
    if (!s_tr.tcp_recv) return MBEDTLS_ERR_SSL_INTERNAL_ERROR;
    int r = s_tr.tcp_recv(s_tr.ctx, buf, len, 900);
    if (r > 0) return r;
    if (r == 0) return MBEDTLS_ERR_SSL_WANT_READ;
    return MBEDTLS_ERR_SSL_CONN_EOF;
}

void bale_tls_init(const bale_transport_t *tr)
{
    if (tr) s_tr = *tr;
    if (!s_psa_inited) {
        if (psa_crypto_init() == PSA_SUCCESS) s_psa_inited = true;
    }
}

void bale_tls_reset(void)
{
    if (s_ssl_inited) {
        if (s_tls_up) mbedtls_ssl_close_notify(&s_ssl);
        mbedtls_ssl_free(&s_ssl);
        mbedtls_ssl_config_free(&s_conf);
        s_ssl_inited = false;
    }
    s_tls_up = false;
    if (s_tr.tcp_close) s_tr.tcp_close(s_tr.ctx);
}

static bool tls_connect(void)
{
    bale_tls_reset();
    if (!s_psa_inited) {
        if (psa_crypto_init() != PSA_SUCCESS) {
            set_err("PSA_INIT_ERR");
            return false;
        }
        s_psa_inited = true;
    }

    if (!s_tr.tcp_open || !s_tr.tcp_open(s_tr.ctx, BALE_HOST, BALE_PORT)) {
        set_err("TCP_OPEN_ERR");
        return false;
    }

    mbedtls_ssl_init(&s_ssl);
    mbedtls_ssl_config_init(&s_conf);
    s_ssl_inited = true;

    int ret = mbedtls_ssl_config_defaults(&s_conf,
                                          MBEDTLS_SSL_IS_CLIENT,
                                          MBEDTLS_SSL_TRANSPORT_STREAM,
                                          MBEDTLS_SSL_PRESET_DEFAULT);
    if (ret != 0) {
        snprintf(s_last_err, sizeof(s_last_err), "SSL_CFG_%X", -ret);
        bale_tls_reset();
        return false;
    }

    mbedtls_ssl_conf_authmode(&s_conf, MBEDTLS_SSL_VERIFY_REQUIRED);
    esp_crt_bundle_attach(&s_conf);

    ret = mbedtls_ssl_setup(&s_ssl, &s_conf);
    if (ret != 0) {
        snprintf(s_last_err, sizeof(s_last_err), "SSL_SETUP_%X", -ret);
        bale_tls_reset();
        return false;
    }
    mbedtls_ssl_set_hostname(&s_ssl, BALE_HOST);
    mbedtls_ssl_set_bio(&s_ssl, NULL, bio_send, bio_recv, NULL);

    int64_t deadline = esp_timer_get_time() / 1000LL + 30000;
    while ((ret = mbedtls_ssl_handshake(&s_ssl)) != 0) {
        if (s_tr.kick) s_tr.kick(s_tr.ctx);
        if (ret != MBEDTLS_ERR_SSL_WANT_READ && ret != MBEDTLS_ERR_SSL_WANT_WRITE) {
            snprintf(s_last_err, sizeof(s_last_err), "TLS_HS_%X", -ret);
            bale_tls_reset();
            return false;
        }
        if ((esp_timer_get_time() / 1000LL) >= deadline) {
            set_err("TLS_HS_TMO");
            bale_tls_reset();
            return false;
        }
    }

    s_tls_up = true;
    set_err("OK");
    return true;
}

static bool ssl_write_all(const uint8_t *data, size_t len, int timeout_ms)
{
    size_t sent = 0;
    int64_t deadline = esp_timer_get_time() / 1000LL + timeout_ms;
    while (sent < len) {
        if (s_tr.kick) s_tr.kick(s_tr.ctx);
        int r = mbedtls_ssl_write(&s_ssl, data + sent, len - sent);
        if (r > 0) {
            sent += (size_t)r;
            continue;
        }
        if (r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE) {
            if ((esp_timer_get_time() / 1000LL) < deadline) continue;
            set_err("TLS_W_TMO");
            return false;
        }
        snprintf(s_last_err, sizeof(s_last_err), "TLS_W_%X", -r);
        return false;
    }
    return true;
}

static int ssl_read_some(uint8_t *buf, size_t max_len, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() / 1000LL + timeout_ms;
    while (1) {
        if (s_tr.kick) s_tr.kick(s_tr.ctx);
        int r = mbedtls_ssl_read(&s_ssl, buf, max_len);
        if (r > 0) return r;
        if (r == MBEDTLS_ERR_SSL_RECEIVED_NEW_SESSION_TICKET) continue;
        if (r == MBEDTLS_ERR_SSL_WANT_READ || r == MBEDTLS_ERR_SSL_WANT_WRITE) {
            if ((esp_timer_get_time() / 1000LL) < deadline) continue;
            return 0;
        }
        if (r == MBEDTLS_ERR_SSL_PEER_CLOSE_NOTIFY) return -1;
        return -1;
    }
}

/* ---------- HTTP/1.1 Keep-Alive Response Parser ---------- */

static int month_num(const char *m)
{
    static const char *names[12] = {"Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec"};
    for (int i = 0; i < 12; ++i) {
        if (strncasecmp(m, names[i], 3) == 0) return i;
    }
    return -1;
}

static const char *ci_strstr(const char *hay, const char *needle)
{
    size_t nlen = strlen(needle);
    if (nlen == 0) return hay;
    for (const char *p = hay; *p; ++p) {
        if (strncasecmp(p, needle, nlen) == 0) return p;
    }
    return NULL;
}

static void maybe_sync_rtc_from_date_hdr(const char *hdrs)
{
    int64_t age = sys_rtc_sync_age_s();
    if (sys_rtc_is_synced() && age >= 0 && age < 21600) return; /* Re-sync every 6 h */
    const char *p = ci_strstr(hdrs, "\r\nDate:");
    if (!p) return;
    p += 7;
    while (*p == ' ') p++;
    /* Example: Sun, 29 Dec 2026 03:39:12 GMT */
    char wdy[8], mon[8];
    int day = 0, year = 0, hh = 0, mm = 0, ss = 0;
    if (sscanf(p, "%7s %d %7s %d %d:%d:%d", wdy, &day, mon, &year, &hh, &mm, &ss) == 7) {
        int mo = month_num(mon);
        if (mo >= 0 && year >= 2025 && day >= 1 && day <= 31) {
            /* Compute UTC epoch days (Howard Hinnant algorithm) */
            int y = year - (mo < 2 ? 1 : 0);
            int era = y / 400;
            int yoe = y - era * 400;
            int m1 = mo + 1;
            int doy = (153 * (m1 + (m1 > 2 ? -3 : 9)) + 2) / 5 + day - 1;
            int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
            int64_t days = (int64_t)era * 146097LL + (int64_t)doe - 719468LL;
            int64_t epoch = days * 86400LL + hh * 3600LL + mm * 60LL + ss;
            sys_rtc_set_unix(epoch, "HTTPS");
        }
    }
}

static int http_read_response(int *out_status, char *body, size_t body_sz, int timeout_ms)
{
    *out_status = 0;
    size_t hpos = 0;
    char *sep = NULL;
    int64_t deadline = esp_timer_get_time() / 1000LL + timeout_ms;

    while (!sep && hpos < sizeof(s_hdr) - 1) {
        int rem_ms = (int)(deadline - (esp_timer_get_time() / 1000LL));
        if (rem_ms <= 0) { set_err("HTTP_HDR_TMO"); return -1; }
        int r = ssl_read_some((uint8_t *)s_hdr + hpos, sizeof(s_hdr) - 1 - hpos,
                              rem_ms < 2000 ? rem_ms : 2000);
        if (r < 0) { set_err("HTTP_HDR_EOF"); return -1; }
        if (r == 0) continue;
        hpos += (size_t)r;
        s_hdr[hpos] = '\0';
        sep = strstr(s_hdr, "\r\n\r\n");
    }
    if (!sep) { set_err("HTTP_HDR_OVF"); return -1; }

    /* Parse status line */
    const char *sp = strchr(s_hdr, ' ');
    if (sp) *out_status = atoi(sp + 1);
    *sep = '\0';
    maybe_sync_rtc_from_date_hdr(s_hdr);

    bool chunked = (ci_strstr(s_hdr, "Transfer-Encoding: chunked") != NULL);
    bool conn_close = (ci_strstr(s_hdr, "Connection: close") != NULL);
    long content_len = -1;
    const char *clp = ci_strstr(s_hdr, "Content-Length:");
    if (clp) content_len = strtol(clp + 15, NULL, 10);

    const char *over = sep + 4;
    size_t over_len = hpos - (size_t)(over - s_hdr);

    static char raw_buf[4608];
    size_t raw_len = 0;
    if (over_len > 0) {
        size_t take = (over_len < sizeof(raw_buf) - 1) ? over_len : (sizeof(raw_buf) - 1);
        memcpy(raw_buf, over, take);
        raw_len = take;
    }

    if (chunked) {
        /* Read until terminating 0\r\n\r\n */
        while (1) {
            raw_buf[raw_len] = '\0';
            if (strstr(raw_buf, "\r\n0\r\n") || strncmp(raw_buf, "0\r\n\r\n", 5) == 0) break;
            int rem_ms = (int)(deadline - (esp_timer_get_time() / 1000LL));
            if (rem_ms <= 0 || raw_len >= sizeof(raw_buf) - 1) break;
            int r = ssl_read_some((uint8_t *)raw_buf + raw_len, sizeof(raw_buf) - 1 - raw_len,
                                  rem_ms < 1500 ? rem_ms : 1500);
            if (r < 0) { conn_close = true; break; }
            if (r == 0) continue;
            raw_len += (size_t)r;
        }
        raw_buf[raw_len] = '\0';
        size_t out_pos = 0;
        const char *cp = raw_buf;
        while (*cp && out_pos + 1 < body_sz) {
            char *eol = NULL;
            unsigned long cl = strtoul(cp, &eol, 16);
            if (eol == cp || cl == 0) break;
            const char *data = strstr(eol, "\r\n");
            if (!data) break;
            data += 2;
            size_t take = cl;
            if ((size_t)(data - raw_buf) + take > raw_len) take = raw_len - (size_t)(data - raw_buf);
            if (out_pos + take >= body_sz) take = body_sz - 1 - out_pos;
            memcpy(body + out_pos, data, take);
            out_pos += take;
            cp = data + cl;
            if (cp[0] == '\r' && cp[1] == '\n') cp += 2;
        }
        body[out_pos] = '\0';
        if (conn_close) bale_tls_reset();
        return (int)out_pos;
    } else if (content_len >= 0) {
        size_t need = (size_t)content_len;
        while (raw_len < need && raw_len < sizeof(raw_buf) - 1) {
            int rem_ms = (int)(deadline - (esp_timer_get_time() / 1000LL));
            if (rem_ms <= 0) break;
            size_t ask = need - raw_len;
            if (ask > sizeof(raw_buf) - 1 - raw_len) ask = sizeof(raw_buf) - 1 - raw_len;
            int r = ssl_read_some((uint8_t *)raw_buf + raw_len, ask, rem_ms < 1500 ? rem_ms : 1500);
            if (r < 0) { conn_close = true; break; }
            if (r == 0) continue;
            raw_len += (size_t)r;
        }
        size_t copy = (raw_len < body_sz - 1) ? raw_len : (body_sz - 1);
        memcpy(body, raw_buf, copy);
        body[copy] = '\0';
        if (conn_close) bale_tls_reset();
        return (int)copy;
    } else {
        while (raw_len < sizeof(raw_buf) - 1) {
            int rem_ms = (int)(deadline - (esp_timer_get_time() / 1000LL));
            if (rem_ms <= 0) break;
            int r = ssl_read_some((uint8_t *)raw_buf + raw_len, sizeof(raw_buf) - 1 - raw_len, 1000);
            if (r <= 0) break;
            raw_len += (size_t)r;
        }
        size_t copy = (raw_len < body_sz - 1) ? raw_len : (body_sz - 1);
        memcpy(body, raw_buf, copy);
        body[copy] = '\0';
        bale_tls_reset();
        return (int)copy;
    }
}

/* ---------- Scoped JSON Parser ---------- */

static const char *skip_ws(const char *p, const char *end)
{
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) p++;
    return p;
}

static const char *skip_val(const char *p, const char *end)
{
    p = skip_ws(p, end);
    if (p >= end) return end;
    if (*p == '"') {
        p++;
        while (p < end) {
            if (*p == '\\' && p + 1 < end) { p += 2; continue; }
            if (*p == '"') return p + 1;
            p++;
        }
        return end;
    }
    if (*p == '{' || *p == '[') {
        int d = 0;
        bool ins = false;
        while (p < end) {
            char c = *p++;
            if (ins) {
                if (c == '\\' && p < end) { p++; continue; }
                if (c == '"') ins = false;
            } else {
                if (c == '"') ins = true;
                else if (c == '{' || c == '[') d++;
                else if (c == '}' || c == ']') { if (--d == 0) return p; }
            }
        }
        return end;
    }
    while (p < end && *p != ',' && *p != '}' && *p != ']' && !isspace((unsigned char)*p)) p++;
    return p;
}

static const char *jobj_get(const char *obj, const char *end, const char *key)
{
    if (!obj || obj >= end || *obj != '{') return NULL;
    size_t kl = strlen(key);
    const char *p = skip_ws(obj + 1, end);
    while (p < end && *p != '}') {
        if (*p != '"') break;
        const char *ks = p + 1, *ke = ks;
        while (ke < end && *ke != '"') { if (*ke == '\\' && ke + 1 < end) ke += 2; else ke++; }
        if (ke >= end) break;
        p = skip_ws(ke + 1, end);
        if (p >= end || *p != ':') break;
        p = skip_ws(p + 1, end);
        if ((size_t)(ke - ks) == kl && memcmp(ks, key, kl) == 0) return p;
        p = skip_ws(skip_val(p, end), end);
        if (p < end && *p == ',') p = skip_ws(p + 1, end);
    }
    return NULL;
}

static bool jparse_i64(const char *p, const char *end, int64_t *out)
{
    if (!p || p >= end) return false;
    char tmp[24];
    size_t i = 0;
    while (p < end && i + 1 < sizeof(tmp) && (isdigit((unsigned char)*p) || *p == '-')) tmp[i++] = *p++;
    tmp[i] = '\0';
    if (!i) return false;
    *out = strtoll(tmp, NULL, 10);
    return true;
}

static bool jparse_str(const char *p, const char *end, char *out, size_t out_sz)
{
    if (!p || p >= end || *p != '"') return false;
    p++;
    size_t i = 0;
    while (p < end && *p != '"' && i + 1 < out_sz) {
        if (*p == '\\' && p + 1 < end) {
            p++;
            out[i++] = (*p == 'n') ? '\n' : ((*p == 'r' || *p == 't') ? ' ' : *p);
            p++;
        } else out[i++] = *p++;
    }
    out[i] = '\0';
    return true;
}

static void json_escape(const char *in, char *out, size_t out_sz)
{
    size_t o = 0;
    for (const char *p = in; *p && o + 2 < out_sz; ++p) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = (char)c; }
        else if (c == '\n') { out[o++] = '\\'; out[o++] = 'n'; }
        else if (c == '\r') continue;
        else if (c >= 0x20) out[o++] = (char)c;
    }
    out[o] = '\0';
}

/* ---------- Public Bale Bot API ---------- */

static int do_http_req(const char *req_hdr, const uint8_t *body, size_t body_len,
                       int *out_status, char *resp_buf, size_t resp_sz, int timeout_ms)
{
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!s_tls_up && !tls_connect()) return -1;
        if (!ssl_write_all((const uint8_t *)req_hdr, strlen(req_hdr), 15000) ||
            (body && body_len > 0 && !ssl_write_all(body, body_len, 15000))) {
            bale_tls_reset();
            continue;
        }
        int rlen = http_read_response(out_status, resp_buf, resp_sz, timeout_ms);
        if (rlen >= 0) return rlen;
        bale_tls_reset();
    }
    return -1;
}

bool bale_tls_get_me(const char *token, char *bot_user_out, size_t out_sz)
{
    if (!token || !token[0]) return false;
    snprintf(s_mhdr, sizeof(s_mhdr),
             "GET /bot%s/getMe HTTP/1.1\r\nHost: " BALE_HOST "\r\nConnection: keep-alive\r\n\r\n",
             token);
    int status = 0;
    int rlen = do_http_req(s_mhdr, NULL, 0, &status, s_resp, sizeof(s_resp), 15000);
    if (rlen <= 0 || status != 200) return false;
    const char *end = s_resp + rlen;
    const char *ok = jobj_get(s_resp, end, "ok");
    if (!ok || strncmp(ok, "true", 4) != 0) return false;
    const char *res = jobj_get(s_resp, end, "result");
    if (res && *res == '{' && bot_user_out) {
        const char *rend = skip_val(res, end);
        jparse_str(jobj_get(res, rend, "username"), rend, bot_user_out, out_sz);
    }
    set_err("OK");
    return true;
}

int bale_tls_get_updates(const char *token, int64_t *io_offset, int timeout_s,
                         bale_cmd_t *out_cmds, int max_cmds, uint32_t *out_blocked_inc)
{
    if (!token || !token[0] || !io_offset) return -1;
    snprintf(s_mhdr, sizeof(s_mhdr),
             "GET /bot%s/getUpdates?offset=%lld&timeout=%d&limit=2 HTTP/1.1\r\n"
             "Host: " BALE_HOST "\r\nConnection: keep-alive\r\n\r\n",
             token, (long long)*io_offset, timeout_s);

    int status = 0;
    int rlen = do_http_req(s_mhdr, NULL, 0, &status, s_resp, sizeof(s_resp), (timeout_s + 10) * 1000);
    if (rlen < 0) return -1;
    if (status != 200) {
        snprintf(s_last_err, sizeof(s_last_err), "HTTP_%d", status);
        return -1;
    }

    const char *end = s_resp + rlen;
    const char *ok = jobj_get(s_resp, end, "ok");
    if (!ok || strncmp(ok, "true", 4) != 0) {
        set_err("API_NOT_OK");
        return -1;
    }
    set_err("OK");

    int ncmds = 0;
    const char *res = jobj_get(s_resp, end, "result");
    if (!res || *res != '[') return 0;

    const char *p = skip_ws(res + 1, end);
    while (p < end && *p == '{') {
        const char *oend = skip_val(p, end);
        if (oend <= p) break;

        int64_t uid = 0;
        if (jparse_i64(jobj_get(p, oend, "update_id"), oend, &uid)) {
            if (uid + 1 > *io_offset) *io_offset = uid + 1;
        }
        const char *msg = jobj_get(p, oend, "message");
        if (msg && *msg == '{') {
            const char *mend = skip_val(msg, oend);
            int64_t from_id = 0, chat_id = 0;
            char from_user[24] = "", text[128] = "";
            const char *fp = jobj_get(msg, mend, "from");
            if (fp && *fp == '{') {
                const char *fend = skip_val(fp, mend);
                jparse_i64(jobj_get(fp, fend, "id"), fend, &from_id);
                jparse_str(jobj_get(fp, fend, "username"), fend, from_user, sizeof(from_user));
            }
            const char *cp = jobj_get(msg, mend, "chat");
            if (cp && *cp == '{') {
                const char *cend = skip_val(cp, mend);
                jparse_i64(jobj_get(cp, cend, "id"), cend, &chat_id);
            }
            jparse_str(jobj_get(msg, mend, "text"), mend, text, sizeof(text));

            admin_entry_t adm;
            if (!sec_cfg_find_by_bale(from_id, from_user, &adm, NULL)) {
                if (out_blocked_inc) (*out_blocked_inc)++;
            } else if (chat_id != 0 && text[0] != '\0' && ncmds < max_cmds) {
                out_cmds[ncmds].chat_id = chat_id;
                out_cmds[ncmds].admin = adm;
                strlcpy(out_cmds[ncmds].text, text, sizeof(out_cmds[ncmds].text));
                ncmds++;
            }
        }
        p = skip_ws(oend, end);
        if (p < end && *p == ',') p = skip_ws(p + 1, end);
    }
    return ncmds;
}

static const char *KB_MAIN_JSON =
    ",\"reply_markup\":{\"keyboard\":["
    "[\"Arm\",\"Disarm\",\"Status\"],"
    "[\"Live\",\"Radar\",\"Photo\"],"
    "[\"Lamp\",\"Flash\",\"Silence\"],"
    "[\"Siren 30s\",\"Settings\",\"Logs\"]"
    "],\"resize_keyboard\":true}";

static const char *KB_SETTINGS_JSON =
    ",\"reply_markup\":{\"keyboard\":["
    "[\"Auto-Siren\",\"Auto-Lamp\",\"Auto-Buzzer\"],"
    "[\"Auto-Answer\",\"Schedule\",\"CAM LED\"],"
    "[\"Boot Notify\",\"Boot Channel\",\"Users\"],"
    "[\"Auto-Call\",\"Auto-SMS\",\"Back\"]"
    "],\"resize_keyboard\":true}";

static const char *KB_LIVE_JSON =
    ",\"reply_markup\":{\"keyboard\":["
    "[\"Stop Live\",\"Photo\"],"
    "[\"Lamp\",\"Siren 30s\"]"
    "],\"resize_keyboard\":true}";

bool bale_tls_send_text_id(const char *token, int64_t chat_id, const char *text,
                           bale_kb_t kb, int64_t *out_msg_id)
{
    if (out_msg_id) *out_msg_id = 0;
    if (!token || !token[0] || chat_id == 0 || !text) return false;
    json_escape(text, s_esc, sizeof(s_esc));
    const char *markup = "";
    if (kb == KB_MAIN) markup = KB_MAIN_JSON;
    else if (kb == KB_SETTINGS) markup = KB_SETTINGS_JSON;
    else if (kb == KB_LIVE) markup = KB_LIVE_JSON;
    int blen = snprintf(s_body, sizeof(s_body), "{\"chat_id\":%lld,\"text\":\"%s\"%s}",
                        (long long)chat_id, s_esc, markup);
    if (blen <= 0 || blen >= (int)sizeof(s_body)) return false;
    snprintf(s_mhdr, sizeof(s_mhdr),
             "POST /bot%s/sendMessage HTTP/1.1\r\n"
             "Host: " BALE_HOST "\r\n"
             "Content-Type: application/json\r\n"
             "Content-Length: %d\r\n"
             "Connection: keep-alive\r\n\r\n",
             token, blen);
    int status = 0;
    int rlen = do_http_req(s_mhdr, (const uint8_t *)s_body, (size_t)blen,
                           &status, s_resp, sizeof(s_resp), 15000);
    if (rlen >= 0 && status == 200) {
        if (out_msg_id && rlen > 0) {
            const char *end = s_resp + rlen;
            const char *res = jobj_get(s_resp, end, "result");
            if (res && *res == '{') {
                const char *rend = skip_val(res, end);
                jparse_i64(jobj_get(res, rend, "message_id"), rend, out_msg_id);
            }
        }
        return true;
    }
    return false;
}

bool bale_tls_send_text(const char *token, int64_t chat_id, const char *text, bale_kb_t kb)
{
    return bale_tls_send_text_id(token, chat_id, text, kb, NULL);
}

bool bale_tls_edit_text(const char *token, int64_t chat_id, int64_t msg_id, const char *text)
{
    if (!token || !token[0] || chat_id == 0 || msg_id == 0 || !text) return false;
    json_escape(text, s_esc, sizeof(s_esc));
    int blen = snprintf(s_body, sizeof(s_body),
                        "{\"chat_id\":%lld,\"message_id\":%lld,\"text\":\"%s\"}",
                        (long long)chat_id, (long long)msg_id, s_esc);
    if (blen <= 0 || blen >= (int)sizeof(s_body)) return false;
    snprintf(s_mhdr, sizeof(s_mhdr),
             "POST /bot%s/editMessageText HTTP/1.1\r\n"
             "Host: " BALE_HOST "\r\n"
             "Content-Type: application/json\r\n"
             "Content-Length: %d\r\n"
             "Connection: keep-alive\r\n\r\n",
             token, blen);
    int status = 0;
    int rlen = do_http_req(s_mhdr, (const uint8_t *)s_body, (size_t)blen,
                           &status, s_resp, sizeof(s_resp), 12000);
    return (rlen >= 0 && status == 200);
}

static int build_photo_part_hdr(char *dst, size_t dst_sz, int64_t chat_id,
                                const char *filename, const char *mime, const char *caption)
{
    return snprintf(dst, dst_sz,
        "--" BALE_BOUNDARY "\r\n"
        "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n%lld\r\n"
        "--" BALE_BOUNDARY "\r\n"
        "Content-Disposition: form-data; name=\"caption\"\r\n\r\n%s\r\n"
        "--" BALE_BOUNDARY "\r\n"
        "Content-Disposition: form-data; name=\"photo\"; filename=\"%s\"\r\n"
        "Content-Type: %s\r\n\r\n",
        (long long)chat_id, caption ? caption : "", filename, mime);
}

bool bale_tls_send_photo_buf(const char *token, int64_t chat_id,
                             const char *filename, const char *mime,
                             const uint8_t *data, size_t len, const char *caption)
{
    if (!token || !token[0] || chat_id == 0 || !data || len == 0) return false;
    static const char ftr[] = "\r\n--" BALE_BOUNDARY "--\r\n";
    int plen = build_photo_part_hdr(s_body, sizeof(s_body), chat_id, filename, mime, caption);
    size_t total = (size_t)plen + len + (sizeof(ftr) - 1);
    snprintf(s_mhdr, sizeof(s_mhdr),
             "POST /bot%s/sendPhoto HTTP/1.1\r\n"
             "Host: " BALE_HOST "\r\n"
             "Content-Type: multipart/form-data; boundary=" BALE_BOUNDARY "\r\n"
             "Content-Length: %lu\r\n"
             "Connection: keep-alive\r\n\r\n",
             token, (unsigned long)total);

    if (!s_tls_up && !tls_connect()) return false;
    if (!ssl_write_all((const uint8_t *)s_mhdr, strlen(s_mhdr), 15000) ||
        !ssl_write_all((const uint8_t *)s_body, (size_t)plen, 15000) ||
        !ssl_write_all(data, len, 25000) ||
        !ssl_write_all((const uint8_t *)ftr, sizeof(ftr) - 1, 15000)) {
        bale_tls_reset();
        return false;
    }
    int status = 0;
    int rlen = http_read_response(&status, s_resp, sizeof(s_resp), 20000);
    if (rlen < 0) { bale_tls_reset(); return false; }
    return (status == 200);
}

static bool cam_ssl_chunk_cb(const uint8_t *data, size_t len, void *ctx)
{
    (void)ctx;
    return ssl_write_all(data, len, 20000);
}

bool bale_tls_send_cam_photo(const char *token, int64_t chat_id, bool flash, const char *caption)
{
    if (!token || !token[0] || chat_id == 0) return false;
    /* Ensure TLS is up BEFORE locking SPI mutex */
    if (!s_tls_up && !tls_connect()) return false;

    uint32_t jsz = 0;
    if (!cam_spi_prepare_jpeg(flash, &jsz)) {
        set_err("CAM_PREP_ERR");
        return false;
    }

    static const char ftr[] = "\r\n--" BALE_BOUNDARY "--\r\n";
    int plen = build_photo_part_hdr(s_body, sizeof(s_body), chat_id, "cam.jpg", "image/jpeg", caption);
    size_t total = (size_t)plen + (size_t)jsz + (sizeof(ftr) - 1);
    snprintf(s_mhdr, sizeof(s_mhdr),
             "POST /bot%s/sendPhoto HTTP/1.1\r\n"
             "Host: " BALE_HOST "\r\n"
             "Content-Type: multipart/form-data; boundary=" BALE_BOUNDARY "\r\n"
             "Content-Length: %lu\r\n"
             "Connection: keep-alive\r\n\r\n",
             token, (unsigned long)total);

    bool ok = ssl_write_all((const uint8_t *)s_mhdr, strlen(s_mhdr), 15000) &&
              ssl_write_all((const uint8_t *)s_body, (size_t)plen, 15000) &&
              cam_spi_stream_prepared(jsz, cam_ssl_chunk_cb, NULL) &&
              ssl_write_all((const uint8_t *)ftr, sizeof(ftr) - 1, 15000);
    cam_spi_finish_stream();

    if (!ok) {
        bale_tls_reset();
        return false;
    }
    int status = 0;
    int rlen = http_read_response(&status, s_resp, sizeof(s_resp), 25000);
    if (rlen < 0) { bale_tls_reset(); return false; }
    return (status == 200);
}

bool bale_tls_send_ring_photo(const char *token, int64_t chat_id, uint8_t steps_back, const char *caption)
{
    if (!token || !token[0] || chat_id == 0) return false;
    if (!s_tls_up && !tls_connect()) return false;

    uint32_t jsz = 0;
    if (!cam_spi_prepare_ring_jpeg(steps_back, &jsz)) {
        set_err("RING_PREP_ERR");
        return false;
    }

    static const char ftr[] = "\r\n--" BALE_BOUNDARY "--\r\n";
    int plen = build_photo_part_hdr(s_body, sizeof(s_body), chat_id, "pre.jpg", "image/jpeg", caption);
    size_t total = (size_t)plen + (size_t)jsz + (sizeof(ftr) - 1);
    snprintf(s_mhdr, sizeof(s_mhdr),
             "POST /bot%s/sendPhoto HTTP/1.1\r\n"
             "Host: " BALE_HOST "\r\n"
             "Content-Type: multipart/form-data; boundary=" BALE_BOUNDARY "\r\n"
             "Content-Length: %lu\r\n"
             "Connection: keep-alive\r\n\r\n",
             token, (unsigned long)total);

    bool ok = ssl_write_all((const uint8_t *)s_mhdr, strlen(s_mhdr), 15000) &&
              ssl_write_all((const uint8_t *)s_body, (size_t)plen, 15000) &&
              cam_spi_stream_prepared(jsz, cam_ssl_chunk_cb, NULL) &&
              ssl_write_all((const uint8_t *)ftr, sizeof(ftr) - 1, 15000);
    cam_spi_finish_stream();

    if (!ok) {
        bale_tls_reset();
        return false;
    }
    int status = 0;
    int rlen = http_read_response(&status, s_resp, sizeof(s_resp), 25000);
    if (rlen < 0) { bale_tls_reset(); return false; }
    return (status == 200);
}
