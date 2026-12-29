#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "pin_map.h"
#include "sys_rtc.h"
#include "sys_storage.h"
#include "sys_supervisor.h"
#include "actuators.h"
#include "ld2450.h"
#include "alarm_fsm.h"
#include "cam_spi.h"
#include "cam_flasher.h"
#include "radar_png.h"
#include "sim800_modem.h"
#include "cmd_dispatch.h"

#define CMD_BUF_SIZE 6144

static void u0_send(const char *s)
{
    uart_write_bytes(UART_NUM_0, s, strlen(s));
}

static void on_fsm_alert(const fsm_alert_info_t *info)
{
    sim800_modem_trigger_intrusion(info);
}

typedef struct {
    uint8_t  first2[2];
    uint8_t  last2[2];
    uint32_t total;
    bool     emit_hex;
} snap_ctx_t;

static bool snap_uart_cb(const uint8_t *data, size_t len, void *ctx)
{
    snap_ctx_t *sc = (snap_ctx_t *)ctx;
    if (sc->total == 0 && len >= 2) {
        sc->first2[0] = data[0];
        sc->first2[1] = data[1];
    }
    if (len >= 2) {
        sc->last2[0] = data[len - 2];
        sc->last2[1] = data[len - 1];
    } else if (len == 1) {
        sc->last2[0] = sc->last2[1];
        sc->last2[1] = data[0];
    }
    sc->total += (uint32_t)len;

    if (sc->emit_hex) {
        char hbuf[220];
        size_t pos = 0;
        while (pos < len) {
            size_t take = (len - pos > 100) ? 100 : (len - pos);
            int hp = snprintf(hbuf, sizeof(hbuf), "@J ");
            for (size_t i = 0; i < take; ++i) {
                hp += snprintf(hbuf + hp, sizeof(hbuf) - hp, "%02X", data[pos + i]);
            }
            hbuf[hp++] = '\n';
            hbuf[hp] = '\0';
            u0_send(hbuf);
            pos += take;
        }
    }
    return true;
}

static void emit_hex_lines(const char *prefix, const uint8_t *data, size_t len)
{
    char hbuf[220];
    size_t pos = 0;
    while (pos < len) {
        size_t take = (len - pos > 100) ? 100 : (len - pos);
        int hp = snprintf(hbuf, sizeof(hbuf), "%s ", prefix);
        for (size_t i = 0; i < take; ++i) {
            hp += snprintf(hbuf + hp, sizeof(hbuf) - hp, "%02X", data[pos + i]);
        }
        hbuf[hp++] = '\n';
        hbuf[hp] = '\0';
        u0_send(hbuf);
        pos += take;
    }
}

static void handle_cmd(char *line)
{
    static char out[1536];

    if (strcmp(line, "PING") == 0) {
        u0_send("@PONG {\"fw\":\"radar_hub\",\"ver\":\"3.2\",\"net\":\"2g_only\",\"wifi\":0,\"bt\":0}\n");
    } else if (strcmp(line, "STATUS") == 0) {
        sec_config_t cfg;
        sec_cfg_get_copy(&cfg);
        ld_snapshot_t ls;
        ld2450_get_snapshot(&ls);
        modem_status_t ms;
        sim800_modem_get_status(&ms);
        rtc_boot_info_t bi;
        sys_rtc_get_boot_info(&bi);
        bool cam_ok = false;
        uint32_t cam_up = 0;
        bool cam_on = cam_spi_ping(&cam_ok, &cam_up);
        cam_vision_t vis;
        cam_spi_get_cached_vision(&vis);
        bool lamp = false, siren = false;
        buzzer_mode_t buz = BUZ_OFF;
        actuators_get_state(&lamp, &siren, &buz);
        uint32_t ev_used = 0, ev_cap = 0, ev_kb = 0, ev_seq = 0;
        evlog_get_stats(&ev_used, &ev_cap, &ev_kb, &ev_seq);
        char tstr[24];
        sys_rtc_fmt((uint32_t)sys_rtc_now_unix(), (uint32_t)(esp_timer_get_time() / 1000000LL), tstr, sizeof(tstr));

        snprintf(out, sizeof(out),
                 "@STATUS {\"ver\":\"3.2\",\"wifi\":0,\"bt\":0,\"fsm\":\"%s\",\"time\":\"%s\",\"time_src\":\"%s\","
                 "\"boots\":%lu,\"rst\":\"%s\",\"wdt_rst\":%lu,\"bo_rst\":%lu,"
                 "\"ld_hz\":%u,\"ld_active\":%u,\"ld_inside\":%u,\"ld_ovf\":%lu,\"t0\":[%d,%d,%d],"
                 "\"cam_online\":%d,\"cam_ok\":%d,\"cam_up_ms\":%lu,\"cam_recov\":%lu,\"cam_led_en\":%d,"
                 "\"vis\":[%u,%u,%u,%u],\"ring_cnt\":%u,\"cam_luma\":%u,\"cam_dark\":%u,\"cam_tamper\":%u,"
                 "\"lamp\":%d,\"siren\":%d,\"buz\":%d,"
                 "\"auto_lamp\":%d,\"auto_buz\":%d,\"auto_siren\":%d,\"auto_call\":%d,"
                 "\"auto_sms\":%d,\"auto_bale\":%d,\"auto_answer\":%d,\"sched_en\":%d,"
                 "\"live_on\":%d,\"live_edits\":%lu,\"bale_off\":%lld,\"faults_sent\":%lu,"
                 "\"boot_mode\":%u,\"boot_ch\":%u,\"boot_sent\":%d,\"apn\":\"%s\","
                 "\"sim_online\":%d,\"sim_state\":\"%s\",\"sim_vbat\":%d,\"sim_csq\":%d,"
                 "\"gprs_up\":%d,\"ip\":\"%s\",\"bale_online\":%d,\"tls_ok\":%d,"
                 "\"bale_user\":\"%s\",\"bale_err\":\"%s\","
                 "\"sms_sent\":%lu,\"sms_blocked\":%lu,\"bale_blocked\":%lu,"
                 "\"calls_out\":%lu,\"calls_in_ans\":%lu,\"calls_in_rej\":%lu,"
                 "\"cfg_slot\":\"%c\",\"cfg_seq\":%lu,"
                 "\"evlog_used\":%lu,\"evlog_cap\":%lu,\"evlog_kb\":%lu,\"evlog_seq\":%lu,"
                 "\"free_heap\":%lu,\"min_heap\":%lu}\n",
                 alarm_fsm_state_name(alarm_fsm_get_state()), tstr, sys_rtc_time_src(),
                 (unsigned long)bi.boot_count, sys_rtc_reset_name(bi.last_reset_reason),
                 (unsigned long)bi.wdt_resets, (unsigned long)bi.brownout_resets,
                 (unsigned)ls.hz, (unsigned)ls.active_count, (unsigned)ls.inside_count,
                 (unsigned long)ls.ovf_count,
                 (int)ls.targets[0].x_mm, (int)ls.targets[0].y_mm, (int)ls.targets[0].speed_cms,
                 cam_on ? 1 : 0, cam_ok ? 1 : 0, (unsigned long)cam_up,
                 (unsigned long)sup_get_cam_recoveries(), cfg.cam_led_en ? 1 : 0,
                 (unsigned)vis.vis_left, (unsigned)vis.vis_center, (unsigned)vis.vis_right, (unsigned)vis.vis_max,
                 (unsigned)vis.ring_count, (unsigned)vis.luma_mean,
                 (unsigned)vis.dark_flag, (unsigned)vis.tamper_flag,
                 lamp ? 1 : 0, siren ? 1 : 0, (int)buz,
                 cfg.auto_lamp ? 1 : 0, cfg.auto_buzzer ? 1 : 0, cfg.auto_siren ? 1 : 0,
                 cfg.auto_call ? 1 : 0, cfg.auto_sms ? 1 : 0, cfg.auto_bale ? 1 : 0,
                 cfg.auto_answer ? 1 : 0, cfg.sched_en ? 1 : 0,
                 ms.live_active ? 1 : 0, (unsigned long)ms.live_edits,
                 (long long)sys_rtc_get_bale_offset(), (unsigned long)ms.fault_alerts_sent,
                 (unsigned)cfg.boot_mode, (unsigned)cfg.boot_ch, ms.boot_sent ? 1 : 0, cfg.apn,
                 ms.online ? 1 : 0, ms.state, ms.vbat_mv, ms.csq,
                 ms.gprs_up ? 1 : 0, ms.ip, ms.bale_online ? 1 : 0, ms.tls_ok ? 1 : 0,
                 ms.bale_user, ms.last_err,
                 (unsigned long)ms.sms_sent, (unsigned long)ms.sms_blocked,
                 (unsigned long)ms.bale_blocked,
                 (unsigned long)ms.calls_out, (unsigned long)ms.calls_in_ans,
                 (unsigned long)ms.calls_in_rej,
                 sec_cfg_active_slot() ? 'B' : 'A', (unsigned long)sec_cfg_seq(),
                 (unsigned long)ev_used, (unsigned long)ev_cap, (unsigned long)ev_kb,
                 (unsigned long)ev_seq,
                 (unsigned long)esp_get_free_heap_size(),
                 (unsigned long)esp_get_minimum_free_heap_size());
        u0_send(out);
    } else if (strcmp(line, "RADAR_JSON") == 0) {
        sec_config_t cfg;
        sec_cfg_get_copy(&cfg);
        ld_snapshot_t ls;
        ld2450_get_snapshot(&ls);
        modem_status_t ms;
        sim800_modem_get_status(&ms);
        int pos = snprintf(out, sizeof(out),
            "@RADAR {\"hz\":%u,\"active\":%u,\"inside\":%u,\"fsm\":\"%s\","
            "\"zone\":[%ld,%ld,%ld,%ld],\"mask_en\":%d,"
            "\"sim_csq\":%d,\"gprs_up\":%d,\"bale_online\":%d,\"free_heap\":%lu,\"targets\":[",
            (unsigned)ls.hz, (unsigned)ls.active_count, (unsigned)ls.inside_count,
            alarm_fsm_state_name(alarm_fsm_get_state()),
            (long)cfg.zone_xmin_mm, (long)cfg.zone_xmax_mm,
            (long)cfg.zone_ymin_mm, (long)cfg.zone_ymax_mm,
            cfg.mask_enabled ? 1 : 0,
            ms.csq, ms.gprs_up ? 1 : 0, ms.bale_online ? 1 : 0,
            (unsigned long)esp_get_free_heap_size());
        for (int i = 0; i < 3; ++i) {
            const ld_target_t *t = &ls.targets[i];
            pos += snprintf(out + pos, sizeof(out) - pos,
                "%s{\"active\":%d,\"inside\":%d,\"masked\":%d,\"x\":%d,\"y\":%d,\"spd\":%d,\"dist\":%u,\"ang\":%.1f}",
                (i == 0) ? "" : ",",
                t->active ? 1 : 0, t->inside ? 1 : 0, t->masked ? 1 : 0,
                (int)t->x_mm, (int)t->y_mm, (int)t->speed_cms,
                (unsigned)t->dist_mm, t->angle_deg);
        }
        snprintf(out + pos, sizeof(out) - pos, "]}\n");
        u0_send(out);
    } else if (strcmp(line, "RADAR_PNG_HEX") == 0) {
        sec_config_t cfg;
        sec_cfg_get_copy(&cfg);
        ld_snapshot_t ls;
        ld2450_get_snapshot(&ls);
        modem_status_t ms;
        sim800_modem_get_status(&ms);
        bool lamp = false, siren = false;
        actuators_get_state(&lamp, &siren, NULL);
        const uint8_t *png = NULL;
        size_t png_len = 0;
        bool ok = radar_png_build(&ls, &cfg, ms.csq, ms.online, lamp, siren, &png, &png_len);
        if (ok) emit_hex_lines("@P", png, png_len);
        snprintf(out, sizeof(out), "@PNG {\"bytes\":%lu,\"ok\":%d}\n",
                 (unsigned long)png_len, ok ? 1 : 0);
        u0_send(out);
    } else if (strncmp(line, "CMD ", 4) == 0 || strncmp(line, "SMS_CMD ", 8) == 0) {
        bool is_sms = (strncmp(line, "SMS_CMD ", 8) == 0);
        const char *cstr = is_sms ? (line + 8) : (line + 4);
        admin_entry_t owner;
        if (!sec_cfg_get_owner(&owner)) {
            u0_send("@CMD_ERR no_owner\n");
        } else {
            static cmd_reply_t rep;
            if (cmd_dispatch_exec(is_sms ? "SMS" : "CLI", &owner, cstr, is_sms, &rep)) {
                u0_send("@CMD_OUT\n");
                u0_send(rep.text);
                u0_send("\n@CMD_END\n");
                if (rep.action == CMD_ACT_REBOOT) {
                    vTaskDelay(pdMS_TO_TICKS(300));
                    esp_restart();
                }
            } else {
                u0_send("@CMD_ERR unknown_cmd\n");
            }
        }
    } else if (strncmp(line, "LOGS", 4) == 0) {
        int n = (line[4] == ' ') ? atoi(line + 5) : 12;
        if (n < 1) n = 1;
        if (n > 20) n = 20;
        static evlog_rec_t recs[20];
        int got = evlog_read_recent(recs, n);
        for (int i = 0; i < got; ++i) {
            char ts[24];
            sys_rtc_fmt(recs[i].ts_unix, recs[i].uptime_s, ts, sizeof(ts));
            snprintf(out, sizeof(out),
                     "@LOG {\"seq\":%lu,\"t\":\"%s\",\"type\":\"%s\",\"a1\":%d,\"a2\":%d,\"txt\":\"%s\"}\n",
                     (unsigned long)recs[i].seq, ts, evlog_type_name(recs[i].type),
                     (int)recs[i].arg1, (int)recs[i].arg2, recs[i].text);
            u0_send(out);
        }
        snprintf(out, sizeof(out), "@LOGS_END {\"count\":%d}\n", got);
        u0_send(out);
    } else if (strcmp(line, "LIVE_PREVIEW") == 0) {
        sec_config_t cfg;
        sec_cfg_get_copy(&cfg);
        ld_snapshot_t ls;
        ld2450_get_snapshot(&ls);
        modem_status_t ms;
        sim800_modem_get_status(&ms);
        bool lamp = false, siren = false;
        actuators_get_state(&lamp, &siren, NULL);
        cam_vision_t vis;
        cam_spi_get_cached_vision(&vis);
        static char lbuf[1024];
        radar_format_live_blocks(&ls, &cfg, ms.csq, lamp, siren, &vis, lbuf, sizeof(lbuf));
        u0_send("@LIVE_BEGIN\n");
        u0_send(lbuf);
        u0_send("\n@LIVE_END\n");
    } else if (strcmp(line, "LIVE_START") == 0) {
        sim800_modem_start_live_test();
        u0_send("@ACK {\"cmd\":\"LIVE_START\",\"ok\":1}\n");
    } else if (strcmp(line, "LIVE_STOP") == 0) {
        sim800_modem_stop_live();
        u0_send("@ACK {\"cmd\":\"LIVE_STOP\",\"ok\":1}\n");
    } else if (strcmp(line, "PRE_SNAP") == 0) {
        int64_t t0 = esp_timer_get_time() / 1000LL;
        uint32_t jsz = 0;
        snap_ctx_t sc;
        memset(&sc, 0, sizeof(sc));
        bool ok = false;
        if (cam_spi_prepare_ring_jpeg(2, &jsz)) {
            ok = cam_spi_stream_prepared(jsz, snap_uart_cb, &sc);
            cam_spi_finish_stream();
        }
        char diag[128] = "";
        cam_spi_get_last_diag(diag, sizeof(diag));
        snprintf(out, sizeof(out),
                 "@SNAP {\"ok\":%d,\"bytes\":%lu,\"ms\":%lu,\"soi\":\"%02X%02X\",\"eoi\":\"%02X%02X\",\"diag\":\"%s\"}\n",
                 ok ? 1 : 0, (unsigned long)sc.total,
                 (unsigned long)((esp_timer_get_time() / 1000LL) - t0),
                 sc.first2[0], sc.first2[1], sc.last2[0], sc.last2[1], diag);
        u0_send(out);
    } else if (strcmp(line, "BALE_TEST") == 0) {
        sim800_modem_force_bale_test();
        u0_send("@ACK {\"cmd\":\"BALE_TEST\",\"ok\":1}\n");
    } else if (strncmp(line, "AT ", 3) == 0) {
        static char at_resp[512];
        bool ok = sim800_modem_send_at(line + 3, at_resp, sizeof(at_resp));
        u0_send(ok ? "@AT_OK\n" : "@AT_ERR\n");
        u0_send(at_resp);
        u0_send("\n@AT_END\n");
    } else if (strcmp(line, "TEST_SNAP") == 0 || strcmp(line, "SNAP_HEX") == 0 || strcmp(line, "SNAP_HEX_FLASH") == 0) {
        snap_ctx_t sc;
        memset(&sc, 0, sizeof(sc));
        sc.emit_hex = (strcmp(line, "SNAP_HEX") == 0 || strcmp(line, "SNAP_HEX_FLASH") == 0);
        bool flash = (strcmp(line, "SNAP_HEX_FLASH") == 0);
        uint32_t jsz = 0, ms = 0;
        bool ok = cam_spi_stream_jpeg(flash, snap_uart_cb, &sc, &jsz, &ms);
        char diag[128] = "";
        cam_spi_get_last_diag(diag, sizeof(diag));
        snprintf(out, sizeof(out),
                 "@SNAP {\"ok\":%d,\"bytes\":%lu,\"ms\":%lu,\"soi\":\"%02X%02X\",\"eoi\":\"%02X%02X\",\"diag\":\"%s\"}\n",
                 ok ? 1 : 0, (unsigned long)jsz, (unsigned long)ms,
                 sc.first2[0], sc.first2[1], sc.last2[0], sc.last2[1], diag);
        u0_send(out);
    } else if (strcmp(line, "CAM_BOOT_ENTER") == 0) {
        cam_flasher_enter_boot(out, sizeof(out));
        u0_send(out);
    } else if (strncmp(line, "SLIP ", 5) == 0) {
        static char slip_out[1200];
        sup_kick(SUP_MAIN);
        cam_flasher_slip(line + 5, slip_out, sizeof(slip_out));
        u0_send(slip_out);
    } else if (strcmp(line, "CAM_BOOT_EXIT") == 0) {
        cam_flasher_exit_boot(out, sizeof(out));
        u0_send(out);
    } else {
        u0_send("@ERR unknown_cmd\n");
    }
}

void app_main(void)
{
    /* 1. Safe open-drain defaults on CAM control pins + force actuators OFF immediately */
    od_float(PIN_CAM_IO0);
    od_float(PIN_CAM_NRST);
    od_float(PIN_CAM_IO2);
    actuators_init();

    /* 2. RTC reset-reason tracking + raw flash A/B config & circular event log */
    sys_rtc_init_on_boot();
    sec_storage_init();
    sec_cfg_load();
    evlog_init();

    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);
    actuators_apply_polarity(&cfg);

    rtc_boot_info_t bi;
    sys_rtc_get_boot_info(&bi);
    char bmsg[36];
    snprintf(bmsg, sizeof(bmsg), "rst=%s boot=%lu",
             sys_rtc_reset_name(bi.last_reset_reason), (unsigned long)bi.boot_count);
    evlog_append(EV_BOOT, (int16_t)bi.last_reset_reason, (int16_t)(cfg.armed ? 1 : 0), bmsg);

    /* 3. High-speed UART0 debug/flash CLI */
    uart_config_t u0cfg = {
        .baud_rate = 921600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (!uart_is_driver_installed(UART_NUM_0)) {
        uart_driver_install(UART_NUM_0, 16384, 8192, 0, NULL, 0);
    }
    uart_param_config(UART_NUM_0, &u0cfg);
    uart_set_baudrate(UART_NUM_0, 921600);

    /* 4. Watchdog supervisor, SPI camera, FSM, interrupt LD2450, unified SIM800C + TLS Bale */
    sys_supervisor_init();
    cam_spi_init();
    alarm_fsm_init();
    alarm_fsm_set_alert_cb(on_fsm_alert);
    cam_spi_sync_led_state();
    ld2450_init();
    sim800_modem_init();

    u0_send("@READY {\"fw\":\"radar_hub\",\"ver\":\"3.2\",\"net\":\"2g_only\",\"wifi\":0,\"bt\":0}\n");

    static char line[CMD_BUF_SIZE];
    int pos = 0;
    uint8_t ch;
    while (1) {
        sup_kick(SUP_MAIN);
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(50));
        if (n <= 0) continue;
        if (ch == '\r') continue;
        if (ch == '\n') {
            if (pos > 0) {
                line[pos] = '\0';
                handle_cmd(line);
                pos = 0;
            }
        } else if (pos < CMD_BUF_SIZE - 1) {
            line[pos++] = (char)ch;
        } else {
            pos = 0;
        }
    }
}
