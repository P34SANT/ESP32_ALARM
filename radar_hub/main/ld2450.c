#include "ld2450.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "pin_map.h"
#include "sys_storage.h"
#include "sys_supervisor.h"
#include "alarm_fsm.h"

static QueueHandle_t  s_uart_q = NULL;
static portMUX_TYPE   s_lock = portMUX_INITIALIZER_UNLOCKED;
static ld_snapshot_t  s_snap;
static volatile int64_t s_last_frame_ms = 0;

/* 2D EMA smoothing state per target slot */
static bool  s_ema_valid[3];
static float s_ema_x[3];
static float s_ema_y[3];

int64_t ld2450_last_frame_ms(void)
{
    int64_t t;
    portENTER_CRITICAL(&s_lock);
    t = s_last_frame_ms;
    portEXIT_CRITICAL(&s_lock);
    return t;
}

void ld2450_get_snapshot(ld_snapshot_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_snap;
    portEXIT_CRITICAL(&s_lock);
    fsm_state_t st = alarm_fsm_get_state();
    out->armed = (st != FSM_DISARMED);
    out->alarm_active = (st == FSM_ALARM_LATCHED);
}

static int16_t decode_signed_mag(const uint8_t *p)
{
    uint16_t raw = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    int16_t mag = (int16_t)(raw & 0x7FFF);
    return (raw & 0x8000) ? mag : (int16_t)(-mag);
}

static void process_frame(const uint8_t *f, int64_t now_ms, uint16_t cur_hz,
                          uint32_t frame_cnt, uint32_t ovf_cnt)
{
    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);

    ld_snapshot_t next;
    memset(&next, 0, sizeof(next));
    next.hz = cur_hz;
    next.frame_count = frame_cnt;
    next.ovf_count = ovf_cnt;
    next.last_frame_ms = now_ms;

    const float alpha = 0.45f;
    int16_t first_x = 0, first_y = 0, first_spd = 0;

    for (int i = 0; i < 3; ++i) {
        int off = 4 + i * 8;
        int16_t rx = decode_signed_mag(&f[off]);
        int16_t ry = decode_signed_mag(&f[off + 2]);
        int16_t spd = decode_signed_mag(&f[off + 4]);
        uint16_t res = (uint16_t)f[off + 6] | ((uint16_t)f[off + 7] << 8);
        bool active = (rx != 0 || ry != 0 || res != 0);
        next.targets[i].active = active;
        if (active) {
            if (!s_ema_valid[i]) {
                s_ema_x[i] = (float)rx;
                s_ema_y[i] = (float)ry;
                s_ema_valid[i] = true;
            } else {
                s_ema_x[i] = alpha * (float)rx + (1.0f - alpha) * s_ema_x[i];
                s_ema_y[i] = alpha * (float)ry + (1.0f - alpha) * s_ema_y[i];
            }
            int16_t x = (int16_t)lroundf(s_ema_x[i]);
            int16_t y = (int16_t)lroundf(s_ema_y[i]);

            next.active_count++;
            next.targets[i].x_mm = x;
            next.targets[i].y_mm = y;
            next.targets[i].speed_cms = spd;
            next.targets[i].res_mm = res;
            float dist = sqrtf((float)x * (float)x + (float)y * (float)y);
            next.targets[i].dist_mm = (uint16_t)dist;
            next.targets[i].angle_deg = atan2f((float)x, (float)y) * (180.0f / 3.14159265f);

            bool in_zone = (x >= cfg.zone_xmin_mm && x <= cfg.zone_xmax_mm &&
                            y >= cfg.zone_ymin_mm && y <= cfg.zone_ymax_mm);
            bool in_mask = cfg.mask_enabled &&
                           (x >= cfg.mask_xmin_mm && x <= cfg.mask_xmax_mm &&
                            y >= cfg.mask_ymin_mm && y <= cfg.mask_ymax_mm);
            bool spd_ok = (cfg.min_speed_cms <= 0) || (abs((int)spd) >= (int)cfg.min_speed_cms);

            next.targets[i].masked = in_mask;
            next.targets[i].inside = (in_zone && !in_mask && spd_ok);
            if (next.targets[i].inside) {
                if (next.inside_count == 0) {
                    first_x = x;
                    first_y = y;
                    first_spd = spd;
                }
                next.inside_count++;
            }
        } else {
            s_ema_valid[i] = false;
        }
    }

    portENTER_CRITICAL(&s_lock);
    s_snap = next;
    s_last_frame_ms = now_ms;
    portEXIT_CRITICAL(&s_lock);

    sensor_event_t ev = {
        .src = SENSOR_SRC_LD2450,
        .confidence = next.inside_count > 0 ? 100 : 0,
        .inside_count = next.inside_count,
        .x_mm = first_x,
        .y_mm = first_y,
        .speed_cms = first_spd,
        .ts_ms = now_ms,
    };
    alarm_fsm_post_sensor(&ev);
}

static void ld2450_task(void *arg)
{
    (void)arg;
    uart_event_t evt;
    uint8_t buf[512];
    uint8_t frame[30];
    int fpos = 0;
    uint32_t frame_cnt = 0;
    uint32_t ovf_cnt = 0;
    uint32_t hz_cnt = 0;
    uint16_t cur_hz = 0;
    int64_t hz_win_ms = esp_timer_get_time() / 1000LL;

    while (1) {
        sup_kick(SUP_RADAR);
        bool got = (xQueueReceive(s_uart_q, &evt, pdMS_TO_TICKS(250)) == pdTRUE);
        int64_t now_ms = esp_timer_get_time() / 1000LL;

        if ((now_ms - hz_win_ms) >= 1000) {
            cur_hz = (uint16_t)hz_cnt;
            hz_cnt = 0;
            hz_win_ms = now_ms;
            portENTER_CRITICAL(&s_lock);
            s_snap.hz = cur_hz;
            portEXIT_CRITICAL(&s_lock);
        }

        if (!got) continue;

        if (evt.type == UART_FIFO_OVF || evt.type == UART_BUFFER_FULL) {
            ovf_cnt++;
            uart_flush_input(LD2450_UART_NUM);
            xQueueReset(s_uart_q);
            fpos = 0;
            continue;
        }
        if (evt.type != UART_DATA) continue;

        int n = uart_read_bytes(LD2450_UART_NUM, buf,
                                evt.size < sizeof(buf) ? evt.size : sizeof(buf), 0);
        for (int i = 0; i < n; ++i) {
            uint8_t b = buf[i];
            if (fpos == 0) {
                if (b == 0xAA) frame[fpos++] = b;
            } else if (fpos == 1) {
                if (b == 0xFF) frame[fpos++] = b;
                else fpos = (b == 0xAA) ? 1 : 0;
            } else if (fpos == 2) {
                if (b == 0x03) frame[fpos++] = b;
                else fpos = (b == 0xAA) ? 1 : 0;
            } else if (fpos == 3) {
                if (b == 0x00) frame[fpos++] = b;
                else fpos = (b == 0xAA) ? 1 : 0;
            } else {
                frame[fpos++] = b;
                if (fpos == 30) {
                    if (frame[28] == 0x55 && frame[29] == 0xCC) {
                        frame_cnt++;
                        hz_cnt++;
                        process_frame(frame, now_ms, cur_hz, frame_cnt, ovf_cnt);
                    }
                    fpos = 0;
                }
            }
        }
    }
}

void ld2450_init(void)
{
    memset(&s_snap, 0, sizeof(s_snap));
    memset(s_ema_valid, 0, sizeof(s_ema_valid));
    s_last_frame_ms = esp_timer_get_time() / 1000LL;

    uart_config_t ucfg = {
        .baud_rate = LD2450_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(LD2450_UART_NUM, 2048, 512, 16, &s_uart_q, 0);
    uart_param_config(LD2450_UART_NUM, &ucfg);
    uart_set_pin(LD2450_UART_NUM, PIN_LD2450_TX, PIN_LD2450_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    xTaskCreatePinnedToCore(ld2450_task, "ld2450", 4096, NULL, 6, NULL, 1);
}
