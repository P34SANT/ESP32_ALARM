#include "cam_spi.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "esp_timer.h"
#include "pin_map.h"
#include "sys_storage.h"
#include "alarm_fsm.h"

#define SPI_FRAME_SIZE  1024
#define SPI_PAYLOAD_MAX 1000
#define SPI_CLK_HZ      (6 * 1000 * 1000) /* Reliable 6 MHz over jumper wires */

#define CMD_PING        0x01
#define CMD_CAPTURE     0x02
#define CMD_READ_CHUNK  0x03
#define CMD_PREP_RING   0x04
#define CMD_GET_VISION  0x05

#define ROFF_VISION     0xFFFFFFFEUL

#define ST_IDLE         0
#define ST_CAPTURING    1
#define ST_READY        2
#define ST_ERR          3

typedef struct __attribute__((packed)) {
    uint8_t  magic[2];
    uint8_t  cmd;
    uint8_t  flags;
    uint32_t offset;
    uint32_t seq;
} spi_req_hdr_t;

typedef struct __attribute__((packed)) {
    char     magic[4];
    uint8_t  cam_ok;
    uint8_t  state;
    uint16_t chunk_len;
    uint32_t jpeg_size;
    uint32_t reply_offset;
    uint16_t jpeg_crc16;
    uint16_t chunk_crc16;
    uint32_t uptime_ms;
    uint8_t  payload[SPI_PAYLOAD_MAX];
} spi_resp_pkt_t;

static SemaphoreHandle_t   s_spi_mux = NULL;
static spi_device_handle_t s_spi_dev = NULL;
static bool                s_bus_ready = false;
static bool                s_stream_held = false;
static uint32_t            s_seq = 1;
static volatile uint8_t    s_led_mode = CAM_LED_DISARMED;
static char                s_last_diag[128] = "";
static cam_vision_t        s_cached_vis;
static portMUX_TYPE        s_vis_lock = portMUX_INITIALIZER_UNLOCKED;

WORD_ALIGNED_ATTR static uint8_t s_tx[SPI_FRAME_SIZE];
WORD_ALIGNED_ATTR static uint8_t s_rx[SPI_FRAME_SIZE];

static uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static bool spi_xfer_locked(uint8_t cmd, uint8_t flags, uint32_t offset, spi_resp_pkt_t *out)
{
    if (!s_bus_ready || !s_spi_dev) return false;
    memset(s_tx, 0, sizeof(s_tx));
    spi_req_hdr_t *req = (spi_req_hdr_t *)s_tx;
    req->magic[0] = 0xA5;
    req->magic[1] = 0x5A;
    req->cmd = cmd;
    req->flags = (uint8_t)((flags & 0xF1u) | 0x08u | ((s_led_mode & 0x03u) << 1));
    req->offset = offset;
    req->seq = s_seq++;
    memset(s_rx, 0, sizeof(s_rx));

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = SPI_FRAME_SIZE * 8;
    t.tx_buffer = s_tx;
    t.rx_buffer = s_rx;

    if (spi_device_transmit(s_spi_dev, &t) != ESP_OK) return false;
    if (memcmp(s_rx, "CAM2", 4) != 0) return false;
    if (out) memcpy(out, s_rx, sizeof(*out));
    return true;
}

static bool init_bus_locked(void)
{
    if (s_spi_dev) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
    }
    if (s_bus_ready) {
        spi_bus_free(SPI3_HOST);
        s_bus_ready = false;
    }

    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_CAM_SPI_MOSI,
        .miso_io_num = PIN_CAM_SPI_MISO,
        .sclk_io_num = PIN_CAM_SPI_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_FRAME_SIZE,
    };
    if (spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SPI_CLK_HZ,
        .mode = 0,
        .spics_io_num = PIN_CAM_SPI_CS,
        .queue_size = 2,
    };
    if (spi_bus_add_device(SPI3_HOST, &devcfg, &s_spi_dev) != ESP_OK) {
        spi_bus_free(SPI3_HOST);
        return false;
    }
    s_bus_ready = true;
    return true;
}

void cam_spi_init(void)
{
    if (!s_spi_mux) {
        s_spi_mux = xSemaphoreCreateMutex();
    }
    xSemaphoreTake(s_spi_mux, portMAX_DELAY);
    init_bus_locked();
    xSemaphoreGive(s_spi_mux);
}

void cam_spi_tri_state(void)
{
    if (!s_spi_mux) return;
    xSemaphoreTake(s_spi_mux, portMAX_DELAY);
    if (s_spi_dev) {
        spi_bus_remove_device(s_spi_dev);
        s_spi_dev = NULL;
    }
    if (s_bus_ready) {
        spi_bus_free(SPI3_HOST);
        s_bus_ready = false;
    }
    pin_set_input_floating(PIN_CAM_SPI_SCLK);
    pin_set_input_floating(PIN_CAM_SPI_MISO);
    pin_set_input_floating(PIN_CAM_SPI_MOSI);
    pin_set_input_floating(PIN_CAM_SPI_CS);
    xSemaphoreGive(s_spi_mux);
}

bool cam_spi_reinit(void)
{
    if (!s_spi_mux) return false;
    xSemaphoreTake(s_spi_mux, portMAX_DELAY);
    bool ok = init_bus_locked();
    xSemaphoreGive(s_spi_mux);
    return ok;
}

void cam_spi_set_led_mode(uint8_t mode)
{
    s_led_mode = (uint8_t)(mode & 0x03u);
}

void cam_spi_sync_led_state(void)
{
    sec_config_t cfg;
    sec_cfg_get_copy(&cfg);
    fsm_state_t st = alarm_fsm_get_state();
    uint8_t target = CAM_LED_OFF;
    if (cfg.cam_led_en) {
        if (st == FSM_DISARMED) target = CAM_LED_DISARMED;
        else if (st == FSM_ALARM_LATCHED) target = CAM_LED_ALARM;
        else target = CAM_LED_ARMED;
    }
    bool changed = (target != s_led_mode);
    s_led_mode = target;
    if (changed) {
        cam_spi_ping(NULL, NULL);
    }
}

bool cam_spi_ping(bool *out_cam_ok, uint32_t *out_uptime_ms)
{
    if (!s_spi_mux) return false;
    if (xSemaphoreTake(s_spi_mux, pdMS_TO_TICKS(150)) != pdTRUE) return false;
    spi_resp_pkt_t r;
    bool ok = spi_xfer_locked(CMD_PING, 0, 0, &r);
    xSemaphoreGive(s_spi_mux);
    if (ok) {
        if (out_cam_ok) *out_cam_ok = (r.cam_ok != 0);
        if (out_uptime_ms) *out_uptime_ms = r.uptime_ms;
    }
    return ok;
}

bool cam_spi_get_vision(cam_vision_t *out)
{
    if (!s_spi_mux) return false;
    if (xSemaphoreTake(s_spi_mux, pdMS_TO_TICKS(250)) != pdTRUE) return false;
    spi_resp_pkt_t r;
    bool ok = false;
    if (spi_xfer_locked(CMD_GET_VISION, 0, 0, &r)) {
        vTaskDelay(pdMS_TO_TICKS(6));
        if (spi_xfer_locked(CMD_PING, 0, 0, &r) &&
            r.reply_offset == ROFF_VISION &&
            r.chunk_len == sizeof(cam_vision_t) &&
            crc16_ccitt(r.payload, sizeof(cam_vision_t)) == r.chunk_crc16) {
            cam_vision_t v;
            memcpy(&v, r.payload, sizeof(v));
            portENTER_CRITICAL(&s_vis_lock);
            s_cached_vis = v;
            portEXIT_CRITICAL(&s_vis_lock);
            if (out) *out = v;
            ok = true;
        }
    }
    xSemaphoreGive(s_spi_mux);
    return ok;
}

void cam_spi_get_cached_vision(cam_vision_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_vis_lock);
    *out = s_cached_vis;
    portEXIT_CRITICAL(&s_vis_lock);
}

bool cam_spi_prepare_ring_jpeg(uint8_t steps_back, uint32_t *out_size)
{
    if (!s_spi_mux || !out_size) return false;
    if (xSemaphoreTake(s_spi_mux, pdMS_TO_TICKS(3000)) != pdTRUE) {
        snprintf(s_last_diag, sizeof(s_last_diag), "ring_mux_tmo");
        return false;
    }
    spi_resp_pkt_t r;
    uint8_t flags = (uint8_t)((steps_back & 0x0Fu) << 4);
    if (!spi_xfer_locked(CMD_PREP_RING, flags, 0, &r)) {
        snprintf(s_last_diag, sizeof(s_last_diag), "ring_xfer_fail");
        xSemaphoreGive(s_spi_mux);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(15));
    bool ok = false;
    uint32_t jsz = 0;
    for (int i = 0; i < 6; ++i) {
        if (spi_xfer_locked(CMD_PING, 0, 0, &r) && r.state == ST_READY && r.jpeg_size > 100) {
            jsz = r.jpeg_size;
            ok = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!ok) {
        snprintf(s_last_diag, sizeof(s_last_diag), "ring_not_ready_st=%u", (unsigned)r.state);
        xSemaphoreGive(s_spi_mux);
        return false;
    }
    *out_size = jsz;
    s_stream_held = true;
    s_last_diag[0] = '\0';
    return true;
}

bool cam_spi_prepare_jpeg(bool flash_en, uint32_t *out_size)
{
    if (!s_spi_mux || !out_size) return false;
    if (xSemaphoreTake(s_spi_mux, pdMS_TO_TICKS(3000)) != pdTRUE) {
        snprintf(s_last_diag, sizeof(s_last_diag), "mux_timeout");
        return false;
    }

    int64_t t0_ms = esp_timer_get_time() / 1000LL;
    spi_resp_pkt_t r;

    /* 1. Trigger capture */
    if (!spi_xfer_locked(CMD_CAPTURE, flash_en ? 1 : 0, 0, &r)) {
        snprintf(s_last_diag, sizeof(s_last_diag), "cap_xfer_fail");
        xSemaphoreGive(s_spi_mux);
        return false;
    }

    /* Wait briefly for capture_task to flip state -> ST_CAPTURING -> ST_READY */
    vTaskDelay(pdMS_TO_TICKS(60));
    bool saw_cap = (r.state == ST_CAPTURING);
    bool ready = false;
    uint32_t jsz = 0;

    int64_t deadline = t0_ms + 3000;
    while ((esp_timer_get_time() / 1000LL) < deadline) {
        if (!spi_xfer_locked(CMD_PING, 0, 0, &r)) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (r.state == ST_CAPTURING) {
            saw_cap = true;
        } else if (r.state == ST_READY && r.jpeg_size > 100) {
            if (saw_cap || ((esp_timer_get_time() / 1000LL) - t0_ms) > 120) {
                jsz = r.jpeg_size;
                ready = true;
                break;
            }
        } else if (r.state == ST_ERR) {
            snprintf(s_last_diag, sizeof(s_last_diag), "cam_st_err");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    if (!ready || jsz == 0) {
        if (!s_last_diag[0]) {
            snprintf(s_last_diag, sizeof(s_last_diag), "prep_timeout_st=%u_jsz=%lu",
                     (unsigned)r.state, (unsigned long)r.jpeg_size);
        }
        xSemaphoreGive(s_spi_mux);
        return false;
    }

    *out_size = jsz;
    s_stream_held = true;
    s_last_diag[0] = '\0';
    return true;
}

bool cam_spi_stream_prepared(uint32_t jsz, cam_chunk_cb_t cb, void *ctx)
{
    if (!s_stream_held || !cb || jsz == 0) return false;
    spi_resp_pkt_t r;
    uint32_t off = 0;
    bool ok = true;

    while (off < jsz) {
        bool got_chunk = false;
        /* Non-pipelined safe request-wait-read (avoids hitting slave before spi_slave_transmit re-arms) */
        for (int tries = 0; tries < 10; ++tries) {
            if (!spi_xfer_locked(CMD_READ_CHUNK, 0, off, &r)) {
                snprintf(s_last_diag, sizeof(s_last_diag), "req_xfer_fail_off=%lu_magic=%02X%02X%02X%02X",
                         (unsigned long)off, s_rx[0], s_rx[1], s_rx[2], s_rx[3]);
                vTaskDelay(pdMS_TO_TICKS(12));
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(tries < 2 ? 6 : 12));
            bool xok = spi_xfer_locked(CMD_PING, 0, 0, &r);
            if (xok) {
                if (r.reply_offset == off && r.chunk_len > 0 && r.chunk_len <= SPI_PAYLOAD_MAX) {
                    uint16_t crc = crc16_ccitt(r.payload, r.chunk_len);
                    if (crc == r.chunk_crc16) {
                        if (off == 0 && (r.chunk_len < 2 || r.payload[0] != 0xFF || r.payload[1] != 0xD8)) {
                            snprintf(s_last_diag, sizeof(s_last_diag), "bad_soi_%02X%02X",
                                     r.payload[0], r.payload[1]);
                            ok = false;
                            break;
                        }
                        if (!cb(r.payload, r.chunk_len, ctx)) {
                            snprintf(s_last_diag, sizeof(s_last_diag), "cb_fail_off=%lu", (unsigned long)off);
                            ok = false;
                            break;
                        }
                        off += r.chunk_len;
                        got_chunk = true;
                        break;
                    } else {
                        snprintf(s_last_diag, sizeof(s_last_diag),
                                 "crc_off=%lu_calc=%04X_pkt=%04X_len=%u",
                                 (unsigned long)off, crc, r.chunk_crc16, (unsigned)r.chunk_len);
                    }
                } else {
                    snprintf(s_last_diag, sizeof(s_last_diag),
                             "hdr_off=%lu_st=%u_roff=%lu_len=%u_jsz=%lu",
                             (unsigned long)off, (unsigned)r.state,
                             (unsigned long)r.reply_offset, (unsigned)r.chunk_len, (unsigned long)jsz);
                }
            } else {
                snprintf(s_last_diag, sizeof(s_last_diag), "xfer_fail_off=%lu_magic=%02X%02X%02X%02X",
                         (unsigned long)off, s_rx[0], s_rx[1], s_rx[2], s_rx[3]);
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (!ok || !got_chunk) {
            ok = false;
            break;
        }
    }

    if (ok && off == jsz) s_last_diag[0] = '\0';
    return ok && off == jsz;
}

void cam_spi_get_last_diag(char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return;
    strlcpy(out, s_last_diag, out_sz);
}

void cam_spi_finish_stream(void)
{
    if (!s_spi_mux || !s_stream_held) return;
    s_stream_held = false;
    xSemaphoreGive(s_spi_mux);
}

typedef struct {
    cam_chunk_cb_t cb;
    void          *ctx;
    uint32_t       sent;
} stream_wrap_t;

static bool stream_wrap_cb(const uint8_t *data, size_t len, void *ctx)
{
    stream_wrap_t *w = (stream_wrap_t *)ctx;
    if (!w->cb(data, len, w->ctx)) return false;
    w->sent += (uint32_t)len;
    return true;
}

bool cam_spi_stream_jpeg(bool flash_en, cam_chunk_cb_t cb, void *ctx,
                         uint32_t *out_size, uint32_t *out_ms)
{
    int64_t t0_ms = esp_timer_get_time() / 1000LL;
    uint32_t jsz = 0;
    if (!cam_spi_prepare_jpeg(flash_en, &jsz)) {
        if (out_size) *out_size = 0;
        return false;
    }
    stream_wrap_t w = { .cb = cb, .ctx = ctx, .sent = 0 };
    bool ok = cam_spi_stream_prepared(jsz, stream_wrap_cb, &w);
    cam_spi_finish_stream();
    if (out_size) *out_size = w.sent;
    if (out_ms) *out_ms = (uint32_t)((esp_timer_get_time() / 1000LL) - t0_ms);
    return ok;
}
