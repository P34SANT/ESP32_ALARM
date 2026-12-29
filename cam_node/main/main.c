#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "jpeg_decoder.h"

/* AI-Thinker ESP32-CAM OV2640 Pinout */
#define CAM_PIN_PWDN    32
#define CAM_PIN_RESET   -1
#define CAM_PIN_XCLK    0
#define CAM_PIN_SIOD    26
#define CAM_PIN_SIOC    27
#define CAM_PIN_D7      35
#define CAM_PIN_D6      34
#define CAM_PIN_D5      39
#define CAM_PIN_D4      36
#define CAM_PIN_D3      21
#define CAM_PIN_D2      19
#define CAM_PIN_D1      18
#define CAM_PIN_D0      5
#define CAM_PIN_VSYNC   25
#define CAM_PIN_HREF    23
#define CAM_PIN_PCLK    22
#define CAM_PIN_FLASH   4
#define CAM_PIN_RED_LED 33  /* Rear red SMD LED on AI-Thinker ESP32-CAM (active-LOW) */

/* Red status LED modes pushed via SPI req->flags bits [2:1] when bit 3 is set */
enum {
    CAM_LED_OFF      = 0,
    CAM_LED_DISARMED = 1,
    CAM_LED_ARMED    = 2,
    CAM_LED_ALARM    = 3,
};

/* HSPI / microSD slot pins wired to Main ESP32 SPI3_HOST */
#define SPI_PIN_SCLK    14
#define SPI_PIN_MISO    12
#define SPI_PIN_MOSI    13
#define SPI_PIN_CS      15

#define SPI_FRAME_SIZE  1024
#define SPI_PAYLOAD_MAX 1000
#define SNAP_BUF_MAX    (128 * 1024)

/* Pre-trigger circular JPEG ring buffer in 8 MB PSRAM */
#define RING_SLOTS      12
#define RING_SLOT_MAX   (64 * 1024)
#define RING_TICK_MS    700

/* 1/8-scale VGA decode (80x60) for AE/AWB-invariant structural diff */
#define VIS_W           80
#define VIS_H           60
#define TILE_COLS       8
#define TILE_ROWS       6
#define TILE_COUNT      (TILE_COLS * TILE_ROWS) /* 48 tiles of 10x10 px */

/* Protocol Commands from Master */
#define CMD_PING        0x01
#define CMD_CAPTURE     0x02
#define CMD_READ_CHUNK  0x03
#define CMD_PREP_RING   0x04
#define CMD_GET_VISION  0x05

/* Special reply_offset tag for vision telemetry packet */
#define ROFF_VISION     0xFFFFFFFEUL

/* Snapshot State */
#define ST_IDLE         0
#define ST_CAPTURING    1
#define ST_READY        2
#define ST_ERR          3

typedef struct __attribute__((packed)) {
    uint8_t  magic[2];   /* 0xA5, 0x5A */
    uint8_t  cmd;
    uint8_t  flags;      /* bit0=flash, bits[2:1]=led_mode, bit3=led_valid, bits[7:4]=ring_back */
    uint32_t offset;
    uint32_t seq;
} spi_req_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  vis_left;
    uint8_t  vis_center;
    uint8_t  vis_right;
    uint8_t  vis_max;
    uint8_t  ring_count;
    uint8_t  luma_mean;
    uint8_t  dark_flag;
    uint8_t  tamper_flag;
    uint32_t bg_frames;
    uint32_t ring_seq;
} cam_vision_t;

_Static_assert(sizeof(cam_vision_t) == 16, "cam_vision_t must be 16 bytes");

typedef struct __attribute__((packed)) {
    char     magic[4];       /* "CAM2" */
    uint8_t  cam_ok;
    uint8_t  state;          /* ST_* */
    uint16_t chunk_len;
    uint32_t jpeg_size;
    uint32_t reply_offset;   /* 0xFFFFFFFF status-only, 0xFFFFFFFE vision telemetry */
    uint16_t jpeg_crc16;
    uint16_t chunk_crc16;
    uint32_t uptime_ms;
    uint8_t  payload[SPI_PAYLOAD_MAX];
} spi_resp_pkt_t;

_Static_assert(sizeof(spi_resp_pkt_t) == SPI_FRAME_SIZE, "spi_resp_pkt_t must be 1024 bytes");

typedef struct {
    uint8_t *buf;
    uint32_t len;
    uint16_t crc16;
} ring_slot_t;

static bool              s_cam_ok = false;
static uint8_t          *s_snap_buf = NULL;
static size_t            s_snap_cap = 0;
static SemaphoreHandle_t s_snap_mux = NULL;
static SemaphoreHandle_t s_ring_mux = NULL;
static TaskHandle_t      s_cap_task = NULL;

static ring_slot_t       s_ring[RING_SLOTS];
static uint8_t           s_ring_head = 0;    /* Next write slot */
static uint8_t           s_ring_count = 0;   /* Valid slots (0..RING_SLOTS) */
static uint32_t          s_ring_seq = 0;

/* Vision scratch buffers (allocated once at boot, zero runtime malloc) */
static uint16_t         *s_dec_rgb565 = NULL;
static uint8_t          *s_dec_work = NULL;
static uint8_t           s_luma[VIS_W * VIS_H];
static float             s_bg[TILE_COUNT];
static uint32_t          s_bg_frames = 0;
static cam_vision_t      s_vision;
static portMUX_TYPE      s_vis_lock = portMUX_INITIALIZER_UNLOCKED;

static volatile uint8_t  s_state = ST_IDLE;
static volatile uint32_t s_jpeg_size = 0;
static volatile uint16_t s_jpeg_crc16 = 0;
static volatile bool     s_req_flash = false;
static volatile bool     s_req_capture = false;
static volatile uint32_t s_frame_id = 0;
static volatile uint8_t  s_led_mode = CAM_LED_DISARMED;
static uint32_t          s_led_step = 0;

static void red_led_tick_cb(void *arg)
{
    (void)arg;
    uint32_t step = s_led_step++;
    uint8_t m = s_led_mode;
    int level = 1; /* active-LOW: 1 = OFF, 0 = ON */
    if (m == CAM_LED_DISARMED) {
        level = ((step % 20) == 0) ? 0 : 1; /* 100 ms blink every 2 s */
    } else if (m == CAM_LED_ARMED) {
        level = 0; /* solid ON */
    } else if (m == CAM_LED_ALARM) {
        level = (step & 1) ? 0 : 1; /* 5 Hz rapid strobe */
    }
    gpio_set_level(CAM_PIN_RED_LED, level);
}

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

static bool init_camera(void)
{
    camera_config_t cfg = {
        .pin_pwdn = CAM_PIN_PWDN,
        .pin_reset = CAM_PIN_RESET,
        .pin_xclk = CAM_PIN_XCLK,
        .pin_sccb_sda = CAM_PIN_SIOD,
        .pin_sccb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7,
        .pin_d6 = CAM_PIN_D6,
        .pin_d5 = CAM_PIN_D5,
        .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3,
        .pin_d2 = CAM_PIN_D2,
        .pin_d1 = CAM_PIN_D1,
        .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC,
        .pin_href = CAM_PIN_HREF,
        .pin_pclk = CAM_PIN_PCLK,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_VGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST,
    };

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        printf("CAM_INIT_ERR: 0x%x\n", (unsigned)err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_brightness(s, 0);
        s->set_contrast(s, 0);
        s->set_saturation(s, 0);
        s->set_whitebal(s, 1);
        s->set_awb_gain(s, 1);
        s->set_exposure_ctrl(s, 1);
        s->set_gain_ctrl(s, 1);
    }
    return true;
}

static void init_ring_and_vision(void)
{
    s_ring_mux = xSemaphoreCreateMutex();
    memset(&s_vision, 0, sizeof(s_vision));
    memset(s_bg, 0, sizeof(s_bg));

    for (int i = 0; i < RING_SLOTS; ++i) {
        s_ring[i].buf = (uint8_t *)heap_caps_malloc(RING_SLOT_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        s_ring[i].len = 0;
        s_ring[i].crc16 = 0;
    }
    s_dec_rgb565 = (uint16_t *)heap_caps_malloc(VIS_W * VIS_H * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_dec_rgb565) s_dec_rgb565 = (uint16_t *)malloc(VIS_W * VIS_H * 2);
    s_dec_work = (uint8_t *)malloc(4096);
}

static void analyze_frame_vision(const uint8_t *jpg, size_t jpg_len)
{
    if (!jpg || jpg_len < 64 || !s_dec_rgb565 || !s_dec_work) return;

    esp_jpeg_image_cfg_t jcfg = {
        .indata = (uint8_t *)jpg,
        .indata_size = (uint32_t)jpg_len,
        .outbuf = (uint8_t *)s_dec_rgb565,
        .outbuf_size = VIS_W * VIS_H * 2,
        .out_format = JPEG_IMAGE_FORMAT_RGB565,
        .out_scale = JPEG_IMAGE_SCALE_1_8,
        .flags = { .swap_color_bytes = 0 },
        .advanced = {
            .working_buffer = s_dec_work,
            .working_buffer_size = 4096,
        },
    };
    esp_jpeg_image_output_t out_img;
    if (esp_jpeg_decode(&jcfg, &out_img) != ESP_OK ||
        out_img.width != VIS_W || out_img.height != VIS_H) {
        return;
    }

    uint32_t luma_sum = 0;
    for (int i = 0; i < VIS_W * VIS_H; ++i) {
        uint16_t px = s_dec_rgb565[i];
        uint32_t r = ((px >> 11) & 0x1F) << 3;
        uint32_t g = ((px >> 5) & 0x3F) << 2;
        uint32_t b = (px & 0x1F) << 3;
        uint8_t y = (uint8_t)((r * 77u + g * 150u + b * 29u) >> 8);
        s_luma[i] = y;
        luma_sum += y;
    }
    uint32_t luma_mean = luma_sum / (VIS_W * VIS_H);
    bool dark = (luma_mean < 35);

    uint32_t edge_total = 0;
    float col_score[3] = { 0.0f, 0.0f, 0.0f };
    int col_cnt[3] = { 0, 0, 0 };

    for (int ty = 0; ty < TILE_ROWS; ++ty) {
        for (int tx = 0; tx < TILE_COLS; ++tx) {
            uint32_t t_luma = 0;
            uint32_t t_edge = 0;
            int y0 = ty * 10;
            int x0 = tx * 10;
            for (int y = y0; y < y0 + 9; ++y) {
                const uint8_t *row = &s_luma[y * VIS_W + x0];
                const uint8_t *nxt = &s_luma[(y + 1) * VIS_W + x0];
                for (int x = 0; x < 9; ++x) {
                    t_luma += row[x];
                    int gx = abs((int)row[x + 1] - (int)row[x]);
                    int gy = abs((int)nxt[x] - (int)row[x]);
                    t_edge += (uint32_t)(gx + gy);
                }
            }
            edge_total += t_edge;
            float tile_l = (float)t_luma / 81.0f;
            float tile_e = (float)t_edge / 81.0f;
            /* AE/AWB-invariant normalized structural edge signature */
            float sig = (tile_e * 64.0f) / (tile_l + 16.0f);

            int idx = ty * TILE_COLS + tx;
            if (s_bg_frames == 0) {
                s_bg[idx] = sig;
            } else {
                float diff = fabsf(sig - s_bg[idx]);
                float norm = (diff * 100.0f) / (s_bg[idx] + 12.0f);
                if (norm > 100.0f) norm = 100.0f;

                /* Update background EMA slowly (faster during first 8 frames) */
                float alpha = (s_bg_frames < 8) ? 0.25f : ((norm < 22.0f) ? 0.025f : 0.004f);
                s_bg[idx] = alpha * sig + (1.0f - alpha) * s_bg[idx];

                /* Map 8 columns into overlapping Left (0..2), Center (2..5), Right (5..7) */
                if (tx <= 2) { col_score[0] += norm; col_cnt[0]++; }
                if (tx >= 2 && tx <= 5) { col_score[1] += norm; col_cnt[1]++; }
                if (tx >= 5) { col_score[2] += norm; col_cnt[2]++; }
            }
        }
    }

    uint32_t edge_mean = edge_total / (TILE_COUNT * 81U);
    bool tamper = (jpg_len < 2200) || (edge_mean < 4 && luma_mean > 15);
    if (s_bg_frames < 0xFFFFFFFFUL) s_bg_frames++;

    uint8_t sL = col_cnt[0] ? (uint8_t)lroundf(col_score[0] / (float)col_cnt[0]) : 0;
    uint8_t sC = col_cnt[1] ? (uint8_t)lroundf(col_score[1] / (float)col_cnt[1]) : 0;
    uint8_t sR = col_cnt[2] ? (uint8_t)lroundf(col_score[2] / (float)col_cnt[2]) : 0;
    uint8_t sM = sL;
    if (sC > sM) sM = sC;
    if (sR > sM) sM = sR;

    portENTER_CRITICAL(&s_vis_lock);
    s_vision.vis_left = sL;
    s_vision.vis_center = sC;
    s_vision.vis_right = sR;
    s_vision.vis_max = sM;
    s_vision.ring_count = s_ring_count;
    s_vision.luma_mean = (uint8_t)luma_mean;
    s_vision.dark_flag = dark ? 1 : 0;
    s_vision.tamper_flag = tamper ? 1 : 0;
    s_vision.bg_frames = s_bg_frames;
    s_vision.ring_seq = s_ring_seq;
    portEXIT_CRITICAL(&s_vis_lock);
}

static void store_ring_frame(const uint8_t *buf, size_t len)
{
    if (!buf || len < 100 || len > RING_SLOT_MAX || buf[0] != 0xFF || buf[1] != 0xD8) return;
    if (!s_ring_mux) return;
    uint16_t crc = crc16_ccitt(buf, len);
    if (xSemaphoreTake(s_ring_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        ring_slot_t *slot = &s_ring[s_ring_head];
        if (slot->buf) {
            memcpy(slot->buf, buf, len);
            slot->len = (uint32_t)len;
            slot->crc16 = crc;
            s_ring_head = (uint8_t)((s_ring_head + 1) % RING_SLOTS);
            if (s_ring_count < RING_SLOTS) s_ring_count++;
            s_ring_seq++;
        }
        xSemaphoreGive(s_ring_mux);
    }
}

static void prep_ring_to_snap(uint8_t steps_back)
{
    if (!s_ring_mux || !s_snap_mux || !s_snap_buf) { s_state = ST_ERR; return; }
    if (xSemaphoreTake(s_ring_mux, pdMS_TO_TICKS(100)) != pdTRUE) { s_state = ST_ERR; return; }
    if (s_ring_count == 0) {
        xSemaphoreGive(s_ring_mux);
        s_state = ST_ERR;
        return;
    }
    if (steps_back >= s_ring_count) steps_back = (uint8_t)(s_ring_count - 1);
    int idx = (int)s_ring_head - 1 - (int)steps_back;
    while (idx < 0) idx += RING_SLOTS;
    ring_slot_t *slot = &s_ring[idx];

    if (slot->buf && slot->len > 100 && slot->len <= s_snap_cap &&
        xSemaphoreTake(s_snap_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        memcpy(s_snap_buf, slot->buf, slot->len);
        s_jpeg_size = slot->len;
        s_jpeg_crc16 = slot->crc16;
        s_state = ST_READY;
        xSemaphoreGive(s_snap_mux);
    } else {
        s_state = ST_ERR;
    }
    xSemaphoreGive(s_ring_mux);
}

static void capture_task(void *arg)
{
    (void)arg;
    while (1) {
        uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(RING_TICK_MS));
        if (!s_cam_ok || !s_snap_buf) {
            if (notified || s_req_capture) { s_req_capture = false; s_state = ST_ERR; }
            continue;
        }

        if (notified || s_req_capture) {
            s_req_capture = false;
            bool flash = s_req_flash;
            if (flash) {
                gpio_set_level(CAM_PIN_FLASH, 1);
                vTaskDelay(pdMS_TO_TICKS(140));
            }
            camera_fb_t *stale = esp_camera_fb_get();
            if (stale) esp_camera_fb_return(stale);

            camera_fb_t *fb = esp_camera_fb_get();
            gpio_set_level(CAM_PIN_FLASH, 0);

            if (!fb || fb->len < 4 || fb->len > s_snap_cap ||
                fb->buf[0] != 0xFF || fb->buf[1] != 0xD8) {
                if (fb) esp_camera_fb_return(fb);
                s_jpeg_size = 0;
                s_jpeg_crc16 = 0;
                s_state = ST_ERR;
                continue;
            }
            uint16_t crc = crc16_ccitt(fb->buf, fb->len);
            if (xSemaphoreTake(s_snap_mux, pdMS_TO_TICKS(500)) == pdTRUE) {
                memcpy(s_snap_buf, fb->buf, fb->len);
                s_jpeg_size = (uint32_t)fb->len;
                s_jpeg_crc16 = crc;
                s_frame_id++;
                s_state = ST_READY;
                xSemaphoreGive(s_snap_mux);
            } else {
                s_state = ST_ERR;
            }
            if (!flash) {
                store_ring_frame(fb->buf, fb->len);
                analyze_frame_vision(fb->buf, fb->len);
            }
            esp_camera_fb_return(fb);
        } else if (s_state != ST_CAPTURING) {
            /* Rolling 700 ms PSRAM pre-trigger ring buffer + structural vision analysis */
            camera_fb_t *fb = esp_camera_fb_get();
            if (fb) {
                if (fb->len > 100 && fb->buf[0] == 0xFF && fb->buf[1] == 0xD8) {
                    store_ring_frame(fb->buf, fb->len);
                    analyze_frame_vision(fb->buf, fb->len);
                }
                esp_camera_fb_return(fb);
            }
        }
    }
}

static void fill_response(spi_resp_pkt_t *resp, uint32_t want_offset, bool want_vision)
{
    memset(resp, 0, sizeof(*resp));
    memcpy(resp->magic, "CAM2", 4);
    resp->cam_ok = s_cam_ok ? 1 : 0;
    resp->state = s_state;
    resp->jpeg_size = s_jpeg_size;
    resp->jpeg_crc16 = s_jpeg_crc16;
    resp->uptime_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    resp->reply_offset = 0xFFFFFFFFUL;
    resp->chunk_len = 0;
    resp->chunk_crc16 = 0;

    if (want_vision) {
        cam_vision_t v;
        portENTER_CRITICAL(&s_vis_lock);
        v = s_vision;
        v.ring_count = s_ring_count;
        v.ring_seq = s_ring_seq;
        portEXIT_CRITICAL(&s_vis_lock);
        memcpy(resp->payload, &v, sizeof(v));
        resp->reply_offset = ROFF_VISION;
        resp->chunk_len = sizeof(v);
        resp->chunk_crc16 = crc16_ccitt(resp->payload, sizeof(v));
        return;
    }

    if (want_offset != 0xFFFFFFFFUL && s_snap_buf && s_state == ST_READY) {
        if (xSemaphoreTake(s_snap_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
            uint32_t jsz = s_jpeg_size;
            if (want_offset < jsz) {
                uint32_t rem = jsz - want_offset;
                uint16_t clen = (rem > SPI_PAYLOAD_MAX) ? SPI_PAYLOAD_MAX : (uint16_t)rem;
                memcpy(resp->payload, s_snap_buf + want_offset, clen);
                resp->reply_offset = want_offset;
                resp->chunk_len = clen;
                resp->chunk_crc16 = crc16_ccitt(resp->payload, clen);
            }
            xSemaphoreGive(s_snap_mux);
        }
    }
}

void app_main(void)
{
    /* Keep onboard white flash LED OFF; rear red LED (GPIO33, active-LOW) starts OFF */
    gpio_config_t led = {
        .pin_bit_mask = (1ULL << CAM_PIN_FLASH) | (1ULL << CAM_PIN_RED_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led);
    gpio_set_level(CAM_PIN_FLASH, 0);
    gpio_set_level(CAM_PIN_RED_LED, 1);

    esp_timer_handle_t led_tmr = NULL;
    esp_timer_create_args_t lta = { .callback = red_led_tick_cb, .name = "red_led" };
    if (esp_timer_create(&lta, &led_tmr) == ESP_OK) {
        esp_timer_start_periodic(led_tmr, 100000); /* 100 ms tick */
    }

    s_snap_mux = xSemaphoreCreateMutex();
    s_snap_buf = (uint8_t *)heap_caps_malloc(SNAP_BUF_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_snap_buf) {
        s_snap_cap = SNAP_BUF_MAX;
    } else {
        s_snap_buf = (uint8_t *)malloc(48 * 1024);
        s_snap_cap = s_snap_buf ? (48 * 1024) : 0;
    }
    init_ring_and_vision();

    s_cam_ok = init_camera();

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    printf("@CAM_READY {\"ver\":\"1.2\",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"psram_kb\":%u,\"cam_ok\":%d,\"cap\":%u,\"ring\":%d}\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
           esp_psram_is_initialized() ? (unsigned)(esp_psram_get_size() / 1024U) : 0U,
           s_cam_ok ? 1 : 0, (unsigned)s_snap_cap, RING_SLOTS);
    fflush(stdout);

    xTaskCreatePinnedToCore(capture_task, "cam_cap", 6144, NULL, 5, &s_cap_task, 1);

    /* Wait briefly so Main ESP32 has released IO0/IO2 and armed SPI3 */
    vTaskDelay(pdMS_TO_TICKS(150));

    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_PIN_MOSI,
        .miso_io_num = SPI_PIN_MISO,
        .sclk_io_num = SPI_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_FRAME_SIZE,
    };
    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = SPI_PIN_CS,
        .queue_size = 2,
        .flags = 0,
    };
    ESP_ERROR_CHECK(spi_slave_initialize(SPI2_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));

    WORD_ALIGNED_ATTR static uint8_t tx_buf[SPI_FRAME_SIZE];
    WORD_ALIGNED_ATTR static uint8_t rx_buf[SPI_FRAME_SIZE];
    uint32_t next_offset = 0xFFFFFFFFUL;
    bool next_vision = false;

    while (1) {
        fill_response((spi_resp_pkt_t *)tx_buf, next_offset, next_vision);
        next_vision = false;
        memset(rx_buf, 0, sizeof(rx_buf));

        spi_slave_transaction_t t;
        memset(&t, 0, sizeof(t));
        t.length = SPI_FRAME_SIZE * 8;
        t.tx_buffer = tx_buf;
        t.rx_buffer = rx_buf;

        if (spi_slave_transmit(SPI2_HOST, &t, portMAX_DELAY) == ESP_OK) {
            const spi_req_hdr_t *req = (const spi_req_hdr_t *)rx_buf;
            if (req->magic[0] == 0xA5 && req->magic[1] == 0x5A) {
                if (req->flags & 0x08) {
                    s_led_mode = (uint8_t)((req->flags >> 1) & 0x03);
                }
                if (req->cmd == CMD_CAPTURE) {
                    if (s_state != ST_CAPTURING) {
                        s_req_flash = (req->flags & 0x01) != 0;
                        s_req_capture = true;
                        s_state = ST_CAPTURING;
                        if (s_cap_task) xTaskNotifyGive(s_cap_task);
                    }
                    next_offset = 0xFFFFFFFFUL;
                } else if (req->cmd == CMD_READ_CHUNK) {
                    next_offset = req->offset;
                } else if (req->cmd == CMD_PREP_RING) {
                    uint8_t back = (uint8_t)((req->flags >> 4) & 0x0F);
                    prep_ring_to_snap(back);
                    next_offset = 0xFFFFFFFFUL;
                } else if (req->cmd == CMD_GET_VISION) {
                    next_vision = true;
                    next_offset = 0xFFFFFFFFUL;
                } else {
                    next_offset = 0xFFFFFFFFUL;
                }
            }
        }
    }
}
