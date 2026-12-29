#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef bool (*cam_chunk_cb_t)(const uint8_t *data, size_t len, void *ctx);

/* ESP32-CAM rear red SMD LED modes (GPIO33 active-LOW; white flashlight stays OFF) */
enum {
    CAM_LED_OFF      = 0,
    CAM_LED_DISARMED = 1,
    CAM_LED_ARMED    = 2,
    CAM_LED_ALARM    = 3,
};

/* AE/AWB-invariant structural vision + pre-trigger ring telemetry from cam_node v1.2 */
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

void cam_spi_init(void);
void cam_spi_tri_state(void);
bool cam_spi_reinit(void);
void cam_spi_set_led_mode(uint8_t mode);
void cam_spi_sync_led_state(void);

bool cam_spi_ping(bool *out_cam_ok, uint32_t *out_uptime_ms);
bool cam_spi_get_vision(cam_vision_t *out);
void cam_spi_get_cached_vision(cam_vision_t *out);

/* Two-phase API so callers know exact JPEG size before streaming.
 * On true return, caller MUST call cam_spi_finish_stream() to unlock SPI. */
bool cam_spi_prepare_jpeg(bool flash_en, uint32_t *out_size);
bool cam_spi_prepare_ring_jpeg(uint8_t steps_back, uint32_t *out_size);
bool cam_spi_stream_prepared(uint32_t jsz, cam_chunk_cb_t cb, void *ctx);
void cam_spi_finish_stream(void);

bool cam_spi_stream_jpeg(bool flash_en, cam_chunk_cb_t cb, void *ctx,
                         uint32_t *out_size, uint32_t *out_ms);
void cam_spi_get_last_diag(char *out, size_t out_sz);
