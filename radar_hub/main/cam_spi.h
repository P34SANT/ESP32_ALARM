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

void cam_spi_init(void);
void cam_spi_tri_state(void);
bool cam_spi_reinit(void);
void cam_spi_set_led_mode(uint8_t mode);
void cam_spi_sync_led_state(void);

bool cam_spi_ping(bool *out_cam_ok, uint32_t *out_uptime_ms);

/* Two-phase API so callers (e.g. HTTPS multipart upload) know exact JPEG size before streaming.
 * On true return from cam_spi_prepare_jpeg(), caller MUST call cam_spi_finish_stream() to unlock SPI. */
bool cam_spi_prepare_jpeg(bool flash_en, uint32_t *out_size);
bool cam_spi_stream_prepared(uint32_t jsz, cam_chunk_cb_t cb, void *ctx);
void cam_spi_finish_stream(void);

bool cam_spi_stream_jpeg(bool flash_en, cam_chunk_cb_t cb, void *ctx,
                         uint32_t *out_size, uint32_t *out_ms);
void cam_spi_get_last_diag(char *out, size_t out_sz);
