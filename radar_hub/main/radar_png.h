#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "ld2450.h"
#include "sys_storage.h"
#include "cam_spi.h"

#define RADAR_PNG_W 320
#define RADAR_PNG_H 240

/* Builds a compressed (RFC 1951 fixed-Huffman DEFLATE) 320x240 4-bit indexed PNG
 * into a static internal buffer (typical ~2.5-7 KB for fast 2G GPRS upload).
 * Zero heap allocation. Returned pointer remains valid until the next call. */
bool radar_png_build(const ld_snapshot_t *snap,
                     const sec_config_t *cfg,
                     int sim_csq,
                     bool sim_ok,
                     bool lamp_on,
                     bool siren_on,
                     const uint8_t **out_buf,
                     size_t *out_len);

/* Formats Option A pure color-block 11x7 live radar graph (no ASCII lines)
 * for Bale editMessageText live tracking (~350-450 bytes UTF-8). */
void radar_format_live_blocks(const ld_snapshot_t *snap,
                              const sec_config_t *cfg,
                              int csq,
                              bool lamp_on,
                              bool siren_on,
                              const cam_vision_t *vis,
                              char *out,
                              size_t out_sz);
