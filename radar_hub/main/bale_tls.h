#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sys_storage.h"
#include "cmd_dispatch.h"

typedef struct {
    bool (*tcp_open)(void *ctx, const char *host, uint16_t port);
    int  (*tcp_send)(void *ctx, const uint8_t *data, size_t len);
    /* Returns >0 bytes read, 0 if no data ready within timeout_ms, -1 on EOF/error. */
    int  (*tcp_recv)(void *ctx, uint8_t *buf, size_t max_len, int timeout_ms);
    void (*tcp_close)(void *ctx);
    void (*kick)(void *ctx);
    void *ctx;
} bale_transport_t;

typedef struct {
    int64_t       chat_id;
    admin_entry_t admin;
    char          text[128];
} bale_cmd_t;

void bale_tls_init(const bale_transport_t *tr);
void bale_tls_reset(void);
bool bale_tls_is_connected(void);
void bale_tls_last_err(char *out, size_t out_sz);

bool bale_tls_get_me(const char *token, char *bot_user_out, size_t out_sz);
int  bale_tls_get_updates(const char *token, int64_t *io_offset, int timeout_s,
                          bale_cmd_t *out_cmds, int max_cmds, uint32_t *out_blocked_inc);
bool bale_tls_send_text(const char *token, int64_t chat_id, const char *text, bale_kb_t kb);
bool bale_tls_send_text_id(const char *token, int64_t chat_id, const char *text,
                           bale_kb_t kb, int64_t *out_msg_id);
bool bale_tls_edit_text(const char *token, int64_t chat_id, int64_t msg_id, const char *text);
bool bale_tls_send_photo_buf(const char *token, int64_t chat_id,
                             const char *filename, const char *mime,
                             const uint8_t *data, size_t len, const char *caption);
bool bale_tls_send_cam_photo(const char *token, int64_t chat_id, bool flash, const char *caption);
bool bale_tls_send_ring_photo(const char *token, int64_t chat_id, uint8_t steps_back, const char *caption);
