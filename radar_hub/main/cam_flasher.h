#pragma once

#include <stdbool.h>
#include <stddef.h>

void cam_flasher_enter_boot(char *out_json, size_t out_sz);
bool cam_flasher_slip(const char *args, char *out_buf, size_t out_sz);
void cam_flasher_exit_boot(char *out_json, size_t out_sz);
bool cam_flasher_is_active(void);
