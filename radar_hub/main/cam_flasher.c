#include "cam_flasher.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "pin_map.h"
#include "cam_spi.h"
#include "sim800_modem.h"

static bool s_active = false;

static void json_esc(const uint8_t *src, size_t len, char *dst, size_t dst_sz)
{
    size_t j = 0;
    for (size_t i = 0; i < len && j + 4 < dst_sz; ++i) {
        uint8_t c = src[i];
        if (c == '"' || c == '\\') { dst[j++] = '\\'; dst[j++] = (char)c; }
        else if (c == '\r') { dst[j++] = '\\'; dst[j++] = 'r'; }
        else if (c == '\n') { dst[j++] = '\\'; dst[j++] = 'n'; }
        else if (c >= 0x20 && c < 0x7F) { dst[j++] = (char)c; }
        else { dst[j++] = '.'; }
    }
    dst[j] = '\0';
}

static int hval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int hdec(const char *hex, uint8_t *out, int max_out)
{
    int n = 0;
    while (*hex && *(hex + 1) && n < max_out) {
        while (*hex == ' ') hex++;
        if (!*hex || !*(hex + 1)) break;
        int hi = hval(hex[0]), lo = hval(hex[1]);
        if (hi < 0 || lo < 0) return -1;
        out[n++] = (uint8_t)((hi << 4) | lo);
        hex += 2;
    }
    return n;
}

void cam_flasher_enter_boot(char *out_json, size_t out_sz)
{
    /* 1. Tri-state SPI bus before CAM reset */
    cam_spi_tri_state();

    /* 2. Pause & detach SIM800C UART1 (holds D27 idle HIGH) */
    sim800_modem_pause();

    /* Attach UART1 to verified swapped CAM flash pair (RX=17, TX=16) @ 115200 */
    uart_config_t ucfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(UART_NUM_1, 4096, 2048, 0, NULL, 0);
    uart_param_config(UART_NUM_1, &ucfg);
    uart_set_pin(UART_NUM_1, PIN_CAM_FLASH_TX, PIN_CAM_FLASH_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_flush_input(UART_NUM_1);
    s_active = true;

    /* 3. Pull D4 (IO0) and D33 (IO2) strictly open-drain LOW */
    od_low(PIN_CAM_IO0);
    od_low(PIN_CAM_IO2);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* 4. Pulse D26 (GND/R) open-drain LOW ~80 ms then release */
    od_low(PIN_CAM_NRST);
    vTaskDelay(pdMS_TO_TICKS(80));
    od_float(PIN_CAM_NRST);

    /* 5. Wait ~150 ms for ROM bootloader to sample IO0/IO2 */
    uint8_t banner[384];
    int blen = 0;
    int64_t t1 = esp_timer_get_time() / 1000LL + 150;
    while ((esp_timer_get_time() / 1000LL) < t1) {
        int avail = (int)sizeof(banner) - blen;
        if (avail > 0) {
            int n = uart_read_bytes(UART_NUM_1, banner + blen, avail, pdMS_TO_TICKS(15));
            if (n > 0) blen += n;
        } else vTaskDelay(pdMS_TO_TICKS(15));
    }

    /* Immediately release D4 and D33 back to high-Z INPUT */
    od_float(PIN_CAM_IO0);
    od_float(PIN_CAM_IO2);

    /* 6. Drain remaining ROM boot banner */
    int64_t t2 = esp_timer_get_time() / 1000LL + 150;
    while ((esp_timer_get_time() / 1000LL) < t2) {
        int avail = (int)sizeof(banner) - blen;
        if (avail > 0) {
            int n = uart_read_bytes(UART_NUM_1, banner + blen, avail, pdMS_TO_TICKS(15));
            if (n > 0) blen += n;
        } else vTaskDelay(pdMS_TO_TICKS(15));
    }

    char esc[700];
    json_esc(banner, (size_t)blen, esc, sizeof(esc));
    snprintf(out_json, out_sz,
             "@CAM_BOOT {\"cam_rx\":%d,\"cam_tx\":%d,\"banner_len\":%d,\"banner\":\"%s\"}\n",
             PIN_CAM_FLASH_RX, PIN_CAM_FLASH_TX, blen, esc);
}

bool cam_flasher_slip(const char *args, char *out_buf, size_t out_sz)
{
    if (!s_active) {
        snprintf(out_buf, out_sz, "@SLIP_ERR not_in_cam_boot\n");
        return false;
    }
    char *endp = NULL;
    long timeout_ms = strtol(args, &endp, 10);
    if (timeout_ms <= 0 || timeout_ms > 30000) timeout_ms = 1000;
    while (*endp == ' ') endp++;

    static uint8_t tx_raw[2600];
    int tx_len = hdec(endp, tx_raw, sizeof(tx_raw));
    if (tx_len <= 0) {
        snprintf(out_buf, out_sz, "@SLIP_ERR bad_hex\n");
        return false;
    }

    uart_flush_input(UART_NUM_1);
    uart_write_bytes(UART_NUM_1, tx_raw, tx_len);

    static uint8_t rx_raw[512];
    int rx_len = 0;
    bool in_frame = false;
    int64_t deadline = esp_timer_get_time() / 1000LL + timeout_ms;

    while ((esp_timer_get_time() / 1000LL) < deadline) {
        uint8_t b = 0;
        int n = uart_read_bytes(UART_NUM_1, &b, 1, pdMS_TO_TICKS(10));
        if (n <= 0) continue;
        if (!in_frame) {
            if (b == 0xC0) {
                in_frame = true;
                rx_len = 0;
                rx_raw[rx_len++] = 0xC0;
            }
        } else {
            if (b == 0xC0) {
                if (rx_len == 1) continue;
                if (rx_len < (int)sizeof(rx_raw)) rx_raw[rx_len++] = 0xC0;
                int hp = snprintf(out_buf, out_sz, "@SLIP ");
                for (int i = 0; i < rx_len && hp + 4 < (int)out_sz; ++i) {
                    hp += snprintf(out_buf + hp, out_sz - hp, "%02X", rx_raw[i]);
                }
                out_buf[hp++] = '\n';
                out_buf[hp] = '\0';
                return true;
            }
            if (rx_len < (int)sizeof(rx_raw) - 1) rx_raw[rx_len++] = b;
        }
    }
    snprintf(out_buf, out_sz, "@SLIP_ERR timeout\n");
    return false;
}

void cam_flasher_exit_boot(char *out_json, size_t out_sz)
{
    if (s_active) {
        uart_driver_delete(UART_NUM_1);
        s_active = false;
    }
    pin_set_input_floating(PIN_CAM_FLASH_RX);
    pin_set_input_floating(PIN_CAM_FLASH_TX);
    od_float(PIN_CAM_IO0);
    od_float(PIN_CAM_IO2);
    cam_spi_tri_state();

    /* Pulse D26 open-drain LOW ~80 ms and release to boot cam_node app */
    od_low(PIN_CAM_NRST);
    vTaskDelay(pdMS_TO_TICKS(80));
    od_float(PIN_CAM_NRST);

    /* Wait for cam_node OV2640 init & SPI2 slave arming */
    vTaskDelay(pdMS_TO_TICKS(450));

    sim800_modem_resume();
    bool spi_ok = cam_spi_reinit();
    snprintf(out_json, out_sz, "@CAM_EXIT {\"ok\":1,\"spi_init\":%d}\n", spi_ok ? 1 : 0);
}

bool cam_flasher_is_active(void)
{
    return s_active;
}
