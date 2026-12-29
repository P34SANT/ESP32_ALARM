#pragma once

#include "driver/gpio.h"

/* Verified Live Hardware Pinout (COM29 — ESP32-D0WD-V3, 4 MB Flash, zero wire changes)
 * RESERVED / NEVER TOUCH: D12 (GPIO12), D2 (GPIO2), D15 (GPIO15)
 * FUTURE INPUT-ONLY ADC1/IRQ PINS: GPIO34, GPIO35, GPIO36 (VP), GPIO39 (VN)
 */

/* HLK-LD2450 24 GHz 2D Radar (UART2 @ 256000) */
#define PIN_LD2450_RX      23   /* Main RX <- LD2450 TX */
#define PIN_LD2450_TX      22   /* Main TX -> LD2450 RX */
#define LD2450_UART_NUM    UART_NUM_2
#define LD2450_BAUD        256000

/* SIM800C HW-537 (UART1 @ 115200 — PWX permanently grounded, 1000 uF cap on VBAT) */
#define PIN_SIM800_RX      14   /* Main RX <- SIM800C TXD */
#define PIN_SIM800_TX      27   /* Main TX -> SIM800C RXD */
#define SIM800_UART_NUM    UART_NUM_1
#define SIM800_BAUD        115200

/* ESP32-CAM Flash UART (UART1 remapped ONLY during single-USB flash; swapped vs doc) */
#define PIN_CAM_FLASH_RX   17   /* Main RX <- CAM U0TXD */
#define PIN_CAM_FLASH_TX   16   /* Main TX -> CAM U0RXD */

/* ESP32-CAM Control (STRICT Open-Drain / High-Z ONLY — NEVER drive push-pull HIGH!) */
#define PIN_CAM_IO0        4    /* CAM IO0 (also OV2640 20 MHz XCLK at runtime) */
#define PIN_CAM_NRST       26   /* CAM GND/R (nRST) */
#define PIN_CAM_IO2        33   /* CAM IO2 (overrides onboard 47k pull-up during download) */

/* ESP32-CAM SPI Link (SPI3_HOST Master @ 6 MHz, Mode 0, DMA) */
#define PIN_CAM_SPI_SCLK   18   /* -> CAM IO14 */
#define PIN_CAM_SPI_MISO   19   /* <- CAM IO12 (MTDI) */
#define PIN_CAM_SPI_MOSI   21   /* -> CAM IO13 */
#define PIN_CAM_SPI_CS     5    /* -> CAM IO15 */

/* Actuators (safe OFF at boot before any subsystem starts) */
#define PIN_SIREN_MOSFET   25   /* Loud alarm MOSFET gate (add 10k pull-down to GND) */
#define PIN_LAMP_RELAY     32   /* Lamp relay control (free RTC GPIO) */
#define PIN_BUZZER_PWM     13   /* Passive buzzer via LEDC PWM (free RTC GPIO) */

static inline void od_low(int pin)
{
    gpio_set_level(pin, 0);
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    gpio_set_direction(pin, GPIO_MODE_OUTPUT);
}

static inline void od_float(int pin)
{
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_FLOATING);
}

static inline void pin_set_input_floating(int pin)
{
    gpio_reset_pin(pin);
    gpio_set_direction(pin, GPIO_MODE_INPUT);
    gpio_set_pull_mode(pin, GPIO_FLOATING);
}
