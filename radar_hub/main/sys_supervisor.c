#include "sys_supervisor.h"

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_ota_ops.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "pin_map.h"
#include "sys_storage.h"
#include "cam_spi.h"
#include "cam_flasher.h"
#include "ld2450.h"

static portMUX_TYPE    s_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t         s_last_kick_ms[SUP_COUNT];
static const int64_t   s_timeout_ms[SUP_COUNT] = {
    [SUP_RADAR] = 10000,
    [SUP_FSM]   = 10000,
    [SUP_MODEM] = 60000,
    [SUP_MAIN]  = 15000,
};
static const char     *s_slot_name[SUP_COUNT] = {
    [SUP_RADAR] = "radar",
    [SUP_FSM]   = "fsm",
    [SUP_MODEM] = "modem",
    [SUP_MAIN]  = "main",
};

static volatile bool     s_all_ok = true;
static volatile bool     s_ld_fault = false;
static volatile uint32_t s_cam_recov = 0;

void sup_kick(sup_slot_t slot)
{
    if (slot >= SUP_COUNT) return;
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    portENTER_CRITICAL(&s_lock);
    s_last_kick_ms[slot] = now_ms;
    portEXIT_CRITICAL(&s_lock);
}

bool sup_all_healthy(void) { return s_all_ok; }
uint32_t sup_get_cam_recoveries(void) { return s_cam_recov; }
bool sup_is_ld_fault(void) { return s_ld_fault; }

static void recover_cam_module(void)
{
    cam_spi_tri_state();
    od_float(PIN_CAM_IO0);
    od_float(PIN_CAM_IO2);
    od_low(PIN_CAM_NRST);
    vTaskDelay(pdMS_TO_TICKS(80));
    od_float(PIN_CAM_NRST);
    vTaskDelay(pdMS_TO_TICKS(450));
    bool ok = cam_spi_reinit();
    s_cam_recov++;
    evlog_append(EV_RECOVERY, (int16_t)s_cam_recov, ok ? 1 : 0, "cam_spi_reset");
}

static void supervisor_task(void *arg)
{
    (void)arg;
    esp_task_wdt_add(NULL);

    int64_t boot_ms = esp_timer_get_time() / 1000LL;
    int64_t next_cam_ms = boot_ms + 15000;
    int cam_fail_streak = 0;
    bool ota_marked = false;
    bool tripped = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        int64_t now_ms = esp_timer_get_time() / 1000LL;
        bool flashing = cam_flasher_is_active();

        /* 1. Check task heartbeats */
        bool ok = true;
        int failed_slot = -1;
        int64_t kicks[SUP_COUNT];
        portENTER_CRITICAL(&s_lock);
        for (int i = 0; i < SUP_COUNT; ++i) kicks[i] = s_last_kick_ms[i];
        portEXIT_CRITICAL(&s_lock);

        for (int i = 0; i < SUP_COUNT; ++i) {
            if (flashing && (i == SUP_MODEM || i == SUP_MAIN)) continue;
            if ((now_ms - kicks[i]) > s_timeout_ms[i]) {
                ok = false;
                failed_slot = i;
                break;
            }
        }
        s_all_ok = ok;

        if (ok) {
            esp_task_wdt_reset();
        } else if (!tripped) {
            tripped = true;
            char msg[36];
            snprintf(msg, sizeof(msg), "wdt_stall:%s", s_slot_name[failed_slot]);
            evlog_append(EV_FAULT, (int16_t)failed_slot, 0, msg);
            /* Stop feeding TWDT so hardware watchdog resets the MCU cleanly */
        }

        /* 2. Monitor LD2450 radar silence (>4 s) */
        int64_t ld_age = now_ms - ld2450_last_frame_ms();
        if ((now_ms - boot_ms) > 5000) {
            if (ld_age > 4000) {
                if (!s_ld_fault) {
                    s_ld_fault = true;
                    evlog_append(EV_FAULT, (int16_t)(ld_age / 1000), 0, "ld2450_silent");
                }
            } else if (s_ld_fault) {
                s_ld_fault = false;
                evlog_append(EV_RECOVERY, 0, 0, "ld2450_ok");
            }
        }

        /* 3. Monitor ESP32-CAM health every 15 s (skip during single-USB flashing) */
        if (!flashing && now_ms >= next_cam_ms) {
            next_cam_ms = now_ms + 15000;
            cam_spi_sync_led_state();
            bool cam_ok = false;
            uint32_t up = 0;
            bool ping_ok = cam_spi_ping(&cam_ok, &up);
            if (!ping_ok) {
                cam_fail_streak++;
                if (cam_fail_streak >= 3) {
                    cam_fail_streak = 0;
                    recover_cam_module();
                }
            } else {
                cam_fail_streak = 0;
            }
        }

        /* 4. Mark OTA app valid after 30 s healthy uptime */
        if (!ota_marked && (now_ms - boot_ms) >= 30000 && ok) {
            ota_marked = true;
            esp_ota_mark_app_valid_cancel_rollback();
        }
    }
}

void sys_supervisor_init(void)
{
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    portENTER_CRITICAL(&s_lock);
    for (int i = 0; i < SUP_COUNT; ++i) s_last_kick_ms[i] = now_ms;
    portEXIT_CRITICAL(&s_lock);

    esp_task_wdt_config_t wcfg = {
        .timeout_ms = 25000,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    if (esp_task_wdt_reconfigure(&wcfg) != ESP_OK) {
        esp_task_wdt_init(&wcfg);
    }

    xTaskCreatePinnedToCore(supervisor_task, "sup", 4096, NULL, 7, NULL, 0);
}
