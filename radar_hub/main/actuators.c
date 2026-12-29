#include "actuators.h"

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "pin_map.h"

#define BUZ_LEDC_MODE   LEDC_LOW_SPEED_MODE
#define BUZ_LEDC_TIMER  LEDC_TIMER_0
#define BUZ_LEDC_CH     LEDC_CHANNEL_0
#define BUZ_LEDC_DUTY   512 /* 50% of 10-bit */

static portMUX_TYPE           s_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile bool          s_lamp_on = false;
static volatile bool          s_siren_on = false;
static volatile bool          s_lamp_active_low = false;
static volatile bool          s_siren_active_low = false;
static volatile uint32_t      s_siren_max_s = 120;
static volatile buzzer_mode_t s_buz_mode = BUZ_OFF;
static volatile uint32_t      s_buz_step = 0;

static esp_timer_handle_t s_lamp_off_tmr = NULL;
static esp_timer_handle_t s_siren_off_tmr = NULL;
static esp_timer_handle_t s_buz_tick_tmr = NULL;

static void write_lamp_pin(bool on)
{
    int lvl = s_lamp_active_low ? (on ? 0 : 1) : (on ? 1 : 0);
    gpio_set_level(PIN_LAMP_RELAY, lvl);
}

static void write_siren_pin(bool on)
{
    int lvl = s_siren_active_low ? (on ? 0 : 1) : (on ? 1 : 0);
    gpio_set_level(PIN_SIREN_MOSFET, lvl);
}

static void buz_tone(uint32_t freq_hz, bool on)
{
    if (on && freq_hz >= 200 && freq_hz <= 8000) {
        ledc_set_freq(BUZ_LEDC_MODE, BUZ_LEDC_TIMER, freq_hz);
        ledc_set_duty(BUZ_LEDC_MODE, BUZ_LEDC_CH, BUZ_LEDC_DUTY);
    } else {
        ledc_set_duty(BUZ_LEDC_MODE, BUZ_LEDC_CH, 0);
    }
    ledc_update_duty(BUZ_LEDC_MODE, BUZ_LEDC_CH);
}

static void lamp_off_cb(void *arg)
{
    (void)arg;
    s_lamp_on = false;
    write_lamp_pin(false);
}

static void siren_off_cb(void *arg)
{
    (void)arg;
    s_siren_on = false;
    write_siren_pin(false);
}

static void buz_tick_cb(void *arg)
{
    (void)arg;
    buzzer_mode_t m;
    uint32_t step;
    portENTER_CRITICAL(&s_lock);
    m = s_buz_mode;
    step = s_buz_step++;
    portEXIT_CRITICAL(&s_lock);

    switch (m) {
        case BUZ_OFF:
            buz_tone(0, false);
            break;
        case BUZ_ARM_CHIRP:
            if (step < 2) buz_tone(2400, true);
            else if (step < 3) buz_tone(0, false);
            else if (step < 5) buz_tone(3100, true);
            else { buz_tone(0, false); s_buz_mode = BUZ_OFF; }
            break;
        case BUZ_DISARM_CHIRP:
            if (step < 2) buz_tone(3100, true);
            else if (step < 3) buz_tone(0, false);
            else if (step < 6) buz_tone(2100, true);
            else { buz_tone(0, false); s_buz_mode = BUZ_OFF; }
            break;
        case BUZ_EXIT_TICK:
            buz_tone(2200, (step % 10) == 0);
            break;
        case BUZ_ENTRY_WARN:
            buz_tone(2900, (step % 4) < 2);
            break;
        case BUZ_ALARM_TONE:
            buz_tone(((step / 4) & 1) ? 3200 : 2400, true);
            break;
        case BUZ_FAULT_CHIRP:
            if (step < 2 || (step >= 4 && step < 6) || (step >= 8 && step < 10)) buz_tone(1600, true);
            else if (step < 12) buz_tone(0, false);
            else { buz_tone(0, false); s_buz_mode = BUZ_OFF; }
            break;
    }
}

void actuators_init(void)
{
    /* Force safe OFF outputs immediately at boot */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_SIREN_MOSFET) | (1ULL << PIN_LAMP_RELAY),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    write_siren_pin(false);
    write_lamp_pin(false);

    /* Hardware LEDC PWM for passive buzzer */
    ledc_timer_config_t ltmr = {
        .speed_mode = BUZ_LEDC_MODE,
        .timer_num = BUZ_LEDC_TIMER,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz = 2400,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&ltmr);

    ledc_channel_config_t lch = {
        .gpio_num = PIN_BUZZER_PWM,
        .speed_mode = BUZ_LEDC_MODE,
        .channel = BUZ_LEDC_CH,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BUZ_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ledc_channel_config(&lch);

    esp_timer_create_args_t lamp_args = { .callback = lamp_off_cb, .name = "lamp_off" };
    esp_timer_create(&lamp_args, &s_lamp_off_tmr);

    esp_timer_create_args_t siren_args = { .callback = siren_off_cb, .name = "siren_off" };
    esp_timer_create(&siren_args, &s_siren_off_tmr);

    esp_timer_create_args_t buz_args = { .callback = buz_tick_cb, .name = "buz_tick" };
    esp_timer_create(&buz_args, &s_buz_tick_tmr);
    esp_timer_start_periodic(s_buz_tick_tmr, 50000); /* 50 ms tick */
}

void actuators_apply_polarity(const sec_config_t *cfg)
{
    if (!cfg) return;
    s_lamp_active_low = cfg->lamp_active_low;
    s_siren_active_low = cfg->siren_active_low;
    s_siren_max_s = (cfg->siren_max_s >= 5 && cfg->siren_max_s <= 300) ? cfg->siren_max_s : 120;
    write_lamp_pin(s_lamp_on);
    write_siren_pin(s_siren_on);
}

void actuators_set_lamp(bool on, uint32_t duration_s)
{
    if (s_lamp_off_tmr) esp_timer_stop(s_lamp_off_tmr);
    s_lamp_on = on;
    write_lamp_pin(on);
    if (on && duration_s > 0 && s_lamp_off_tmr) {
        if (duration_s > 3600) duration_s = 3600;
        esp_timer_start_once(s_lamp_off_tmr, (uint64_t)duration_s * 1000000ULL);
    }
}

void actuators_set_siren(bool on, uint32_t duration_s)
{
    if (s_siren_off_tmr) esp_timer_stop(s_siren_off_tmr);
    if (!on) {
        s_siren_on = false;
        write_siren_pin(false);
        return;
    }
    uint32_t max_s = s_siren_max_s;
    if (max_s < 1 || max_s > 300) max_s = 120;
    if (duration_s == 0 || duration_s > max_s) duration_s = max_s;
    s_siren_on = true;
    write_siren_pin(true);
    if (s_siren_off_tmr) {
        esp_timer_start_once(s_siren_off_tmr, (uint64_t)duration_s * 1000000ULL);
    }
}

void actuators_set_buzzer(buzzer_mode_t mode)
{
    portENTER_CRITICAL(&s_lock);
    s_buz_mode = mode;
    s_buz_step = 0;
    portEXIT_CRITICAL(&s_lock);
    if (mode == BUZ_OFF) buz_tone(0, false);
}

void actuators_all_alarm_off(void)
{
    actuators_set_siren(false, 0);
    actuators_set_buzzer(BUZ_OFF);
}

void actuators_get_state(bool *out_lamp_on, bool *out_siren_on, buzzer_mode_t *out_buz)
{
    if (out_lamp_on) *out_lamp_on = s_lamp_on;
    if (out_siren_on) *out_siren_on = s_siren_on;
    if (out_buz) *out_buz = s_buz_mode;
}
