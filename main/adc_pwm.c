/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

// ADC (one-shot)
#include "esp_adc/adc_oneshot.h"
#include "hal/adc_types.h"

#include <inttypes.h>
// (Si luego calibras en mV, deja este include y la lógica de cali; por ahora no se usa)
// #include "esp_adc/adc_cali_scheme.h"

// =====================
// 1) Pines (hardware)
// =====================
#define POT_GPIO        32     // Potenciómetro → ADC1 (GPIO32)
#define LDR_DO_GPIO     33     // HW-072 DO → entrada digital
#define LED_GPIO        23     // LED por PWM (LEDC)
#define BUZZER_GPIO     18     // Buzzer pasivo por PWM (LEDC)

// =====================
// 2) ADC (potenciómetro)
// =====================
#define POT_ADC_UNIT        ADC_UNIT_1
#define POT_ADC_CHANNEL     ADC_CHANNEL_4       // ADC1_CH4 ≡ GPIO32
#define POT_ADC_BITWIDTH    ADC_BITWIDTH_12     // 0..4095
#define POT_ADC_ATTEN       3.3     // ~0..3.3 V recomendado

// =====================
// 3) EMA (suavizado)
// =====================
#define EMA_ALPHA           0.10f
#define SAMPLE_PERIOD_MS    250

// =====================
// 4) LEDC (PWM) — LED
// =====================
#define LEDC_LED_TIMER          LEDC_TIMER_0
#define LEDC_LED_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_LED_CHANNEL        LEDC_CHANNEL_0
#define LEDC_LED_DUTY_RES       LEDC_TIMER_13_BIT     // 13 bits
#define LEDC_LED_FREQUENCY      5000                  // 5 kHz
#define LEDC_MAX_DUTY           ((1 << 13) - 1)       // 0..8191

// =====================
// 5) LEDC (PWM) — Buzzer
// =====================
#define LEDC_BUZ_TIMER          LEDC_TIMER_1
#define LEDC_BUZ_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_BUZ_CHANNEL        LEDC_CHANNEL_1
#define BUZ_FREQ_MIN_HZ         200
#define BUZ_FREQ_MAX_HZ         2000

// =====================
// 6) CSV / bitácora
// =====================
#define CSV_HEADER  "t_ms,pot_raw,pot_ema,ldr_do"

// =====================
// 7) Variables base
// =====================
static uint32_t t_ms = 0;
static int      pot_raw = 0;
static float    pot_ema = 0.0f;
static int      ldr_do  = 0;

static adc_oneshot_unit_handle_t adc1_handle = NULL;

// ===== Inits =====
static void init_gpio_inputs(void) {
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << LDR_DO_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);
}

static void init_adc_pot(void) {
    adc_oneshot_unit_init_cfg_t unit_cfg = { .unit_id = POT_ADC_UNIT };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc1_handle));

    adc_oneshot_chan_cfg_t ch_cfg = {
        .bitwidth = POT_ADC_BITWIDTH,
        .atten    = POT_ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, POT_ADC_CHANNEL, &ch_cfg));
}

static void init_ledc_led(void) {
    ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LED_MODE,
        .timer_num       = LEDC_LED_TIMER,
        .duty_resolution = LEDC_LED_DUTY_RES,   // ✅ resolución (no el valor máx)
        .freq_hz         = LEDC_LED_FREQUENCY,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));

    ledc_channel_config_t ccfg = {
        .gpio_num   = LED_GPIO,
        .speed_mode = LEDC_LED_MODE,
        .channel    = LEDC_LED_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_LED_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
}

static void init_ledc_buzzer(void) {
    ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_BUZ_MODE,
        .timer_num       = LEDC_BUZ_TIMER,
        .duty_resolution = LEDC_LED_DUTY_RES,
        .freq_hz         = BUZ_FREQ_MIN_HZ,    // arranque
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));

    ledc_channel_config_t ccfg = {
        .gpio_num   = BUZZER_GPIO,
        .speed_mode = LEDC_BUZ_MODE,
        .channel    = LEDC_BUZ_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_BUZ_TIMER,
        .duty       = 0,    // silencio inicial
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ccfg));
}

// ----- helpers para mapping -----
static inline int clamp_int(int x, int lo, int hi) { return x < lo ? lo : (x > hi ? hi : x); }
static inline int map_range_int(int x, int in_min, int in_max, int out_min, int out_max) {
    long num = (long)(x - in_min) * (out_max - out_min);
    long den = (long)(in_max - in_min);
    return (int)(out_min + (den ? num / den : 0));
}

// ===== Tarea de muestreo =====
static void sampling_task(void *arg) {
    printf(CSV_HEADER "\n");

    bool first = true;
    for (;;) {
        int raw = 0;
        if (adc_oneshot_read(adc1_handle, POT_ADC_CHANNEL, &raw) == ESP_OK) {
            pot_raw = raw;
            if (first) {
                pot_ema = (float)pot_raw;
                first = false;
            } else {
                pot_ema = (EMA_ALPHA * (float)pot_raw) + (1.0f - EMA_ALPHA) * pot_ema;
            }
        }
        ldr_do = gpio_get_level(LDR_DO_GPIO);

         // --- NUEVO: EMA -> brillo LED ---
        int ema_int = (int)(pot_ema + 0.5f);                  // 0..4095
        ema_int = clamp_int(ema_int, 0, 4095);
        int duty = map_range_int(ema_int, 0, 4095, 0, LEDC_MAX_DUTY);
        // Si tu LED es activo-bajo, descomenta la siguiente línea
        //duty = LEDC_MAX_DUTY - duty;

        ledc_set_duty(LEDC_LED_MODE, LEDC_LED_CHANNEL, duty);
        ledc_update_duty(LEDC_LED_MODE, LEDC_LED_CHANNEL);
        // --- fin NUEVO ---

        // --- NUEVO: EMA -> buzzer (frecuencia) ---
        int freq = map_range_int(ema_int, 0, 4095, BUZ_FREQ_MIN_HZ, BUZ_FREQ_MAX_HZ);
        freq = clamp_int(freq, BUZ_FREQ_MIN_HZ, BUZ_FREQ_MAX_HZ);

        // Actualiza la frecuencia del timer del buzzer
        ledc_set_freq(LEDC_BUZ_MODE, LEDC_BUZ_TIMER, (uint32_t)freq);

        // Define un duty para el buzzer (p. ej., 50% o 25% si lo quieres más bajo)
        int buz_duty = LEDC_MAX_DUTY / 2;   // 50%
        // int buz_duty = LEDC_MAX_DUTY / 4; // 25% (más silencioso)

        // Opcional: “mute” con el LDR; si no quieres mutear, comenta este if
        if (ldr_do == 0) {                  // por ejemplo: 0 = silencio
            buz_duty = 0;
        }

        // Aplica duty al canal del buzzer
        ledc_set_duty(LEDC_BUZ_MODE, LEDC_BUZ_CHANNEL, buz_duty);
        ledc_update_duty(LEDC_BUZ_MODE, LEDC_BUZ_CHANNEL);

        printf("%" PRIu32 ",%d,%.2f,%d\n", t_ms, pot_raw, pot_ema, ldr_do);
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS)); // ✅ macro moderna
        t_ms += SAMPLE_PERIOD_MS;
    }
}

// ===== app_main =====
void app_main(void) {
    init_gpio_inputs();
    init_adc_pot();
    init_ledc_led();
    init_ledc_buzzer();
    // Ejecuta la tarea de muestreo (no reiniciar el chip aquí)
    xTaskCreate(sampling_task, "sampling_task", 4096, NULL, 1, NULL);
}
