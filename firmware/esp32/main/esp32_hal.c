/* ESP32-S3 HAL for the portable firmware core (ESP-IDF v6.1.x, new-style drivers only:
 * driver/pulse_cnt.h, driver/mcpwm_prelude.h, driver/uart.h, esp_adc/adc_oneshot.h).
 * Status: IMPLEMENTED_NOT_RUN - written against the ESP-IDF v6.1.1 documentation and the
 * pcnt rotary-encoder / mcpwm bdc-speed-control examples; never compiled or run here.
 *
 * HAL contract (hal.h) as implemented:
 *  - now_us: esp_timer_get_time() truncated to uint32 (monotonic, wraps every ~71.6 min).
 *  - encoder_raw: PCNT count with overflow accumulation (watch points at the limits), cast to
 *    uint16 - a wrapping 16-bit quadrature count as the core expects.
 *  - motor_set: duty latched in the MCPWM comparator + DIR GPIO at any time; it drives the
 *    bridge only while the shared enable line is high.
 *  - motor_enable(false): enable line low (driver sleep / coast), independent of the duty.
 *  - tx_write: uart_tx_chars() fills only the free TX FIFO space and never blocks.
 *  - hw_watchdog_kick: esp_task_wdt_reset() for the calling (control) task. */
#include "esp32_hal.h"

#include <math.h>
#include <string.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "rso_hal";

#define PWM_PERIOD_TICKS (RSO_PWM_RESOLUTION_HZ / RSO_PWM_FREQ_HZ)

typedef struct {
    pcnt_unit_handle_t pcnt[RSO_WHEEL_COUNT];
    mcpwm_cmpr_handle_t cmpr[RSO_WHEEL_COUNT];
    gpio_num_t dir_pin[RSO_WHEEL_COUNT];
    int dir_sign[RSO_WHEEL_COUNT];
    adc_oneshot_unit_handle_t adc;
    adc_cali_handle_t adc_cali; /* NULL when calibration is unavailable */
} esp32_hal_ctx_t;

static esp32_hal_ctx_t s_ctx;

/* ---- time ------------------------------------------------------------------------------ */
static uint32_t hal_now_us(void *ctx)
{
    (void)ctx;
    return (uint32_t)(uint64_t)esp_timer_get_time();
}

/* ---- encoders -------------------------------------------------------------------------- */
static esp_err_t encoder_init(pcnt_unit_handle_t *unit, gpio_num_t a, gpio_num_t b)
{
    const pcnt_unit_config_t unit_cfg = {
        .high_limit = INT16_MAX,
        .low_limit = INT16_MIN,
        .flags.accum_count = 1, /* keep the count across limit resets */
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, unit), TAG, "pcnt unit");
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = RSO_ENC_GLITCH_NS};
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(*unit, &filter), TAG, "glitch filter");

    pcnt_channel_handle_t ch_a = NULL, ch_b = NULL;
    const pcnt_chan_config_t a_cfg = {.edge_gpio_num = a, .level_gpio_num = b};
    const pcnt_chan_config_t b_cfg = {.edge_gpio_num = b, .level_gpio_num = a};
    ESP_RETURN_ON_ERROR(pcnt_new_channel(*unit, &a_cfg, &ch_a), TAG, "pcnt chan a");
    ESP_RETURN_ON_ERROR(pcnt_new_channel(*unit, &b_cfg, &ch_b), TAG, "pcnt chan b");
    /* x4 quadrature decoding (as in the ESP-IDF rotary encoder example). */
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_INCREASE),
                        TAG, "edge a");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                        TAG, "level a");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_DECREASE),
                        TAG, "edge b");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE),
                        TAG, "level b");
    /* Overflow compensation: the limits must be watch points when accum_count is enabled. */
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(*unit, INT16_MAX), TAG, "watch high");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(*unit, INT16_MIN), TAG, "watch low");
    ESP_RETURN_ON_ERROR(pcnt_unit_enable(*unit), TAG, "pcnt enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(*unit), TAG, "pcnt clear"); /* applies watch pts */
    return pcnt_unit_start(*unit);
}

static uint16_t hal_encoder_raw(void *ctx, uint8_t wheel)
{
    esp32_hal_ctx_t *c = (esp32_hal_ctx_t *)ctx;
    int count = 0;
    if (wheel >= RSO_WHEEL_COUNT || pcnt_unit_get_count(c->pcnt[wheel], &count) != ESP_OK) {
        return 0; /* a frozen count is caught by the core's stall / tracking detection */
    }
    return (uint16_t)(uint32_t)count; /* modulo 2^16: the core accumulates wrap-safe deltas */
}

/* ---- motors ---------------------------------------------------------------------------- */
static esp_err_t pwm_init(gpio_num_t pwm_l, gpio_num_t pwm_r)
{
    mcpwm_timer_handle_t timer = NULL;
    const mcpwm_timer_config_t timer_cfg = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = RSO_PWM_RESOLUTION_HZ,
        .period_ticks = PWM_PERIOD_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &timer), TAG, "mcpwm timer");
    const gpio_num_t pins[RSO_WHEEL_COUNT] = {pwm_l, pwm_r};
    for (int w = 0; w < RSO_WHEEL_COUNT; ++w) {
        mcpwm_oper_handle_t oper = NULL;
        const mcpwm_operator_config_t oper_cfg = {.group_id = 0};
        ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &oper), TAG, "operator");
        ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper, timer), TAG, "connect");
        const mcpwm_comparator_config_t cmpr_cfg = {.flags.update_cmp_on_tez = true};
        ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper, &cmpr_cfg, &s_ctx.cmpr[w]), TAG, "cmpr");
        ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(s_ctx.cmpr[w], 0), TAG, "cmp 0");
        mcpwm_gen_handle_t gen = NULL;
        const mcpwm_generator_config_t gen_cfg = {.gen_gpio_num = pins[w]};
        ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &gen_cfg, &gen), TAG, "generator");
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_timer_event(
                gen, MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                                  MCPWM_GEN_ACTION_HIGH)),
            TAG, "gen timer action");
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_compare_event(
                gen, MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_ctx.cmpr[w],
                                                    MCPWM_GEN_ACTION_LOW)),
            TAG, "gen compare action");
    }
    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer), TAG, "timer enable");
    return mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP);
}

static void hal_motor_set(void *ctx, uint8_t wheel, float duty)
{
    esp32_hal_ctx_t *c = (esp32_hal_ctx_t *)ctx;
    if (wheel >= RSO_WHEEL_COUNT) {
        return;
    }
    if (!isfinite(duty)) {
        duty = 0.0f;
    }
    duty *= (float)c->dir_sign[wheel];
    if (duty > 1.0f) {
        duty = 1.0f;
    } else if (duty < -1.0f) {
        duty = -1.0f;
    }
    const float mag = fabsf(duty);
    uint32_t ticks = (uint32_t)(mag * (float)PWM_PERIOD_TICKS + 0.5f);
    if (ticks >= PWM_PERIOD_TICKS) {
        ticks = PWM_PERIOD_TICKS - 1u; /* stay below the period: compare must fire every cycle */
    }
    (void)gpio_set_level(c->dir_pin[wheel], duty < 0.0f ? 1u : 0u);
    (void)mcpwm_comparator_set_compare_value(c->cmpr[wheel], ticks);
}

static void hal_motor_enable(void *ctx, bool enable)
{
    (void)ctx;
    (void)gpio_set_level(RSO_PIN_DRIVE_EN, enable ? 1u : 0u);
}

/* ---- host link ------------------------------------------------------------------------- */
static size_t hal_tx_write(void *ctx, const uint8_t *data, size_t len)
{
    (void)ctx;
    const int n = uart_tx_chars(RSO_UART, (const char *)data, (uint32_t)len);
    return n > 0 ? (size_t)n : 0u;
}

int rso_esp32_uart_read(uint8_t *buf, int cap, uint32_t timeout_ms)
{
    const int n = uart_read_bytes(RSO_UART, buf, (uint32_t)cap, pdMS_TO_TICKS(timeout_ms));
    return n > 0 ? n : 0;
}

/* ---- optional inputs ------------------------------------------------------------------- */
static bool hal_estop_asserted(void *ctx)
{
    (void)ctx;
    return gpio_get_level(RSO_PIN_ESTOP_MON) != 0; /* open NC chain = asserted */
}

static void hal_watchdog_kick(void *ctx)
{
    (void)ctx;
    (void)esp_task_wdt_reset();
}

static bool hal_battery_mv(void *ctx, uint16_t *mv)
{
    esp32_hal_ctx_t *c = (esp32_hal_ctx_t *)ctx;
    int raw = 0, pin_mv = 0;
    if (c->adc == NULL || c->adc_cali == NULL ||
        adc_oneshot_read(c->adc, RSO_BATTERY_ADC_CHANNEL, &raw) != ESP_OK ||
        adc_cali_raw_to_voltage(c->adc_cali, raw, &pin_mv) != ESP_OK) {
        return false; /* the core fails closed when a threshold is configured */
    }
    const float batt = (float)pin_mv * RSO_BATTERY_DIVIDER_RATIO;
    *mv = batt >= 65535.0f ? 65535u : (uint16_t)batt;
    return true;
}

static void battery_init(void)
{
    const adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = ADC_UNIT_1};
    if (adc_oneshot_new_unit(&unit_cfg, &s_ctx.adc) != ESP_OK) {
        s_ctx.adc = NULL;
        return;
    }
    const adc_oneshot_chan_cfg_t chan_cfg = {.atten = ADC_ATTEN_DB_12,
                                             .bitwidth = ADC_BITWIDTH_DEFAULT};
    if (adc_oneshot_config_channel(s_ctx.adc, RSO_BATTERY_ADC_CHANNEL, &chan_cfg) != ESP_OK) {
        return;
    }
    const adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = RSO_BATTERY_ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_ctx.adc_cali) != ESP_OK) {
        s_ctx.adc_cali = NULL;
        ESP_LOGW(TAG, "ADC calibration unavailable: battery reads as unavailable");
    }
}

/* ---- init ------------------------------------------------------------------------------ */
esp_err_t rso_esp32_hal_init(rso_hal_t *hal)
{
    memset(&s_ctx, 0, sizeof s_ctx);
    memset(hal, 0, sizeof *hal);

    /* Drive enable first, LOW, before anything can produce PWM. */
    const gpio_config_t en_cfg = {
        .pin_bit_mask = 1ULL << RSO_PIN_DRIVE_EN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_set_level(RSO_PIN_DRIVE_EN, 0), TAG, "en level");
    ESP_RETURN_ON_ERROR(gpio_config(&en_cfg), TAG, "en config");
    ESP_RETURN_ON_ERROR(gpio_set_level(RSO_PIN_DRIVE_EN, 0), TAG, "en low");

    const gpio_config_t dir_cfg = {
        .pin_bit_mask = (1ULL << RSO_PIN_DIR_L) | (1ULL << RSO_PIN_DIR_R),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&dir_cfg), TAG, "dir config");
    const gpio_config_t estop_cfg = {
        .pin_bit_mask = 1ULL << RSO_PIN_ESTOP_MON,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&estop_cfg), TAG, "estop config");

    s_ctx.dir_pin[RSO_WHEEL_LEFT] = RSO_PIN_DIR_L;
    s_ctx.dir_pin[RSO_WHEEL_RIGHT] = RSO_PIN_DIR_R;
    s_ctx.dir_sign[RSO_WHEEL_LEFT] = RSO_DIR_SIGN_L;
    s_ctx.dir_sign[RSO_WHEEL_RIGHT] = RSO_DIR_SIGN_R;
    ESP_RETURN_ON_ERROR(pwm_init(RSO_PIN_PWM_L, RSO_PIN_PWM_R), TAG, "pwm");
    ESP_RETURN_ON_ERROR(encoder_init(&s_ctx.pcnt[RSO_WHEEL_LEFT], RSO_PIN_ENC_L_A, RSO_PIN_ENC_L_B),
                        TAG, "encoder L");
    ESP_RETURN_ON_ERROR(
        encoder_init(&s_ctx.pcnt[RSO_WHEEL_RIGHT], RSO_PIN_ENC_R_A, RSO_PIN_ENC_R_B), TAG,
        "encoder R");

    const uart_config_t uart_cfg = {
        .baud_rate = RSO_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    /* No TX ring buffer: uart_tx_chars() writes only what fits in the FIFO (non-blocking). */
    ESP_RETURN_ON_ERROR(uart_driver_install(RSO_UART, RSO_UART_RX_BUF, 0, 0, NULL, 0), TAG,
                        "uart install");
    ESP_RETURN_ON_ERROR(uart_param_config(RSO_UART, &uart_cfg), TAG, "uart config");
    ESP_RETURN_ON_ERROR(uart_set_pin(RSO_UART, RSO_PIN_UART_TX, RSO_PIN_UART_RX, UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE),
                        TAG, "uart pins");
    battery_init();

    hal->ctx = &s_ctx;
    hal->now_us = hal_now_us;
    hal->encoder_raw = hal_encoder_raw;
    hal->motor_set = hal_motor_set;
    hal->motor_enable = hal_motor_enable;
    hal->tx_write = hal_tx_write;
    hal->estop_asserted = hal_estop_asserted;
    hal->hw_watchdog_kick = hal_watchdog_kick;
    hal->battery_mv = hal_battery_mv;
    return ESP_OK;
}
