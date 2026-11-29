/* RoboSystemOps ESP32-S3 firmware entry point.
 * Status: IMPLEMENTED_NOT_RUN - never compiled, flashed or run. Never flash a robot whose wheels
 * can touch the ground; follow docs/hardware/bringup.md (wheels off the ground, E-stop wired).
 *
 * Tasks (threading contract of firmware.h: rso_fw_rx() and rso_fw_step() never run concurrently):
 *  - rx task (core 0): UART bytes -> bounded stream buffer; overflow drops bytes (counted). A
 *    dropped byte corrupts at most the frames around it; CRC-32C rejects them.
 *  - control task (core 1, high priority, 200 Hz): drains the stream buffer into rso_fw_rx(),
 *    then rso_fw_step() (faults, state machine, wheel loops, telemetry). It is subscribed to the
 *    task watchdog; rso_fw_step() kicks it through the HAL, so a stalled loop panics and resets
 *    the chip, and the external pull-down keeps the bridge disabled through the reset. */
#include <stdint.h>

#include "board_config.h"
#include "esp32_hal.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "rso_fw/firmware.h"
#include "rso_fw/robot_params.h"

static const char *TAG = "rso_main";

#define RX_STREAM_BYTES 2048u
#define RX_CHUNK 256
#define RX_CHUNKS_PER_STEP 4 /* bounded work per control period */
#define CONTROL_PERIOD_MS (RSO_P_CONTROL_PERIOD_US / 1000u)

static rso_fw_t s_fw;
static rso_hal_t s_hal;
static StreamBufferHandle_t s_rx;
static volatile uint32_t s_rx_dropped;

static void rx_task(void *arg)
{
    (void)arg;
    uint8_t buf[RX_CHUNK];
    for (;;) {
        const int n = rso_esp32_uart_read(buf, (int)sizeof buf, 20);
        if (n > 0) {
            const size_t sent = xStreamBufferSend(s_rx, buf, (size_t)n, 0);
            if (sent < (size_t)n) {
                s_rx_dropped += (uint32_t)((size_t)n - sent);
            }
        }
    }
}

static void control_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    uint8_t buf[RX_CHUNK];
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        for (int i = 0; i < RX_CHUNKS_PER_STEP; ++i) {
            const size_t n = xStreamBufferReceive(s_rx, buf, sizeof buf, 0);
            if (n == 0) {
                break;
            }
            rso_fw_rx(&s_fw, buf, n);
        }
        rso_fw_step(&s_fw);
        /* Overruns are measured by the core (loop gap -> fault while driving); no catch-up. */
        if (xTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS)) == pdFALSE) {
            last = xTaskGetTickCount();
        }
    }
}

void app_main(void)
{
    const esp_err_t err = rso_esp32_hal_init(&s_hal);
    if (err != ESP_OK) {
        /* The enable line was configured LOW first (or never driven); stay passive. */
        ESP_LOGE(TAG, "HAL init failed (%s): drive stays disabled, control not started",
                 esp_err_to_name(err));
        return;
    }
    rso_fw_config_t cfg;
    rso_fw_default_config(&cfg);
    cfg.boot_id = esp_random();
    cfg.battery_min_mv = RSO_BATTERY_MIN_MV;
    if (!rso_fw_init(&s_fw, &s_hal, &cfg)) {
        /* CONFIG_INVALID is latched with the drive disabled; keep stepping so it is reported. */
        ESP_LOGE(TAG, "firmware config invalid: fault latched");
    }
    s_rx = xStreamBufferCreate(RX_STREAM_BYTES, 1);
    if (s_rx == NULL) {
        ESP_LOGE(TAG, "no memory for the RX stream buffer: control not started");
        return;
    }
    xTaskCreatePinnedToCore(rx_task, "rso_rx", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(control_task, "rso_ctrl", 8192, NULL, configMAX_PRIORITIES - 2, NULL,
                            1);
    ESP_LOGI(TAG, "firmware started: boot_id 0x%08lx, control period %u ms",
             (unsigned long)cfg.boot_id, (unsigned)CONTROL_PERIOD_MS);
}
