/* ESP32-S3 implementation of the firmware HAL (firmware/hal/include/rso_hal/hal.h).
 * Status: IMPLEMENTED_NOT_RUN (never compiled or run on hardware). */
#ifndef RSO_ESP32_HAL_H
#define RSO_ESP32_HAL_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "rso_hal/hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Configures encoders, PWM, driver enable (left DISABLED), E-stop monitor, UART and battery ADC.
 * On any error the drive stays disabled and the error is returned. */
esp_err_t rso_esp32_hal_init(rso_hal_t *hal);

/* Bounded, non-blocking read of host bytes (RX task). Returns the number of bytes read. */
int rso_esp32_uart_read(uint8_t *buf, int cap, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* RSO_ESP32_HAL_H */
