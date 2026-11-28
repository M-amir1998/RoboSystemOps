/* Board wiring for the RoboSystemOps ESP32-S3 controller. PLACEHOLDER pin map: every value must
 * be checked against the actual board and driver before power is applied
 * (docs/hardware/bringup.md). Driver topology: one PWM + DIR input per wheel, one shared
 * active-high enable (driver sleep / enable) with an EXTERNAL PULL-DOWN so the bridges stay
 * disabled during reset and boot. */
#ifndef RSO_BOARD_CONFIG_H
#define RSO_BOARD_CONFIG_H

#include "driver/gpio.h"
#include "driver/uart.h"

/* Quadrature encoders (PCNT, x4 decoding; RSO_P_COUNTS_PER_WHEEL_REV must match). */
#define RSO_PIN_ENC_L_A GPIO_NUM_4
#define RSO_PIN_ENC_L_B GPIO_NUM_5
#define RSO_PIN_ENC_R_A GPIO_NUM_6
#define RSO_PIN_ENC_R_B GPIO_NUM_7
#define RSO_ENC_GLITCH_NS 1000

/* Motor driver (MCPWM group 0). */
#define RSO_PIN_PWM_L GPIO_NUM_15
#define RSO_PIN_DIR_L GPIO_NUM_16
#define RSO_PIN_PWM_R GPIO_NUM_17
#define RSO_PIN_DIR_R GPIO_NUM_18
#define RSO_PIN_DRIVE_EN GPIO_NUM_8
#define RSO_PWM_RESOLUTION_HZ 10000000u /* 10 MHz timer tick */
#define RSO_PWM_FREQ_HZ 20000u          /* 20 kHz: above audible range */
/* Set to -1 to invert a wheel's DIR polarity after the bench direction check. */
#define RSO_DIR_SIGN_L 1
#define RSO_DIR_SIGN_R 1

/* Monitoring input of the E-stop chain (NC contact to GND, internal pull-up): a pressed button
 * or a broken wire reads HIGH = asserted. The E-stop itself must remove motor power in hardware;
 * this input only lets the firmware latch ESTOP and report it. */
#define RSO_PIN_ESTOP_MON GPIO_NUM_9

/* Host link (UART1 to the host computer's USB-UART adapter). */
#define RSO_UART UART_NUM_1
#define RSO_PIN_UART_TX GPIO_NUM_43
#define RSO_PIN_UART_RX GPIO_NUM_44
#define RSO_UART_BAUD 921600
#define RSO_UART_RX_BUF 2048

/* Battery sense: ADC1 channel behind a resistor divider. Ratio = (R_top + R_bottom) / R_bottom.
 * RSO_BATTERY_MIN_MV = 0 disables the check; set it (e.g. 10500 for a 3S pack) once the divider
 * has been measured, because the firmware fails closed when the reading is unavailable. */
#define RSO_BATTERY_ADC_CHANNEL ADC_CHANNEL_0 /* GPIO1 on ESP32-S3 */
#define RSO_BATTERY_DIVIDER_RATIO 11.0f
#define RSO_BATTERY_MIN_MV 0u

#endif /* RSO_BOARD_CONFIG_H */
