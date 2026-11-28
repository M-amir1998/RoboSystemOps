# ESP32-S3 firmware target

**Status: IMPLEMENTED_NOT_RUN.** These sources have never been compiled, flashed or run: no
ESP-IDF toolchain was installed on the development host. They are written against the ESP-IDF
v6.1.1 documentation (new-style drivers only; the legacy `driver/pcnt.h` and `driver/mcpwm.h`
were removed in v6.0) and the ESP-IDF pcnt rotary-encoder and mcpwm bdc-speed-control examples.

| File | Role |
|---|---|
| `main/esp32_hal.c` | `rso_hal_t` on PCNT (x4 quadrature, overflow accumulation), MCPWM (20 kHz PWM + DIR), shared driver enable, E-stop monitor input, UART1, battery ADC |
| `main/app_main.c` | RX task (UART -> bounded stream buffer), 200 Hz control task (`rso_fw_rx` + `rso_fw_step`) subscribed to the task watchdog |
| `main/board_config.h` | **placeholder** pin map and electrical assumptions; check every value against the real board |
| `sdkconfig.defaults` | 1 kHz tick, task watchdog with panic (1 s), console on USB-Serial-JTAG |

The firmware core and the wire protocol are compiled from `firmware/core` and `protocol`. This is
the same C11 code the host tests, the host SIL and the ROS SIL backend run.

## Build (once ESP-IDF v6.1.1 is installed)

```bash
cd firmware/esp32
idf.py set-target esp32s3
idf.py build
```

Do not flash as part of any automated job. Flashing and the first power-up follow
`docs/hardware/bringup.md`: wheels off the ground, hardware E-stop wired to cut motor power, current
limited supply.

## Known gaps

- Not compiled: API names, struct fields and Kconfig symbols may need fixes on the first build.
- The PCNT count with `accum_count` is an `int`. It is cast to a wrapping 16-bit count, so the
  core's wrap-safe accumulation stays valid. The cast has not been tested on hardware.
- `uart_tx_chars()` writes only what fits in the 128-byte TX FIFO. The core's TX queue keeps the
  remainder. Throughput at 921600 baud has not been measured.
- A battery check is configured only after the divider is measured (`RSO_BATTERY_MIN_MV`).
- No hardware-in-the-loop test exists.
