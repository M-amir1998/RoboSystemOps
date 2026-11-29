# Hardware bring-up checklist

**Status: PLANNED, never executed.** Use this procedure for the first power-up of the ESP32-S3
target (`firmware/esp32`). Never run it from automation. Stop at the first unexpected result.

## 0. Preconditions

- Robot on blocks: **both drive wheels off the ground**, clear of hands and cables.
- Hardware E-stop wired to cut motor power. Test it with the motors unpowered: pressing it opens
  the motor supply.
- Current-limited bench supply for the first runs, set at or below the motor driver's rated
  current.
- `board_config.h` pin map checked against the schematic. The enable pull-down is fitted.

## 1. Logic only (motor supply disconnected)

1. Build with ESP-IDF v6.1.1: `idf.py set-target esp32s3 && idf.py build`. Record the IDF version.
2. Flash by hand and open the console (USB-Serial-JTAG). Expect `firmware started: boot_id ...`.
3. Measure the enable pin: low at boot, low after a reset, low after a forced panic (task
   watchdog).
4. Turn each wheel by hand. Telemetry tick counts must change sign consistently: forward rotation
   gives positive counts on both wheels (convention in `docs/architecture/frames_and_units.md`).
   If one is wrong, fix `RSO_DIR_SIGN_*` and the encoder channel order.
5. Host link: **the ROS serial hardware backend is not implemented yet**
   (`docs/development/NEXT_STEPS.md`). Until it exists, use a protocol test tool built from
   `protocol/` to send HELLO and read TELEMETRY.
6. Press the E-stop: the monitor input must report asserted, and the firmware must latch ESTOP.

## 2. Motors powered, wheels in the air

1. ARM, then command 0.5 rad/s on one wheel. Check the direction, then the other wheel.
2. Stop sending commands: the firmware watchdog must stop both wheels within the command
   timeout, and the state must report the latched fault.
3. Pull the USB/UART cable while a wheel spins: the wheels must stop and the fault latches.
4. Press the E-stop while the wheels spin: power is cut in hardware, and the firmware reports ESTOP.
5. Stall a wheel by hand (low duty only): the stall fault must latch and the drive must disable.
6. Record step responses and compare them with `docs/firmware/wheel_control.md`. Re-tune before
   running on the floor.

## 3. Floor (only after 1 and 2 pass)

Use low speed limits (`limits` in `robot.yaml`, for example 0.2 m/s), an open area, and a person
at the E-stop. Repeat the watchdog and E-stop checks on the floor before any navigation.
