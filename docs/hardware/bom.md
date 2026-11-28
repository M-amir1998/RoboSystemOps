# Reference hardware (bill of materials)

**Status: PLANNED.** No hardware was bought, assembled or tested in this project. This list states
what the firmware and the robot parameters (`ros_ws/src/rs_description/config/robot.yaml`)
assume. Each item is a requirement, not a validated part choice. Check datasheets before buying.

| Function | Requirement (from code / parameters) | Example class of part |
|---|---|---|
| MCU | ESP32-S3 (dual core; PCNT with 4 units; MCPWM with 2 groups) | ESP32-S3 dev board with USB |
| Motors | 2 brushed DC gearmotors with quadrature encoders. 3200 counts per wheel revolution after x4 decoding. No-load wheel speed ≥ 12 rad/s at the supply voltage | 12 V gearmotor with a Hall encoder |
| Motor driver | 2 channels, PWM + DIR input per channel, 20 kHz PWM, enable/sleep input that coasts both bridges. An **external pull-down on enable** keeps them off through reset. Current limit above motor stall current | dual H-bridge carrier with PH/EN or PWM/DIR mode |
| Wheels | radius 0.075 m, track width 0.36 m (`robot.yaml`) | 150 mm wheels |
| Caster | 1 passive caster at the rear | ball caster |
| LiDAR | 2D, 360 samples per revolution, 10 Hz, 0.12–10 m, mounted at x = 0.18 m, z = 0.28 m | 2D 360° scanner with a ROS 2 driver |
| IMU | gyro z, mounted at the base_link origin (z = 0.10 m) | 6-axis IMU |
| Host computer | Ubuntu 24.04 + ROS 2 Jazzy; USB-UART to the MCU at 921600 baud | small x86 or ARM64 computer |
| E-stop | latching mushroom button. The NC contact **cuts motor power in hardware** (contactor or driver power), plus a second NC contact to the MCU monitor input | — |
| Battery | 3S Li-ion/LiPo pack or similar, fused. Resistor divider to ADC1 (ratio in `board_config.h`) | — |
| Power | separate fused rails for the motors and the logic, common ground | — |

## Safety notes

- The firmware's stop paths are software functions. They are not certified safety functions. A
  real robot needs a hardware E-stop that removes motor power without depending on the MCU or the
  host.
- The motor-driver enable line must default to "disabled" through power-up, reset and a watchdog
  panic. Use an external pull-down, and verify it with an oscilloscope during bring-up.
