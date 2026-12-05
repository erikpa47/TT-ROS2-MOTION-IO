# TT-ROS2-MOTION-IO

### ROS 2 Motion and Peripheral I/O Coprocessor | Tiny Tapeout | GF180MCU

![GDS](../../workflows/gds/badge.svg)
![Documentation](../../workflows/docs/badge.svg)
![Tests](../../workflows/test/badge.svg)
![FPGA](../../workflows/fpga/badge.svg)

TT-ROS2-MOTION-IO is a hardware coprocessor for a robotics computer running ROS 2. ROS 2 runs on the host (Raspberry Pi or NVIDIA Jetson); the ASIC provides low-level motion and peripheral functions over SPI.

## V1 functions

- SPI Mode 0, two-byte register transactions.
- Two 8-bit PWM channels.
- Four H-bridge direction logic outputs (IN1/IN2 per motor).
- Two quadrature encoder inputs with signed 16-bit counters.
- Eight bidirectional GPIO pins.
- Active-low emergency stop and shared motor-driver enable.

## Repository structure

- `src/project.v`: complete first-pass top-level Verilog circuit.
- `info.yaml`: Tiny Tapeout metadata and 24-pin assignment.
- `docs/info.md`: circuit datasheet, operation, pinout and register map.
- `test/`: Cocotb tests, testbench and simulation configuration.
- `host/ros2/`: installable ROS 2 Python package, SPI driver, launch file and robot parameters.

## ROS 2 host driver

The host driver is in [`host/ros2/`](host/ros2/README.md). It subscribes to `cmd_vel`, writes SPI motor registers, and publishes `joint_states` and `odom` from encoder feedback. See the host package README for installation and platform notes.

## User pin summary

| Bus | Signals |
|---|---|
| ui_in[7:0] | SPI_SCLK, SPI_CS_N, SPI_MOSI, ESTOP_N, ENC_L_A/B, ENC_R_A/B |
| uo_out[7:0] | SPI_MISO, PWM_L, L_IN1, L_IN2, PWM_R, R_IN1, R_IN2, DRIVER_EN |
| uio[7:0] | GPIO0–GPIO7 |

The dedicated Tiny Tapeout clk, rst_n and ena signals are separate from the user pin buses.

## Initial design targets

| Parameter | V1 target |
|---|---:|
| System clock | 10 MHz |
| SPI mode | 0 |
| SPI SCLK | 500 kHz initial target; verify timing |
| PWM resolution | 8 bits |
| PWM frequency | clk/256 (39.06 kHz at 10 MHz) |
| Encoder counters | signed 16-bit modulo |

These are design targets, not characterized silicon specifications.

## Safety

ASIC pins are logic-level outputs only. An external dual H-bridge is required; motors must never connect directly to Tiny Tapeout pads. E-stop gating does not replace an independent physical motor-power safety interlock.

## Development status

- [x] Initial architecture and pinout.
- [x] Initial Verilog integration and register map.
- [ ] Review and complete Cocotb verification.
- [ ] GF180MCU synthesis, timing and area assessment.
- [ ] Raspberry Pi and Jetson SPI driver validation.
- [ ] ROS 2 differential-drive integration.
- [ ] Final GDS review and Tiny Tapeout submission.

## Run simulations

```bash
cd test
make clean
make
```

## License

Apache-2.0. See [LICENSE](LICENSE).
