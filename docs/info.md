## How it works

TT-ROS2-MOTION-IO is a compact digital motion and peripheral-I/O coprocessor for a robotics computer running ROS 2. The Raspberry Pi or NVIDIA Jetson executes ROS 2 and acts as the SPI master. The ASIC is a hardware peripheral; it does not execute ROS 2.

The circuit integrates an SPI register interface, two 8-bit PWM channels, two quadrature encoder counters, eight bidirectional GPIO pins, and emergency-stop motor-output gating.

### Top-level architecture

```text
Raspberry Pi / NVIDIA Jetson (ROS 2)
                 |
             SPI master
       SCLK / CS_N / MOSI / MISO
                 |
       +---------v------------+
       |   TT-ROS2-MOTION-IO   |
       | SPI slave + registers|
       |      |       |       |
       |   dual PWM  GPIO     |
       |      |               |
       | encoder counters     |
       | E-stop / safety gate |
       +---+-------------+----+
           |             ^
       H-bridge       encoder A/B
           |
       Motors
```

### SPI interface

- SPI mode 0 (CPOL=0, CPHA=0), MSB first, chip select active low.
- One transaction is 16 SCLK rising edges: command byte followed by data byte.
- Command bit 7: 1=read, 0=write; bits [6:0] select the register.
- Writes are committed at the end of a complete 16-bit frame, when CS_N returns high.
- During reads, the addressed register is shifted out on MISO during the second byte. The first response byte is undefined.

The external SCLK is oversampled using the Tiny Tapeout system clock. The initial design target is a 10 MHz system clock and 500 kHz SPI clock. The actual maximum SCLK must be established by simulation and timing analysis; do not treat this initial target as characterized silicon performance.

### Motor PWM and H-bridge signals

The chip provides two independent 8-bit PWM duty registers and four H-bridge direction inputs:

- Left motor: PWM_L, L_IN1, L_IN2.
- Right motor: PWM_R, R_IN1, R_IN2.
- DRIVER_EN is a shared active-high enable.

A free-running 8-bit counter produces PWM at f_clk/256 (approximately 39.06 kHz at 10 MHz). A motor driver must be chosen to accept this interface and the required logic voltage. The ASIC cannot drive motors directly.

CONTROL[0] and MOTOR_ENABLE[0] must both be set before DRIVER_EN can assert. E-stop overrides the motor enable and gates all motor outputs low.

### Quadrature encoders

ENC_L_A/B and ENC_R_A/B are synchronized into the system clock domain. Each decoder counts adjacent Gray-code transitions up or down in a signed 16-bit modulo counter. Invalid two-bit transitions are ignored. Reading an encoder low byte captures a 16-bit snapshot for a coherent subsequent high-byte read.

### Bidirectional GPIO

GPIO_DIR selects the direction of each uio pad: 0=input/released; 1=ASIC output. GPIO_DATA stores the output level and GPIO_INPUT returns synchronized input levels. Tiny Tapeout uio_oe is active high (1=drive, 0=input). External devices must not drive pins configured as outputs.

### Emergency stop and reset

ESTOP_N is active low. An asserted stop disables the two PWM outputs, direction outputs and DRIVER_EN. Reset defaults keep motor control disabled, PWM duty at zero, GPIO direction as input and GPIO output data at zero.

The E-stop logic is not a certified safety system. A real robot requires an independent physical motor-power interlock. Provide an external pull-up and verify the GF180MCU pad voltage and electrical limits before connecting hardware.

## Pinout

### Dedicated inputs

| Pin | Signal | Function |
|---|---|---|
| ui[0] | SPI_SCLK | SPI clock |
| ui[1] | SPI_CS_N | SPI chip select, active low |
| ui[2] | SPI_MOSI | SPI data from host |
| ui[3] | ESTOP_N | Emergency stop, active low |
| ui[4] | ENC_L_A | Left encoder phase A |
| ui[5] | ENC_L_B | Left encoder phase B |
| ui[6] | ENC_R_A | Right encoder phase A |
| ui[7] | ENC_R_B | Right encoder phase B |

### Dedicated outputs

| Pin | Signal | Function |
|---|---|---|
| uo[0] | SPI_MISO | SPI data to host |
| uo[1] | PWM_L | Left motor PWM |
| uo[2] | L_IN1 | Left H-bridge input 1 |
| uo[3] | L_IN2 | Left H-bridge input 2 |
| uo[4] | PWM_R | Right motor PWM |
| uo[5] | R_IN1 | Right H-bridge input 1 |
| uo[6] | R_IN2 | Right H-bridge input 2 |
| uo[7] | DRIVER_EN | Shared driver enable, active high |

### Bidirectional pins

| Pin | Signal | Function |
|---|---|---|
| uio[0] | GPIO0 | Configurable GPIO |
| uio[1] | GPIO1 | Configurable GPIO |
| uio[2] | GPIO2 | Configurable GPIO |
| uio[3] | GPIO3 | Configurable GPIO |
| uio[4] | GPIO4 | Configurable GPIO |
| uio[5] | GPIO5 | Configurable GPIO |
| uio[6] | GPIO6 | Configurable GPIO |
| uio[7] | GPIO7 | Configurable GPIO |

The Tiny Tapeout clk, rst_n and ena ports are dedicated framework signals and do not consume any of these 24 user pins.

## SPI register map

All registers are 8 bits. Unlisted addresses read as zero; writes to reserved or read-only registers are ignored.

| Address | Register | Access | Description |
|---|---|---|---|
| 0x00 | DEVICE_ID | R | Constant 0xA7 |
| 0x01 | VERSION | R | Constant 0x01 |
| 0x02 | CONTROL | R/W | Bit 0 is the first motor-enable key |
| 0x03 | STATUS | R | Bit 0 E-stop active; bit 1 motor-enable register bit; bit 2 sticky SPI frame error (cleared by reset) |
| 0x04 | INTERRUPT_ENABLE | R | Reserved in V1; reads zero; writes ignored |
| 0x05 | INTERRUPT_STATUS | R | Reserved in V1; reads zero; writes ignored |
| 0x10 | PWM_LEFT | R/W | Left duty, 0–255 |
| 0x11 | PWM_RIGHT | R/W | Right duty, 0–255 |
| 0x12 | MOTOR_DIRECTION | R/W | Bit 0 L_IN1; bit 1 L_IN2; bit 2 R_IN1; bit 3 R_IN2 |
| 0x13 | MOTOR_ENABLE | R/W | Bit 0 is the second motor-enable key |
| 0x20 | ENC_L_LOW | R | Left counter snapshot low byte |
| 0x21 | ENC_L_HIGH | R | Left counter snapshot high byte |
| 0x22 | ENC_R_LOW | R | Right counter snapshot low byte |
| 0x23 | ENC_R_HIGH | R | Right counter snapshot high byte |
| 0x24 | ENC_CONTROL | R/W | Bit 0 clears left counter; bit 1 clears right counter |
| 0x25 | ENC_STATUS | R | Reserved in V1; reads zero |
| 0x30 | GPIO_DATA | R/W | GPIO output latch |
| 0x31 | GPIO_DIR | R/W | Direction mask: 1=output, 0=input |
| 0x32 | GPIO_INPUT | R | Synchronized GPIO input levels |

**Encoder read sequence:** read ENC_L_LOW then ENC_L_HIGH (or right equivalents). The low-byte access captures a coherent counter snapshot. The high-byte access returns the captured upper byte.

## Host-side ROS 2 integration

ROS 2 remains on the host computer. The host driver translates `geometry_msgs/msg/Twist` commands into wheel commands, writes PWM/direction registers over SPI, reads encoder counters, and publishes `sensor_msgs/msg/JointState` and `nav_msgs/msg/Odometry`.

For a differential-drive robot with wheel separation b:

```text
v_left  = v_linear - (omega * b / 2)
v_right = v_linear + (omega * b / 2)
```

Wheel-radius conversion, velocity PID, acceleration limiting and odometry integration are host responsibilities in V1. SPI is independent of the ROS 2 distribution, but the operating-system image and ROS 2 support must be checked separately for each Raspberry Pi or Jetson setup.

## How to test

1. Reset the design and check that motor outputs and GPIO output enables are low.
2. Assert ESTOP_N low and check PWM, direction and DRIVER_EN outputs remain low.
3. Transfer 16-clock SPI frames to read DEVICE_ID and VERSION.
4. Write PWM, CONTROL, MOTOR_ENABLE and MOTOR_DIRECTION registers; verify safe enable gating and PWM duty.
5. Apply legal forward and reverse quadrature sequences to each encoder; read low and high bytes.
6. Configure GPIO_DIR, write GPIO_DATA and read GPIO_INPUT.
7. Check incomplete SPI frames and chip-select boundaries.

Cocotb tests and Tiny Tapeout CI are the executable verification record. Documentation of intended behavior does not by itself establish functional or timing verification.

## External hardware

- Raspberry Pi or NVIDIA Jetson host with SPI master support.
- External dual H-bridge motor driver compatible with two PWM and four direction inputs (for example, TB6612FNG, after checking its voltage/current requirements).
- Two quadrature encoders.
- E-stop pull-up and independent physical motor-power interlock.
- Appropriate decoupling, motor supply, current limiting and level compatibility.

Never connect motors directly to ASIC pads. Check GF180MCU I/O limits and Tiny Tapeout board constraints before physical connection.
