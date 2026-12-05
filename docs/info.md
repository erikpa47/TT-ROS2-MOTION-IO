## How it works

TT-ROS2-MOTION-IO is a digital motion interface for a ROS 2 robot controller. A Jetson Nano, Raspberry Pi or other host sends speed commands over UART. The ASIC generates PWM and direction signals for two external motor drivers and reads two quadrature encoders.

The design uses the 50 MHz Tiny Tapeout clock and a UART link configured for 115200 baud, 8 data bits, no parity and 1 stop bit (8N1).

### Motor command protocol

The host transmits a four-byte frame:

| Byte | Value | Description |
|---|---|---|
| 0 | 0xA5 | Frame header |
| 1 | speed A | Signed 8-bit two's-complement speed |
| 2 | speed B | Signed 8-bit two's-complement speed |
| 3 | checksum | 0xA5 XOR speed A XOR speed B |

The signed speed range is -128 to +127. Positive values command forward rotation; negative values command reverse rotation. The magnitude controls PWM duty cycle. Zero stops the corresponding motor.

The ASIC accepts a command only if the checksum is correct. The host should refresh the command at least every 500 ms. If no valid frame is received within 500 ms, the watchdog disables both motor outputs.

### Encoder feedback protocol

Every 100 ms, the ASIC transmits a ten-byte telemetry frame:

| Byte | Value | Description |
|---|---|---|
| 0 | 0x5A | Telemetry header |
| 1–4 | Encoder A count | Signed 32-bit count, big-endian |
| 5–8 | Encoder B count | Signed 32-bit count, big-endian |
| 9 | checksum | XOR of bytes 0 through 8 |

Encoder counts use signed two's-complement representation. The positive quadrature sequence is 00 → 01 → 11 → 10 → 00. The reverse sequence decrements the count. Each valid state transition changes the count by one.

### Motor PWM

Both PWM outputs use an 8-bit duty cycle. The default PWM frequency is approximately 19.53 kHz (50 MHz clock divided by a prescaler of 10 and a 256-count PWM period).

The direction output is low for forward commands and high for reverse commands.

### Safety

The ESTOP_N input is active-low. Pull it high for normal operation; pulling it low immediately disables both PWM outputs and direction outputs. The emergency-stop event is latched: after releasing ESTOP_N, the host must send a new valid command before the motors can run again. The watchdog also disables the motor outputs when command frames stop arriving.

The ASIC produces logic-level control signals only. Connect the PWM and direction pins to suitable external H-bridge or motor-driver circuitry. Do not connect motors directly to Tiny Tapeout pins.

## How to test

The testbench instantiates tt_um_erikpa47_ros2_motion_io and checks the UART command parser, motor direction outputs, emergency stop, quadrature encoder counting, telemetry packet and watchdog behavior.

For a board-level test, connect the host UART TX to ui[0], host UART RX to uo[0], and a common ground. Connect ESTOP_N to a pull-up or a normally-closed emergency-stop circuit. Connect the four encoder signals to uio[4:7] and the motor-driver inputs to uio[0:3].

## External hardware

- Host computer running a ROS 2 UART node (for example, Jetson Nano or Raspberry Pi).
- Two external H-bridge or motor-driver channels.
- Two quadrature encoders.
- Emergency-stop switch or logic input with a pull-up.
- Suitable power supplies and common ground for the host, ASIC interface and motor drivers.
