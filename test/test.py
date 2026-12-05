# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer


CLK_PER_BIT = 10


async def send_uart_byte(dut, value):
    """Send one UART 8N1 byte at the testbench's configured baud rate."""
    dut.ui_in.value = 0b10  # UART_RX start bit low, ESTOP_N high
    await ClockCycles(dut.clk, CLK_PER_BIT)

    for bit in range(8):
        level = (value >> bit) & 1
        dut.ui_in.value = 0b10 | level
        await ClockCycles(dut.clk, CLK_PER_BIT)

    dut.ui_in.value = 0b11  # stop bit and idle
    await ClockCycles(dut.clk, CLK_PER_BIT)


async def send_command(dut, speed_a, speed_b, corrupt_checksum=False):
    checksum = 0xA5 ^ speed_a ^ speed_b
    if corrupt_checksum:
        checksum ^= 0x01

    for value in (0xA5, speed_a, speed_b, checksum):
        await send_uart_byte(dut, value)

    await ClockCycles(dut.clk, 4)


async def set_encoder_states(dut, state_a, state_b):
    """Drive both encoders; state format is {phase_B, phase_A}."""
    pins = (
        ((state_a & 0x1) << 4)
        | (((state_a >> 1) & 0x1) << 5)
        | ((state_b & 0x1) << 6)
        | (((state_b >> 1) & 0x1) << 7)
    )
    dut.uio_in.value = pins
    await ClockCycles(dut.clk, 4)


async def wait_uart_start(dut):
    """Wait for the UART TX line to go low, polling the complete output bus."""
    for _ in range(20000):
        if (int(dut.uo_out.value) & 0x01) == 0:
            return
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
    raise AssertionError("Timed out waiting for UART telemetry")


async def read_uart_byte(dut):
    """Receive one UART 8N1 byte from uo_out[0]."""
    await wait_uart_start(dut)
    await ClockCycles(dut.clk, CLK_PER_BIT // 2)
    await Timer(1, unit="ns")

    assert (int(dut.uo_out.value) & 0x01) == 0, "UART start bit was not low"

    value = 0
    for bit in range(8):
        await ClockCycles(dut.clk, CLK_PER_BIT)
        await Timer(1, unit="ns")
        value |= ((int(dut.uo_out.value) & 0x01) << bit)

    await ClockCycles(dut.clk, CLK_PER_BIT)
    await Timer(1, unit="ns")
    assert (int(dut.uo_out.value) & 0x01) == 1, "UART stop bit was not high"
    return value


@cocotb.test()
async def test_ros2_motion_io(dut):
    dut.clk.value = 0
    dut.rst_n.value = 0
    dut.ena.value = 1
    dut.ui_in.value = 0b11  # UART_RX idle high, ESTOP_N inactive
    dut.uio_in.value = 0

    clock = Clock(dut.clk, 1000, unit="ns")  # 1 MHz test clock
    cocotb.start_soon(clock.start())

    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)

    # Motor A: forward 64; motor B: reverse 64.
    await send_command(dut, 0x40, 0xC0)
    status = int(dut.uo_out.value)
    assert ((status >> 1) & 1) == 1, "Valid command was not accepted"
    assert ((status >> 2) & 1) == 0, "Watchdog should be cleared"
    assert ((status >> 4) & 1) == 1, "Motor outputs should be enabled"

    assert int(dut.uio_oe.value) == 0x0F, "Only uio[3:0] should be outputs"
    motor_pins = int(dut.uio_out.value)
    assert ((motor_pins >> 1) & 1) == 0, "Motor A should be forward"
    assert ((motor_pins >> 3) & 1) == 1, "Motor B should be reverse"

    # Emergency stop must immediately disable both motors.
    dut.ui_in.value = 0b01  # UART_RX high, ESTOP_N low
    await ClockCycles(dut.clk, 2)
    status = int(dut.uo_out.value)
    assert ((status >> 3) & 1) == 1, "ESTOP_ACTIVE should be asserted"
    assert ((status >> 4) & 1) == 0, "Motor enable must be low during ESTOP"
    assert (int(dut.uio_out.value) & 0x0F) == 0, "Motor outputs must be low during ESTOP"

    dut.ui_in.value = 0b11
    await ClockCycles(dut.clk, 2)
    assert ((int(dut.uo_out.value) >> 4) & 1) == 0, "Motors must remain stopped after ESTOP release"

    # A fresh valid command is required to clear the emergency-stop latch.
    await send_command(dut, 0x40, 0xC0)
    assert ((int(dut.uo_out.value) >> 4) & 1) == 1, "A new valid command should re-enable the motors"

    # Encoder A positive sequence gives +4; encoder B reverse sequence gives -4.
    await set_encoder_states(dut, 0, 0)
    for state in (1, 3, 2, 0):
        await set_encoder_states(dut, state, 0)
    for state in (2, 3, 1, 0):
        await set_encoder_states(dut, 0, state)

    # First telemetry frame is sent after 10 ms in this accelerated test.
    frame = [await read_uart_byte(dut) for _ in range(10)]
    assert frame[0] == 0x5A, f"Wrong telemetry header: 0x{frame[0]:02X}"

    expected_checksum = 0
    for byte in frame[:9]:
        expected_checksum ^= byte
    assert frame[9] == expected_checksum, "Telemetry checksum mismatch"

    encoder_a = int.from_bytes(bytes(frame[1:5]), byteorder="big", signed=True)
    encoder_b = int.from_bytes(bytes(frame[5:9]), byteorder="big", signed=True)
    assert encoder_a == 4, f"Encoder A expected +4, got {encoder_a}"
    assert encoder_b == -4, f"Encoder B expected -4, got {encoder_b}"

    # No command refresh: watchdog stops motor outputs.
    await ClockCycles(dut.clk, 22000)
    status = int(dut.uo_out.value)
    assert ((status >> 2) & 1) == 1, "Watchdog did not expire"
    assert ((status >> 4) & 1) == 0, "Watchdog must disable the motors"

    # A bad checksum is rejected and reported.
    await send_command(dut, 0x20, 0x10, corrupt_checksum=True)
    status = int(dut.uo_out.value)
    assert ((status >> 6) & 1) == 1, "Invalid checksum was not reported"
    assert ((status >> 4) & 1) == 0, "Invalid command must not re-enable motors"
