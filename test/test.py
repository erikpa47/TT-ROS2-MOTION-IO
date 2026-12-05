# SPDX-License-Identifier: Apache-2.0
"""Cocotb smoke and SPI register-interface tests."""
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


BASE_ESTOP_HIGH = 0x08
CS_HIGH = 0x02
SCLK_HIGH = 0x01


async def reset_dut(dut):
    dut.ena.value = 1
    # CS_N=1, ESTOP_N=1, encoders and MOSI low.
    dut.ui_in.value = BASE_ESTOP_HIGH | CS_HIGH
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 8)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 8)


async def send_spi_bit(dut, bit):
    low = BASE_ESTOP_HIGH | ((bit & 1) << 2)
    dut.ui_in.value = low
    await ClockCycles(dut.clk, 12)
    dut.ui_in.value = low | SCLK_HIGH
    await ClockCycles(dut.clk, 12)
    dut.ui_in.value = low
    await ClockCycles(dut.clk, 12)


async def spi_write(dut, address, value):
    dut.ui_in.value = BASE_ESTOP_HIGH  # CS_N low, SCLK low
    await ClockCycles(dut.clk, 12)
    for byte in (address & 0x7F, value & 0xFF):
        for shift in range(7, -1, -1):
            await send_spi_bit(dut, (byte >> shift) & 1)
    dut.ui_in.value = BASE_ESTOP_HIGH | CS_HIGH
    await ClockCycles(dut.clk, 12)


async def spi_read(dut, address):
    dut.ui_in.value = BASE_ESTOP_HIGH
    await ClockCycles(dut.clk, 12)
    command = 0x80 | (address & 0x7F)
    for shift in range(7, -1, -1):
        await send_spi_bit(dut, (command >> shift) & 1)

    value = 0
    for _ in range(8):
        # MISO is valid during the low phase before the next rising edge.
        value = (value << 1) | (int(dut.uo_out.value) & 1)
        await send_spi_bit(dut, 0)

    dut.ui_in.value = BASE_ESTOP_HIGH | CS_HIGH
    await ClockCycles(dut.clk, 12)
    return value


@cocotb.test()
async def reset_and_estop_are_safe(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    assert int(dut.uo_out.value) & 0xFE == 0

    # Assert E-stop low. It must gate all motor-side outputs.
    dut.ui_in.value = CS_HIGH
    await ClockCycles(dut.clk, 4)
    assert (int(dut.uo_out.value) & 0xFE) == 0


@cocotb.test()
async def gpio_defaults_to_input(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    assert int(dut.uio_oe.value) == 0


@cocotb.test()
async def ena_low_disables_driver_and_releases_gpio(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    dut.ena.value = 0
    await ClockCycles(dut.clk, 3)
    assert (int(dut.uo_out.value) >> 7) & 1 == 0
    assert int(dut.uio_oe.value) == 0


@cocotb.test()
async def spi_reads_device_id_and_version(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    device_id = await spi_read(dut, 0x00)
    version = await spi_read(dut, 0x01)
    assert device_id == 0xA7, f"DEVICE_ID expected 0xA7, got 0x{device_id:02X}"
    assert version == 0x01, f"VERSION expected 0x01, got 0x{version:02X}"


@cocotb.test()
async def spi_write_then_read_pwm_register(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    await spi_write(dut, 0x10, 0x5A)
    result = await spi_read(dut, 0x10)
    assert result == 0x5A, f"PWM_LEFT expected 0x5A, got 0x{result:02X}"
