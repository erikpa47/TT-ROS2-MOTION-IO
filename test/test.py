# SPDX-License-Identifier: Apache-2.0
"""Initial Cocotb smoke tests for TT-ROS2-MOTION-IO."""
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


async def reset_dut(dut):
    dut.ena.value = 1
    # CS_N=1, ESTOP_N=1; all encoder phases low.
    dut.ui_in.value = 0x0A
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)


@cocotb.test()
async def reset_and_estop_are_safe(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    # PWM, direction, and driver-enable must be low after reset.
    assert int(dut.uo_out.value) & 0xFE == 0

    # Assert E-stop low while keeping CS_N high.
    dut.ui_in.value = 0x02
    await ClockCycles(dut.clk, 6)
    assert (int(dut.uo_out.value) & 0xFE) == 0


@cocotb.test()
async def gpio_defaults_to_input(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    assert int(dut.uio_oe.value) == 0


@cocotb.test()
async def ena_low_releases_gpio_and_disables_driver(dut):
    cocotb.start_soon(Clock(dut.clk, 100, unit="ns").start())
    await reset_dut(dut)
    dut.ena.value = 0
    await ClockCycles(dut.clk, 3)
    assert (int(dut.uo_out.value) >> 7) & 1 == 0
    assert int(dut.uio_oe.value) == 0
