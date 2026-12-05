# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.triggers import Timer


def expected_output(a, b, subtract):
    """Return the packed 8-bit result and status flags."""
    if subtract:
        # Two's-complement subtraction: A + (~B) + 1.
        full_result = a + ((~b) & 0b11) + 1
        auxiliary = int((a & 1) < (b & 1))  # Borrow from bit 0.
    else:
        full_result = a + b
        auxiliary = (a & 1) & (b & 1)       # Carry from bit 0.

    result = full_result & 0b11
    carry = (full_result >> 2) & 1
    zero = int(result == 0)
    negative = (result >> 1) & 1

    sign_a = (a >> 1) & 1
    sign_b = (b >> 1) & 1
    sign_result = (result >> 1) & 1

    if subtract:
        overflow = int((sign_a != sign_b) and (sign_a != sign_result))
    else:
        overflow = int((sign_a == sign_b) and (sign_a != sign_result))

    even_parity = int(result.bit_count() % 2 == 0)

    return (
        (even_parity << 7)
        | (auxiliary << 6)
        | (overflow << 5)
        | (negative << 4)
        | (zero << 3)
        | (carry << 2)
        | result
    )


@cocotb.test()
async def test_all_alu_operations(dut):
    dut._log.info("Checking all 32 ALU input combinations")

    dut.clk.value = 0
    dut.rst_n.value = 1
    dut.uio_in.value = 0
    dut.ena.value = 1

    for subtract in range(2):
        for a in range(4):
            for b in range(4):
                dut.ui_in.value = a | (b << 2) | (subtract << 4)
                await Timer(1, unit="ns")

                expected = expected_output(a, b, subtract)
                actual = int(dut.uo_out.value)

                assert actual == expected, (
                    f"A={a:02b}, B={b:02b}, SUB={subtract}: "
                    f"expected uo_out={expected:08b}, got {actual:08b}"
                )

    dut._log.info("Checking enable behavior")
    dut.ena.value = 0
    dut.ui_in.value = 0b11111
    await Timer(1, unit="ns")
    assert int(dut.uo_out.value) == 0

    assert int(dut.uio_out.value) == 0
    assert int(dut.uio_oe.value) == 0
