## How it works

TT-ALU2-ADD-SUB is a 2-bit combinational arithmetic logic unit. It performs addition or subtraction on operands A and B. The operation is selected by the SUB input.

- `SUB = 0`: calculates `A + B`.
- `SUB = 1`: calculates `A - B` using two's complement (`A + (~B) + 1`).

The circuit provides six status flags:

| Flag | Meaning |
|---|---|
| C | Carry-out in addition; in subtraction, 1 means no borrow |
| Z | Set when the 2-bit result is `00` |
| N | Most significant bit of the result |
| V | Signed overflow for 2-bit two's-complement arithmetic |
| AC | Carry from bit 0 to bit 1 in addition; borrow from bit 0 in subtraction |
| P | Set when the result has even parity |

For signed interpretation, the 2-bit operands represent values from -2 to +1.

## Pinout

### Inputs

| Pin | Signal | Description |
|---|---|---|
| ui[0] | A0 | Operand A, bit 0 |
| ui[1] | A1 | Operand A, bit 1 |
| ui[2] | B0 | Operand B, bit 0 |
| ui[3] | B1 | Operand B, bit 1 |
| ui[4] | SUB | 0 = addition, 1 = subtraction |

### Outputs

| Pin | Signal | Description |
|---|---|---|
| uo[0] | RESULT0 | Result, bit 0 |
| uo[1] | RESULT1 | Result, bit 1 |
| uo[2] | FLAG_C | Carry / no borrow |
| uo[3] | FLAG_Z | Zero |
| uo[4] | FLAG_N | Negative / sign |
| uo[5] | FLAG_V | Signed overflow |
| uo[6] | FLAG_AC | Auxiliary carry / borrow |
| uo[7] | FLAG_P | Even parity |

The bidirectional pins are unused and configured as inputs. The design does not require a clock or reset.

## How to test

The testbench checks all 32 input combinations (four values for A, four values for B, and both operations) and verifies the result and all six flags. It also checks that the outputs are zero when `ena = 0`.

## External hardware

No external hardware is required. The design uses only the Tiny Tapeout input and output pins.
