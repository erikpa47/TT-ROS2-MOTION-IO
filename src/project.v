/*
 * TT-ALU2-ADD-SUB
 * 2-bit combinational ALU: addition and subtraction.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_erikpa47_alu2_add_sub (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // Input mapping:
    // ui[1:0] = A, ui[3:2] = B, ui[4] = SUB
    wire [1:0] operand_a = ui_in[1:0];
    wire [1:0] operand_b = ui_in[3:2];
    wire       subtract  = ui_in[4];

    // Shared adder:
    // Addition:     A + B
    // Subtraction:  A + (~B) + 1
    wire [1:0] operand_b_mod = operand_b ^ {2{subtract}};
    wire [2:0] full_result =
        {1'b0, operand_a} +
        {1'b0, operand_b_mod} +
        {2'b00, subtract};

    wire [1:0] result = full_result[1:0];

    // Status flags
    wire flag_c  = full_result[2];       // Carry; in SUB, 1 = no borrow
    wire flag_z  = (result == 2'b00);    // Zero
    wire flag_n  = result[1];            // Negative / sign bit

    // Signed overflow for 2-bit two's-complement arithmetic.
    wire flag_v = subtract
        ? ((operand_a[1] ^ operand_b[1]) &
           (operand_a[1] ^ result[1]))
        : ((~(operand_a[1] ^ operand_b[1])) &
           (operand_a[1] ^ result[1]));

    // Half-carry in ADD; half-borrow from bit 0 in SUB.
    wire flag_ac = subtract
        ? (operand_a[0] < operand_b[0])
        : (operand_a[0] & operand_b[0]);

    // Even parity of the 2-bit result.
    wire flag_p = ~^result;

    // Output mapping:
    // uo[1:0] = RESULT, [2] = C, [3] = Z, [4] = N,
    // [5] = V, [6] = AC, [7] = P.
    wire [7:0] alu_output = {
        flag_p,
        flag_ac,
        flag_v,
        flag_n,
        flag_z,
        flag_c,
        result
    };

    assign uo_out  = ena ? alu_output : 8'b00000000;
    assign uio_out = 8'b00000000;
    assign uio_oe  = 8'b00000000;

    // Clock, reset, and bidirectional inputs are unused.
    wire _unused = &{1'b0, clk, rst_n, uio_in, ui_in[7:5]};

endmodule

`default_nettype wire
