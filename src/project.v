/*
 * TT-ROS2-MOTION-IO
 * UART command interface, dual motor PWM/direction, quadrature encoders.
 *
 * Clock: 50 MHz
 * UART: 115200 baud, 8N1
 *
 * Command frame: A5, speed_A, speed_B, checksum
 * Telemetry:     5A, encoder_A[31:0], encoder_B[31:0], checksum
 *
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_erikpa47_ros2_motion_io #(
    parameter integer CLK_HZ          = 50000000,
    parameter integer BAUD_RATE       = 115200,
    parameter integer WATCHDOG_MS     = 500,
    parameter integer TELEMETRY_HZ    = 10,
    parameter integer PWM_PRESCALE    = 10
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    localparam integer CLKS_PER_BIT       = CLK_HZ / BAUD_RATE;
    localparam integer WATCHDOG_CYCLES    = (CLK_HZ / 1000) * WATCHDOG_MS;
    localparam integer TELEMETRY_INTERVAL = CLK_HZ / TELEMETRY_HZ;

    // ui[0] = UART_RX, ui[1] = ESTOP_N (active-low).
    wire uart_rx_pin = ui_in[0];
    wire estop_n = ui_in[1];
    wire estop_active = ~estop_n;

    wire [7:0] uart_rx_data;
    wire uart_rx_valid;
    wire uart_rx_framing_error;

    uart_rx #(
        .CLKS_PER_BIT(CLKS_PER_BIT)
    ) uart_receiver (
        .clk(clk),
        .rst_n(rst_n),
        .rx(uart_rx_pin),
        .data_out(uart_rx_data),
        .data_valid(uart_rx_valid),
        .framing_error(uart_rx_framing_error)
    );

    // Motor command frame: A5, signed speed A, signed speed B,
    // checksum = A5 XOR speed A XOR speed B.
    localparam [1:0] WAIT_HEADER   = 2'd0;
    localparam [1:0] READ_SPEED_A  = 2'd1;
    localparam [1:0] READ_SPEED_B  = 2'd2;
    localparam [1:0] READ_CHECKSUM = 2'd3;

    reg [1:0] parser_state;
    reg [7:0] speed_a_buffer;
    reg [7:0] speed_b_buffer;
    reg [7:0] motor_a_command;
    reg [7:0] motor_b_command;
    reg command_valid;
    reg command_commit;
    reg frame_error_latched;

    always @(posedge clk) begin
        command_commit <= 1'b0;

        if (!rst_n) begin
            parser_state        <= WAIT_HEADER;
            speed_a_buffer      <= 8'd0;
            speed_b_buffer      <= 8'd0;
            motor_a_command     <= 8'd0;
            motor_b_command     <= 8'd0;
            command_valid       <= 1'b0;
            frame_error_latched <= 1'b0;
        end else begin
            if (uart_rx_framing_error) begin
                parser_state        <= WAIT_HEADER;
                frame_error_latched <= 1'b1;
            end

            if (uart_rx_valid) begin
                case (parser_state)
                    WAIT_HEADER: begin
                        if (uart_rx_data == 8'hA5)
                            parser_state <= READ_SPEED_A;
                    end

                    READ_SPEED_A: begin
                        speed_a_buffer <= uart_rx_data;
                        parser_state   <= READ_SPEED_B;
                    end

                    READ_SPEED_B: begin
                        speed_b_buffer <= uart_rx_data;
                        parser_state   <= READ_CHECKSUM;
                    end

                    READ_CHECKSUM: begin
                        parser_state <= WAIT_HEADER;
                        if (uart_rx_data == (8'hA5 ^ speed_a_buffer ^ speed_b_buffer)) begin
                            motor_a_command     <= speed_a_buffer;
                            motor_b_command     <= speed_b_buffer;
                            command_valid       <= 1'b1;
                            command_commit      <= 1'b1;
                            frame_error_latched <= 1'b0;
                        end else begin
                            frame_error_latched <= 1'b1;
                        end
                    end

                    default: parser_state <= WAIT_HEADER;
                endcase
            end
        end
    end

    // Stop the motors if no valid command arrives within 500 ms.
    reg [31:0] watchdog_counter;
    reg watchdog_expired;

    always @(posedge clk) begin
        if (!rst_n) begin
            watchdog_counter <= 32'd0;
            watchdog_expired <= 1'b1;
        end else if (command_commit) begin
            watchdog_counter <= 32'd0;
            watchdog_expired <= 1'b0;
        end else if (!watchdog_expired) begin
            if (watchdog_counter >= WATCHDOG_CYCLES - 1) begin
                watchdog_counter <= WATCHDOG_CYCLES;
                watchdog_expired <= 1'b1;
            end else begin
                watchdog_counter <= watchdog_counter + 1'b1;
            end
        end
    end

    // Latch any emergency-stop event. Releasing the physical input alone
    // must not restart a previously commanded motor speed.
    reg estop_latched;

    always @(posedge clk) begin
        if (!rst_n)
            estop_latched <= 1'b0;
        else if (!estop_n)
            estop_latched <= 1'b1;
        else if (command_commit)
            estop_latched <= 1'b0;
    end

    wire motor_enable = ena && estop_n && command_valid &&
                        !watchdog_expired && !estop_latched;

    // Signed 8-bit speed: positive = forward, negative = reverse.
    // Magnitude is scaled to an 8-bit PWM range.
    wire [7:0] motor_a_magnitude =
        motor_a_command[7] ? (~motor_a_command + 8'd1) : motor_a_command;
    wire [7:0] motor_b_magnitude =
        motor_b_command[7] ? (~motor_b_command + 8'd1) : motor_b_command;

    wire [8:0] motor_a_scaled = {1'b0, motor_a_magnitude} << 1;
    wire [8:0] motor_b_scaled = {1'b0, motor_b_magnitude} << 1;

    // Saturate -128 to 255/256 duty.
    wire [7:0] motor_a_duty = motor_a_scaled[8] ? 8'hFF : motor_a_scaled[7:0];
    wire [7:0] motor_b_duty = motor_b_scaled[8] ? 8'hFF : motor_b_scaled[7:0];

    reg [4:0] pwm_prescaler_counter;
    reg [7:0] pwm_counter;

    always @(posedge clk) begin
        if (!rst_n) begin
            pwm_prescaler_counter <= 5'd0;
            pwm_counter <= 8'd0;
        end else if (pwm_prescaler_counter >= PWM_PRESCALE - 1) begin
            pwm_prescaler_counter <= 5'd0;
            pwm_counter <= pwm_counter + 1'b1;
        end else begin
            pwm_prescaler_counter <= pwm_prescaler_counter + 1'b1;
        end
    end

    wire motor_a_pwm = motor_enable && (pwm_counter < motor_a_duty);
    wire motor_b_pwm = motor_enable && (pwm_counter < motor_b_duty);
    wire motor_a_dir = motor_enable && motor_a_command[7];
    wire motor_b_dir = motor_enable && motor_b_command[7];

    // Synchronize the four quadrature encoder pins.
    // uio[4] = A phase A, uio[5] = A phase B
    // uio[6] = B phase A, uio[7] = B phase B
    reg [3:0] encoder_meta;
    reg [3:0] encoder_sync;

    always @(posedge clk) begin
        if (!rst_n) begin
            encoder_meta <= 4'b0000;
            encoder_sync <= 4'b0000;
        end else begin
            encoder_meta <= uio_in[7:4];
            encoder_sync <= encoder_meta;
        end
    end

    // State format: {phase_B, phase_A}.
    wire [1:0] encoder_a_state = {encoder_sync[1], encoder_sync[0]};
    wire [1:0] encoder_b_state = {encoder_sync[3], encoder_sync[2]};

    reg [1:0] encoder_a_previous;
    reg [1:0] encoder_b_previous;
    reg signed [31:0] encoder_a_count;
    reg signed [31:0] encoder_b_count;

    always @(posedge clk) begin
        if (!rst_n) begin
            encoder_a_previous <= 2'b00;
            encoder_b_previous <= 2'b00;
            encoder_a_count <= 32'sd0;
            encoder_b_count <= 32'sd0;
        end else begin
            encoder_a_previous <= encoder_a_state;
            encoder_b_previous <= encoder_b_state;

            // Positive sequence: 00 -> 01 -> 11 -> 10 -> 00.
            case ({encoder_a_previous, encoder_a_state})
                4'b0001, 4'b0111, 4'b1110, 4'b1000:
                    encoder_a_count <= encoder_a_count + 1'b1;
                4'b0010, 4'b1011, 4'b1101, 4'b0100:
                    encoder_a_count <= encoder_a_count - 1'b1;
                default: ;
            endcase

            case ({encoder_b_previous, encoder_b_state})
                4'b0001, 4'b0111, 4'b1110, 4'b1000:
                    encoder_b_count <= encoder_b_count + 1'b1;
                4'b0010, 4'b1011, 4'b1101, 4'b0100:
                    encoder_b_count <= encoder_b_count - 1'b1;
                default: ;
            endcase
        end
    end

    // Telemetry packet: 5A, encoder A (32-bit BE), encoder B (32-bit BE),
    // then XOR checksum over the preceding nine bytes.
    function [7:0] telemetry_byte;
        input [3:0] index;
        input [31:0] count_a;
        input [31:0] count_b;
        reg [7:0] checksum;
        begin
            checksum = 8'h5A ^
                       count_a[31:24] ^ count_a[23:16] ^
                       count_a[15:8]  ^ count_a[7:0]  ^
                       count_b[31:24] ^ count_b[23:16] ^
                       count_b[15:8]  ^ count_b[7:0];

            case (index)
                4'd0: telemetry_byte = 8'h5A;
                4'd1: telemetry_byte = count_a[31:24];
                4'd2: telemetry_byte = count_a[23:16];
                4'd3: telemetry_byte = count_a[15:8];
                4'd4: telemetry_byte = count_a[7:0];
                4'd5: telemetry_byte = count_b[31:24];
                4'd6: telemetry_byte = count_b[23:16];
                4'd7: telemetry_byte = count_b[15:8];
                4'd8: telemetry_byte = count_b[7:0];
                4'd9: telemetry_byte = checksum;
                default: telemetry_byte = 8'h00;
            endcase
        end
    endfunction

    reg [31:0] telemetry_counter;
    reg telemetry_pending;
    reg telemetry_active;
    reg [3:0] telemetry_index;
    reg telemetry_waiting;
    reg [31:0] encoder_a_snapshot;
    reg [31:0] encoder_b_snapshot;

    reg [7:0] uart_tx_data;
    reg uart_tx_start;
    wire uart_tx_line;
    wire uart_tx_busy;
    wire uart_tx_done;

    uart_tx #(
        .CLKS_PER_BIT(CLKS_PER_BIT)
    ) uart_transmitter (
        .clk(clk),
        .rst_n(rst_n),
        .start(uart_tx_start),
        .data_in(uart_tx_data),
        .tx(uart_tx_line),
        .busy(uart_tx_busy),
        .done(uart_tx_done)
    );

    always @(posedge clk) begin
        uart_tx_start <= 1'b0;

        if (!rst_n) begin
            telemetry_counter <= 32'd0;
            telemetry_pending <= 1'b0;
            telemetry_active <= 1'b0;
            telemetry_index <= 4'd0;
            telemetry_waiting <= 1'b0;
            encoder_a_snapshot <= 32'd0;
            encoder_b_snapshot <= 32'd0;
            uart_tx_data <= 8'd0;
        end else begin
            if (!telemetry_active && telemetry_pending) begin
                telemetry_active <= 1'b1;
                telemetry_pending <= 1'b0;
                telemetry_index <= 4'd0;
                telemetry_waiting <= 1'b0;
            end

            if (telemetry_counter >= TELEMETRY_INTERVAL - 1) begin
                telemetry_counter <= 32'd0;
                telemetry_pending <= 1'b1;
                encoder_a_snapshot <= encoder_a_count;
                encoder_b_snapshot <= encoder_b_count;
            end else begin
                telemetry_counter <= telemetry_counter + 1'b1;
            end

            if (telemetry_active) begin
                if (uart_tx_done) begin
                    telemetry_waiting <= 1'b0;
                    if (telemetry_index == 4'd9)
                        telemetry_active <= 1'b0;
                    else
                        telemetry_index <= telemetry_index + 1'b1;
                end else if (!telemetry_waiting && !uart_tx_busy) begin
                    uart_tx_data <= telemetry_byte(
                        telemetry_index,
                        encoder_a_snapshot,
                        encoder_b_snapshot
                    );
                    uart_tx_start <= 1'b1;
                    telemetry_waiting <= 1'b1;
                end
            end
        end
    end

    // Status outputs:
    // uo[0] UART_TX, uo[1] CMD_VALID, uo[2] WATCHDOG,
    // uo[3] ESTOP_ACTIVE, uo[4] MOTOR_ENABLE, uo[5] RX_BYTE_VALID,
    // uo[6] FRAME_ERROR, uo[7] HEARTBEAT.
    reg [31:0] heartbeat_counter;
    reg heartbeat;

    always @(posedge clk) begin
        if (!rst_n) begin
            heartbeat_counter <= 32'd0;
            heartbeat <= 1'b0;
        end else if (heartbeat_counter >= CLK_HZ - 1) begin
            heartbeat_counter <= 32'd0;
            heartbeat <= ~heartbeat;
        end else begin
            heartbeat_counter <= heartbeat_counter + 1'b1;
        end
    end

    assign uo_out = {
        heartbeat,
        frame_error_latched,
        uart_rx_valid,
        motor_enable,
        estop_active,
        watchdog_expired,
        command_valid,
        uart_tx_line
    };

    // uio[0] MOTOR_A_PWM, [1] MOTOR_A_DIR,
    // uio[2] MOTOR_B_PWM, [3] MOTOR_B_DIR.
    assign uio_out = {
        4'b0000,
        motor_b_dir,
        motor_b_pwm,
        motor_a_dir,
        motor_a_pwm
    };

    // uio[3:0] drive motor-driver inputs; uio[7:4] read encoders.
    assign uio_oe = ena ? 8'b00001111 : 8'b00000000;

    wire _unused = &{
        1'b0,
        ui_in[7:2],
        uio_in[3:0]
    };

endmodule


module uart_rx #(
    parameter integer CLKS_PER_BIT = 434
) (
    input wire clk,
    input wire rst_n,
    input wire rx,
    output reg [7:0] data_out,
    output reg data_valid,
    output reg framing_error
);

    localparam [1:0] RX_IDLE  = 2'd0;
    localparam [1:0] RX_START = 2'd1;
    localparam [1:0] RX_DATA  = 2'd2;
    localparam [1:0] RX_STOP  = 2'd3;

    reg rx_meta;
    reg rx_sync;
    reg [1:0] state;
    reg [31:0] clock_count;
    reg [2:0] bit_index;
    reg [7:0] shift_register;

    always @(posedge clk) begin
        if (!rst_n) begin
            rx_meta <= 1'b1;
            rx_sync <= 1'b1;
        end else begin
            rx_meta <= rx;
            rx_sync <= rx_meta;
        end
    end

    always @(posedge clk) begin
        data_valid <= 1'b0;
        framing_error <= 1'b0;

        if (!rst_n) begin
            state <= RX_IDLE;
            clock_count <= 32'd0;
            bit_index <= 3'd0;
            shift_register <= 8'd0;
            data_out <= 8'd0;
        end else begin
            case (state)
                RX_IDLE: begin
                    clock_count <= 32'd0;
                    if (!rx_sync)
                        state <= RX_START;
                end

                RX_START: begin
                    if (clock_count >= (CLKS_PER_BIT / 2) - 1) begin
                        clock_count <= 32'd0;
                        if (!rx_sync) begin
                            bit_index <= 3'd0;
                            state <= RX_DATA;
                        end else begin
                            state <= RX_IDLE;
                        end
                    end else begin
                        clock_count <= clock_count + 1'b1;
                    end
                end

                RX_DATA: begin
                    if (clock_count >= CLKS_PER_BIT - 1) begin
                        clock_count <= 32'd0;
                        shift_register[bit_index] <= rx_sync;
                        if (bit_index == 3'd7)
                            state <= RX_STOP;
                        else
                            bit_index <= bit_index + 1'b1;
                    end else begin
                        clock_count <= clock_count + 1'b1;
                    end
                end

                RX_STOP: begin
                    if (clock_count >= CLKS_PER_BIT - 1) begin
                        clock_count <= 32'd0;
                        state <= RX_IDLE;
                        if (rx_sync) begin
                            data_out <= shift_register;
                            data_valid <= 1'b1;
                        end else begin
                            framing_error <= 1'b1;
                        end
                    end else begin
                        clock_count <= clock_count + 1'b1;
                    end
                end

                default: begin
                    state <= RX_IDLE;
                    clock_count <= 32'd0;
                end
            endcase
        end
    end

endmodule


module uart_tx #(
    parameter integer CLKS_PER_BIT = 434
) (
    input wire clk,
    input wire rst_n,
    input wire start,
    input wire [7:0] data_in,
    output reg tx,
    output reg busy,
    output reg done
);

    localparam [1:0] TX_IDLE  = 2'd0;
    localparam [1:0] TX_START = 2'd1;
    localparam [1:0] TX_DATA  = 2'd2;
    localparam [1:0] TX_STOP  = 2'd3;

    reg [1:0] state;
    reg [31:0] clock_count;
    reg [2:0] bit_index;
    reg [7:0] shift_register;

    always @(posedge clk) begin
        done <= 1'b0;

        if (!rst_n) begin
            state <= TX_IDLE;
            clock_count <= 32'd0;
            bit_index <= 3'd0;
            shift_register <= 8'd0;
            tx <= 1'b1;
            busy <= 1'b0;
        end else begin
            case (state)
                TX_IDLE: begin
                    tx <= 1'b1;
                    busy <= 1'b0;
                    clock_count <= 32'd0;
                    if (start) begin
                        shift_register <= data_in;
                        tx <= 1'b0;
                        busy <= 1'b1;
                        state <= TX_START;
                    end
                end

                TX_START: begin
                    if (clock_count >= CLKS_PER_BIT - 1) begin
                        clock_count <= 32'd0;
                        bit_index <= 3'd0;
                        tx <= shift_register[0];
                        state <= TX_DATA;
                    end else begin
                        clock_count <= clock_count + 1'b1;
                    end
                end

                TX_DATA: begin
                    if (clock_count >= CLKS_PER_BIT - 1) begin
                        clock_count <= 32'd0;
                        if (bit_index == 3'd7) begin
                            tx <= 1'b1;
                            state <= TX_STOP;
                        end else begin
                            bit_index <= bit_index + 1'b1;
                            tx <= shift_register[bit_index + 1'b1];
                        end
                    end else begin
                        clock_count <= clock_count + 1'b1;
                    end
                end

                TX_STOP: begin
                    if (clock_count >= CLKS_PER_BIT - 1) begin
                        clock_count <= 32'd0;
                        state <= TX_IDLE;
                        tx <= 1'b1;
                        busy <= 1'b0;
                        done <= 1'b1;
                    end else begin
                        clock_count <= clock_count + 1'b1;
                    end
                end

                default: begin
                    state <= TX_IDLE;
                    tx <= 1'b1;
                    busy <= 1'b0;
                end
            endcase
        end
    end

endmodule

`default_nettype wire
