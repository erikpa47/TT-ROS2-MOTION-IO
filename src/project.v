/*
 * Copyright (c) 2026 Erik Paucar
 * SPDX-License-Identifier: Apache-2.0
 *
 * TT-ROS2-MOTION-IO - Tiny Tapeout GF180MCU
 *
 * ui_in:  [0] SPI_SCLK [1] SPI_CS_N [2] SPI_MOSI [3] ESTOP_N
 *         [4] ENC_L_A  [5] ENC_L_B  [6] ENC_R_A  [7] ENC_R_B
 * uo_out: [0] SPI_MISO [1] PWM_L   [2] L_IN1    [3] L_IN2
 *         [4] PWM_R   [5] R_IN1    [6] R_IN2    [7] DRIVER_EN
 * uio:    GPIO0..GPIO7 (uio_oe high = ASIC drives pad)
 *
 * SPI: Mode 0, MSB-first, one 16-clock frame per register access.
 * Command byte: bit 7=read (1)/write (0), bits 6:0=register address.
 * Data byte: register data. A write commits after all 16 clocks.
 *
 * External SCLK is oversampled by clk. The initial design target is
 * clk=10 MHz and SPI SCLK<=500 kHz; timing closure is not yet characterized.
 */

`default_nettype none

module tt_um_ros2_motion_io (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // Synchronizers for asynchronous host, encoder and GPIO signals.
    reg [2:0] sclk_sync, cs_sync, mosi_sync;
    reg [1:0] estop_sync;
    reg [1:0] enc_la_sync, enc_lb_sync, enc_ra_sync, enc_rb_sync;
    reg [7:0] gpio_meta, gpio_sync;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sclk_sync <= 3'b000;
            cs_sync <= 3'b111;
            mosi_sync <= 3'b000;
            estop_sync <= 2'b11;
            enc_la_sync <= 2'b00;
            enc_lb_sync <= 2'b00;
            enc_ra_sync <= 2'b00;
            enc_rb_sync <= 2'b00;
            gpio_meta <= 8'h00;
            gpio_sync <= 8'h00;
        end else begin
            sclk_sync <= {sclk_sync[1:0], ui_in[0]};
            cs_sync <= {cs_sync[1:0], ui_in[1]};
            mosi_sync <= {mosi_sync[1:0], ui_in[2]};
            estop_sync <= {estop_sync[0], ui_in[3]};
            enc_la_sync <= {enc_la_sync[0], ui_in[4]};
            enc_lb_sync <= {enc_lb_sync[0], ui_in[5]};
            enc_ra_sync <= {enc_ra_sync[0], ui_in[6]};
            enc_rb_sync <= {enc_rb_sync[0], ui_in[7]};
            gpio_meta <= uio_in;
            gpio_sync <= gpio_meta;
        end
    end

    wire sclk_rise = (sclk_sync[2:1] == 2'b01);
    wire sclk_fall = (sclk_sync[2:1] == 2'b10);
    wire cs_active = ~cs_sync[2];
    wire cs_rise = (cs_sync[2:1] == 2'b01); // CS_N deassertion edge
    wire cs_fall = (cs_sync[2:1] == 2'b10); // CS_N assertion edge
    wire estop_active = ~estop_sync[1];

    // Quadrature decoder: Gray-code adjacent transitions count +/-1.
    // Invalid two-bit transitions and no-change transitions are ignored.
    function signed [1:0] quad_delta;
        input [1:0] old_ab;
        input [1:0] new_ab;
        begin
            case ({old_ab, new_ab})
                4'b0001, 4'b0111, 4'b1110, 4'b1000:
                    quad_delta = 2'sd1;
                4'b0010, 4'b1011, 4'b1101, 4'b0100:
                    quad_delta = -2'sd1;
                default: quad_delta = 2'sd0;
            endcase
        end
    endfunction

    reg [1:0] enc_l_prev, enc_r_prev;
    reg signed [15:0] enc_l_count, enc_r_count;
    reg [15:0] enc_l_snapshot, enc_r_snapshot;
    wire [1:0] enc_l_now = {enc_la_sync[1], enc_lb_sync[1]};
    wire [1:0] enc_r_now = {enc_ra_sync[1], enc_rb_sync[1]};
    wire signed [1:0] enc_l_step = quad_delta(enc_l_prev, enc_l_now);
    wire signed [1:0] enc_r_step = quad_delta(enc_r_prev, enc_r_now);

    // Register bank.
    reg [7:0] control_reg;
    reg [7:0] pwm_left_reg, pwm_right_reg;
    reg [3:0] motor_direction_reg;
    reg [7:0] motor_enable_reg;
    reg [7:0] gpio_data_reg, gpio_dir_reg;

    // SPI receiver/transmitter. A transaction is accepted only when exactly
    // 16 rising SCLK edges occur before CS_N returns high.
    reg [7:0] command_reg;
    reg [7:0] data_reg;
    reg [7:0] rx_shift;
    reg [7:0] tx_shift;
    reg [4:0] bit_count;
    reg [6:0] address_reg;
    reg read_reg;
    reg miso_reg;
    reg frame_error;
    reg frame_commit;
    reg frame_overrun;

    // These are declared after the synchronizers and SPI state registers.
    wire command_byte_done = cs_active && sclk_rise && (bit_count == 7);
    wire [6:0] command_address_now = {rx_shift[5:0], mosi_sync[2]};

    function [7:0] read_register;
        input [6:0] addr;
        begin
            case (addr)
                7'h00: read_register = 8'hA7; // DEVICE_ID
                7'h01: read_register = 8'h01; // VERSION
                7'h02: read_register = control_reg;
                7'h03: read_register = {5'b00000, frame_error,
                                         motor_enable_reg[0], estop_active};
                7'h04: read_register = 8'h00; // reserved
                7'h05: read_register = 8'h00; // reserved
                7'h10: read_register = pwm_left_reg;
                7'h11: read_register = pwm_right_reg;
                7'h12: read_register = {4'b0000, motor_direction_reg};
                7'h13: read_register = motor_enable_reg;
                7'h20: read_register = enc_l_snapshot[7:0];
                7'h21: read_register = enc_l_snapshot[15:8];
                7'h22: read_register = enc_r_snapshot[7:0];
                7'h23: read_register = enc_r_snapshot[15:8];
                7'h24: read_register = 8'h00;
                7'h25: read_register = 8'h00;
                7'h30: read_register = gpio_data_reg;
                7'h31: read_register = gpio_dir_reg;
                7'h32: read_register = gpio_sync;
                default: read_register = 8'h00;
            endcase
        end
    endfunction

    // Capture SPI transaction. CS_N rising edge finalizes the frame.

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bit_count <= 0;
            rx_shift <= 0;
            tx_shift <= 0;
            command_reg <= 0;
            data_reg <= 0;
            address_reg <= 0;
            read_reg <= 0;
            miso_reg <= 0;
            frame_error <= 0;
            frame_commit <= 0;
            frame_overrun <= 0;
        end else begin
            frame_commit <= 0;

            if (!ena) begin
                bit_count <= 0;
                frame_overrun <= 0;
                miso_reg <= 0;
            end else if (cs_rise) begin
                if (bit_count == 16 && !frame_overrun && !read_reg)
                    frame_commit <= 1;
                else if (bit_count != 0 || frame_overrun)
                    frame_error <= 1;
                bit_count <= 0;
                rx_shift <= 0;
                frame_overrun <= 0;
                miso_reg <= 0;
            end else if (cs_fall) begin
                bit_count <= 0;
                rx_shift <= 0;
                frame_overrun <= 0;
                miso_reg <= 0;
            end else if (!cs_active) begin
                bit_count <= 0;
                miso_reg <= 0;
            end else begin
                if (sclk_rise && bit_count < 16) begin
                    if (bit_count < 8) begin
                        rx_shift <= {rx_shift[6:0], mosi_sync[2]};
                        if (bit_count == 7) begin
                            command_reg <= {rx_shift[6:0], mosi_sync[2]};
                            address_reg <= {rx_shift[5:0], mosi_sync[2]};
                            read_reg <= rx_shift[6];
                            if (rx_shift[6] && command_address_now == 7'h20)
                                tx_shift <= enc_l_count[7:0];
                            else if (rx_shift[6] && command_address_now == 7'h22)
                                tx_shift <= enc_r_count[7:0];
                            else
                                tx_shift <= read_register(command_address_now);
                        end
                    end else begin
                        rx_shift <= {rx_shift[6:0], mosi_sync[2]};
                        if (bit_count == 15)
                            data_reg <= {rx_shift[6:0], mosi_sync[2]};
                    end
                    bit_count <= bit_count + 1'b1;
                end else if (sclk_rise && bit_count == 16) begin
                    frame_overrun <= 1'b1;
                end

                if (sclk_fall && bit_count >= 8 && bit_count < 16) begin
                    miso_reg <= tx_shift[7];
                    tx_shift <= {tx_shift[6:0], 1'b0};
                end
            end
        end
    end

    // Register writes are performed one system-clock cycle after the
    // end-of-frame detector pulses frame_commit.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            control_reg <= 0;
            pwm_left_reg <= 0;
            pwm_right_reg <= 0;
            motor_direction_reg <= 0;
            motor_enable_reg <= 0;
            gpio_data_reg <= 0;
            gpio_dir_reg <= 0;
        end else if (!ena) begin
            control_reg <= 0;
            pwm_left_reg <= 0;
            pwm_right_reg <= 0;
            motor_direction_reg <= 0;
            motor_enable_reg <= 0;
            gpio_dir_reg <= 0;
        end else if (frame_commit && !read_reg) begin
            case (address_reg)
                7'h02: control_reg <= data_reg;
                7'h10: pwm_left_reg <= data_reg;
                7'h11: pwm_right_reg <= data_reg;
                7'h12: motor_direction_reg <= data_reg[3:0];
                7'h13: motor_enable_reg <= data_reg;
                7'h24: begin end // encoder clear is handled below
                7'h30: gpio_data_reg <= data_reg;
                7'h31: gpio_dir_reg <= data_reg;
                default: begin end
            endcase
        end
    end

    // Encoder counters and byte snapshots. Read low-byte captures the full
    // counter; subsequent high-byte read returns that same snapshot.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            enc_l_prev <= 0;
            enc_r_prev <= 0;
            enc_l_count <= 0;
            enc_r_count <= 0;
            enc_l_snapshot <= 0;
            enc_r_snapshot <= 0;
        end else begin
            enc_l_prev <= enc_l_now;
            enc_r_prev <= enc_r_now;

            if (enc_l_step > 0) enc_l_count <= enc_l_count + 16'sd1;
            else if (enc_l_step < 0) enc_l_count <= enc_l_count - 16'sd1;

            if (enc_r_step > 0) enc_r_count <= enc_r_count + 16'sd1;
            else if (enc_r_step < 0) enc_r_count <= enc_r_count - 16'sd1;

            if (command_byte_done && rx_shift[6] && command_address_now == 7'h20)
                enc_l_snapshot <= enc_l_count;
            if (command_byte_done && rx_shift[6] && command_address_now == 7'h22)
                enc_r_snapshot <= enc_r_count;

            if (frame_commit && !read_reg && address_reg == 7'h24) begin
                if (data_reg[0]) enc_l_count <= 0;
                if (data_reg[1]) enc_r_count <= 0;
            end
        end
    end

    // 8-bit PWM phase accumulator: frequency = clk / 256.
    reg [7:0] pwm_counter;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) pwm_counter <= 0;
        else if (!ena) pwm_counter <= 0;
        else pwm_counter <= pwm_counter + 1'b1;
    end

    // Two-key enable plus E-stop gate. The asynchronous E-stop pad passes
    // through synchronizers; add an independent physical power interlock.
    wire motor_enable = ena && control_reg[0] &&
                        motor_enable_reg[0] && ui_in[3] && !estop_active;

    assign uo_out[0] = (ena && cs_active) ? miso_reg : 1'b0;
    assign uo_out[1] = motor_enable && (pwm_counter < pwm_left_reg);
    assign uo_out[2] = motor_enable && motor_direction_reg[0];
    assign uo_out[3] = motor_enable && motor_direction_reg[1];
    assign uo_out[4] = motor_enable && (pwm_counter < pwm_right_reg);
    assign uo_out[5] = motor_enable && motor_direction_reg[2];
    assign uo_out[6] = motor_enable && motor_direction_reg[3];
    assign uo_out[7] = motor_enable;

    assign uio_out = gpio_data_reg;
    assign uio_oe = gpio_dir_reg & {8{ena}};

    wire _unused = &{1'b0, sclk_sync[0], mosi_sync[0],
                     command_reg[0], 1'b0};

endmodule

`default_nettype wire
