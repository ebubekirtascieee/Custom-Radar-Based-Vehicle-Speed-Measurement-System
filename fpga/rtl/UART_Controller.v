`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 10:46:51
// Design Name: FPGA_DSP_Engine
// Module Name: UART_Controller
// Project Name: EE401
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////

module UART_Controller #(
    parameter integer CLK_FREQ  = 100_000_000,
    parameter integer BAUD_RATE = 921_600
)(
    input  wire       clk,
    input  wire       rst,

    input  wire       rx,
    output reg  [7:0] rx_data,
    output reg        rx_valid,
    output reg        rx_frame_err,

    input  wire [7:0] tx_data,
    input  wire       tx_start,
    output reg        tx,
    output reg        tx_busy,
    output reg        tx_done
);

    localparam integer OS_RATE = BAUD_RATE * 16;

    // Fractional 16x oversampling tick generator
    reg [27:0] os_acc;
    reg        os_tick;

    always @(posedge clk) begin
        if (rst) begin
            os_acc  <= 28'd0;
            os_tick <= 1'b0;
        end else if (os_acc + OS_RATE >= CLK_FREQ) begin
            os_acc  <= os_acc + OS_RATE - CLK_FREQ;
            os_tick <= 1'b1;
        end else begin
            os_acc  <= os_acc + OS_RATE;
            os_tick <= 1'b0;
        end
    end

    // RX input synchronizer
    reg rx_s1, rx_s2, rx_prev;

    always @(posedge clk) begin
        if (rst) begin
            rx_s1   <= 1'b1;
            rx_s2   <= 1'b1;
            rx_prev <= 1'b1;
        end else begin
            rx_s1   <= rx;
            rx_s2   <= rx_s1;
            rx_prev <= rx_s2;
        end
    end

    // RX FSM with 3-sample center majority vote
    localparam [1:0] RX_IDLE  = 2'd0,
                     RX_START = 2'd1,
                     RX_DATA  = 2'd2,
                     RX_STOP  = 2'd3;

    reg [1:0] rx_state;
    reg [3:0] rx_os_cnt;
    reg [2:0] rx_bit_idx;
    reg [7:0] rx_shift;
    reg       rx_m0, rx_m1;

    wire rx_maj = (rx_m0 & rx_m1) | (rx_m1 & rx_s2) | (rx_m0 & rx_s2);

    always @(posedge clk) begin
        if (rst) begin
            rx_state     <= RX_IDLE;
            rx_os_cnt    <= 4'd0;
            rx_bit_idx   <= 3'd0;
            rx_shift     <= 8'd0;
            rx_m0        <= 1'b1;
            rx_m1        <= 1'b1;
            rx_data      <= 8'd0;
            rx_valid     <= 1'b0;
            rx_frame_err <= 1'b0;
        end else begin
            rx_valid     <= 1'b0;
            rx_frame_err <= 1'b0;

            case (rx_state)
                RX_IDLE: begin
                    if (rx_prev && !rx_s2) begin
                        rx_state  <= RX_START;
                        rx_os_cnt <= 4'd0;
                    end
                end

                RX_START: if (os_tick) begin
                    if (rx_os_cnt == 4'd6) rx_m0 <= rx_s2;
                    if (rx_os_cnt == 4'd7) rx_m1 <= rx_s2;
                    if (rx_os_cnt == 4'd8) begin
                        if (!rx_maj) begin
                            rx_state   <= RX_DATA;
                            rx_os_cnt  <= 4'd0;
                            rx_bit_idx <= 3'd0;
                        end else begin
                            rx_state   <= RX_IDLE;
                        end
                    end else begin
                        rx_os_cnt <= rx_os_cnt + 4'd1;
                    end
                end

                RX_DATA: if (os_tick) begin
                    if (rx_os_cnt == 4'd13) rx_m0 <= rx_s2;
                    if (rx_os_cnt == 4'd14) rx_m1 <= rx_s2;
                    if (rx_os_cnt == 4'd15) begin
                        rx_shift[rx_bit_idx] <= rx_maj;
                        rx_os_cnt <= 4'd0;
                        if (rx_bit_idx == 3'd7)
                            rx_state <= RX_STOP;
                        else
                            rx_bit_idx <= rx_bit_idx + 3'd1;
                    end else begin
                        rx_os_cnt <= rx_os_cnt + 4'd1;
                    end
                end

                RX_STOP: if (os_tick) begin
                    if (rx_os_cnt == 4'd13) rx_m0 <= rx_s2;
                    if (rx_os_cnt == 4'd14) rx_m1 <= rx_s2;
                    if (rx_os_cnt == 4'd15) begin
                        rx_state <= RX_IDLE;
                        if (rx_maj) begin
                            rx_data  <= rx_shift;
                            rx_valid <= 1'b1;
                        end else begin
                            rx_frame_err <= 1'b1;
                        end
                    end else begin
                        rx_os_cnt <= rx_os_cnt + 4'd1;
                    end
                end
            endcase
        end
    end

    // TX shift register FSM (start + 8 data + stop)
    reg [9:0] tx_shift;
    reg [3:0] tx_os_cnt;
    reg [3:0] tx_bit_cnt;

    always @(posedge clk) begin
        if (rst) begin
            tx         <= 1'b1;
            tx_busy    <= 1'b0;
            tx_done    <= 1'b0;
            tx_shift   <= 10'h3FF;
            tx_os_cnt  <= 4'd0;
            tx_bit_cnt <= 4'd0;
        end else begin
            tx_done <= 1'b0;

            if (!tx_busy) begin
                tx <= 1'b1;
                if (tx_start) begin
                    tx_shift   <= {1'b1, tx_data, 1'b0};
                    tx_busy    <= 1'b1;
                    tx_os_cnt  <= 4'd15;
                    tx_bit_cnt <= 4'd0;
                end
            end else if (os_tick) begin
                if (tx_os_cnt == 4'd15) begin
                    tx_os_cnt <= 4'd0;
                    if (tx_bit_cnt == 4'd10) begin
                        tx_busy <= 1'b0;
                        tx_done <= 1'b1;
                        tx      <= 1'b1;
                    end else begin
                        tx         <= tx_shift[0];
                        tx_shift   <= {1'b1, tx_shift[9:1]};
                        tx_bit_cnt <= tx_bit_cnt + 4'd1;
                    end
                end else begin
                    tx_os_cnt <= tx_os_cnt + 4'd1;
                end
            end
        end
    end

endmodule