//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 16:23:59
// Design Name: FPGA_DSP_Engine
// Module Name: tx_hil_parser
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

`timescale 1ns / 1ps

module tx_hil_parser (
    input  wire               clk,
    input  wire               rst,

    input  wire               send_start,
    input  wire [15:0]        frame_id,
    input  wire signed [15:0] speed_cms,
    input  wire [15:0]        peak_bin_q4,
    input  wire [15:0]        peak_snr_q8,
    input  wire [15:0]        range_cm,
    input  wire [7:0]         status,

    output reg  [7:0]         tx_data,
    output reg                tx_start,
    input  wire               tx_busy,
    input  wire               tx_done,

    output wire               busy,
    output reg                done
);

    localparam [1:0] ST_IDLE = 2'd0,
                     ST_LOAD = 2'd1,
                     ST_WAIT = 2'd2;

    reg [1:0]  state;
    reg [3:0]  byte_idx;
    reg [7:0]  crc_reg;

    reg [15:0] lat_frame_id;
    reg [15:0] lat_speed_cms;
    reg [15:0] lat_peak_bin;
    reg [15:0] lat_peak_snr;
    reg [15:0] lat_range_cm;
    reg [7:0]  lat_status;

    assign busy = (state != ST_IDLE);

    function [7:0] crc8_next;
        input [7:0] c;
        input [7:0] d;
        reg   [7:0] x;
        begin
            x = c ^ d;
            crc8_next[0] = x[7] ^ x[6] ^ x[0];
            crc8_next[1] = x[6] ^ x[1] ^ x[0];
            crc8_next[2] = x[6] ^ x[2] ^ x[1] ^ x[0];
            crc8_next[3] = x[7] ^ x[3] ^ x[2] ^ x[1];
            crc8_next[4] = x[4] ^ x[3] ^ x[2];
            crc8_next[5] = x[5] ^ x[4] ^ x[3];
            crc8_next[6] = x[6] ^ x[5] ^ x[4];
            crc8_next[7] = x[7] ^ x[6] ^ x[5];
        end
    endfunction

    reg [7:0] cur_byte;
    always @(*) begin
        case (byte_idx)
            4'd0:    cur_byte = 8'hCC;
            4'd1:    cur_byte = 8'h77;
            4'd2:    cur_byte = lat_frame_id[7:0];
            4'd3:    cur_byte = lat_frame_id[15:8];
            4'd4:    cur_byte = lat_speed_cms[7:0];
            4'd5:    cur_byte = lat_speed_cms[15:8];
            4'd6:    cur_byte = lat_peak_bin[7:0];
            4'd7:    cur_byte = lat_peak_bin[15:8];
            4'd8:    cur_byte = lat_peak_snr[7:0];
            4'd9:    cur_byte = lat_peak_snr[15:8];
            4'd10:   cur_byte = lat_range_cm[7:0];
            4'd11:   cur_byte = lat_range_cm[15:8];
            4'd12:   cur_byte = lat_status;
            default: cur_byte = crc_reg;
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            state         <= ST_IDLE;
            byte_idx      <= 4'd0;
            crc_reg       <= 8'd0;
            lat_frame_id  <= 16'd0;
            lat_speed_cms <= 16'd0;
            lat_peak_bin  <= 16'd0;
            lat_peak_snr  <= 16'd0;
            lat_range_cm  <= 16'd0;
            lat_status    <= 8'd0;
            tx_data       <= 8'd0;
            tx_start      <= 1'b0;
            done          <= 1'b0;
        end else begin
            tx_start <= 1'b0;
            done     <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (send_start && !tx_busy) begin
                        lat_frame_id  <= frame_id;
                        lat_speed_cms <= speed_cms;
                        lat_peak_bin  <= peak_bin_q4;
                        lat_peak_snr  <= peak_snr_q8;
                        lat_range_cm  <= range_cm;
                        lat_status    <= status;
                        byte_idx      <= 4'd0;
                        crc_reg       <= 8'd0;
                        state         <= ST_LOAD;
                    end
                end

                ST_LOAD: begin
                    if (!tx_busy) begin
                        tx_data  <= cur_byte;
                        tx_start <= 1'b1;
                        if (byte_idx >= 4'd2 && byte_idx <= 4'd12)
                            crc_reg <= crc8_next(crc_reg, cur_byte);
                        state <= ST_WAIT;
                    end
                end

                ST_WAIT: begin
                    if (tx_done) begin
                        if (byte_idx == 4'd13) begin
                            done  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            byte_idx <= byte_idx + 4'd1;
                            state    <= ST_LOAD;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule