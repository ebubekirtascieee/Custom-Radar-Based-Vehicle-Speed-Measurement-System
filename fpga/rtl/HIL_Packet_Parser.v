`timescale 1ns / 1ps

//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 15:48:15
// Design Name: FPGA_DSP_Engine
// Module Name: HIL_Packet_Parser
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

module HIL_Packet_Parser #(
    parameter [3:0]   PROTO_VER      = 4'h1,
    parameter integer TIMEOUT_CYCLES = 5_000_000
)(
    input  wire               clk,
    input  wire               rst,

    input  wire [7:0]         rx_data,
    input  wire               rx_valid,

    output reg                pkt_start,
    output reg                pkt_done,
    output reg                pkt_crc_err,
    output wire               pkt_busy,

    output reg  [3:0]         radar_mode,
    output reg  [7:0]         flags,
    output reg  [15:0]        frame_id,
    output reg  [15:0]        sample_count,
    output reg  [7:0]         adc_bits,
    output reg  [7:0]         angle_deg,
    output reg  [15:0]        reserved,

    output reg  signed [15:0] sample_data,
    output reg                sample_valid,
    output reg                sample_last,
    output reg  [15:0]        sample_idx
);

    localparam [2:0] ST_SYNC0   = 3'd0,
                     ST_SYNC1   = 3'd1,
                     ST_HDR     = 3'd2,
                     ST_PAY_LSB = 3'd3,
                     ST_PAY_MSB = 3'd4,
                     ST_CRC     = 3'd5;

    reg [2:0]  state;
    reg [3:0]  hdr_idx;
    reg [7:0]  crc_reg;
    reg [7:0]  sample_lsb;
    reg [15:0] rx_cnt;
    reg [23:0] timeout_cnt;

    assign pkt_busy = (state != ST_SYNC0);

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

    always @(posedge clk) begin
        if (rst) begin
            state        <= ST_SYNC0;
            hdr_idx      <= 4'd0;
            crc_reg      <= 8'd0;
            sample_lsb   <= 8'd0;
            rx_cnt       <= 16'd0;
            timeout_cnt  <= 24'd0;
            pkt_start    <= 1'b0;
            pkt_done     <= 1'b0;
            pkt_crc_err  <= 1'b0;
            radar_mode   <= 4'd0;
            flags        <= 8'd0;
            frame_id     <= 16'd0;
            sample_count <= 16'd0;
            adc_bits     <= 8'd0;
            angle_deg    <= 8'd0;
            reserved     <= 16'd0;
            sample_data  <= 16'sd0;
            sample_valid <= 1'b0;
            sample_last  <= 1'b0;
            sample_idx   <= 16'd0;
        end else begin
            pkt_start    <= 1'b0;
            pkt_done     <= 1'b0;
            pkt_crc_err  <= 1'b0;
            sample_valid <= 1'b0;
            sample_last  <= 1'b0;

            if (rx_valid) begin
                timeout_cnt <= 24'd0;

                case (state)
                    ST_SYNC0: begin
                        if (rx_data == 8'hAA)
                            state <= ST_SYNC1;
                    end

                    ST_SYNC1: begin
                        if (rx_data == 8'h55) begin
                            state   <= ST_HDR;
                            hdr_idx <= 4'd0;
                            crc_reg <= 8'd0;
                        end else if (rx_data == 8'hAA) begin
                            state   <= ST_SYNC1;
                        end else begin
                            state   <= ST_SYNC0;
                        end
                    end

                    ST_HDR: begin
                        crc_reg <= crc8_next(crc_reg, rx_data);
                        case (hdr_idx)
                            4'd0: begin
                                if (rx_data[7:4] == PROTO_VER) begin
                                    radar_mode <= rx_data[3:0];
                                    hdr_idx    <= 4'd1;
                                end else begin
                                    state <= (rx_data == 8'hAA) ? ST_SYNC1 : ST_SYNC0;
                                end
                            end
                            4'd1: begin flags              <= rx_data; hdr_idx <= 4'd2; end
                            4'd2: begin frame_id[7:0]      <= rx_data; hdr_idx <= 4'd3; end
                            4'd3: begin frame_id[15:8]     <= rx_data; hdr_idx <= 4'd4; end
                            4'd4: begin sample_count[7:0]  <= rx_data; hdr_idx <= 4'd5; end
                            4'd5: begin sample_count[15:8] <= rx_data; hdr_idx <= 4'd6; end
                            4'd6: begin adc_bits           <= rx_data; hdr_idx <= 4'd7; end
                            4'd7: begin angle_deg          <= rx_data; hdr_idx <= 4'd8; end
                            4'd8: begin reserved[7:0]      <= rx_data; hdr_idx <= 4'd9; end
                            4'd9: begin
                                reserved[15:8] <= rx_data;
                                if (sample_count == 16'd0) begin
                                    state <= ST_SYNC0;
                                end else begin
                                    pkt_start <= 1'b1;
                                    rx_cnt    <= 16'd0;
                                    state     <= ST_PAY_LSB;
                                end
                            end
                            default: state <= ST_SYNC0;
                        endcase
                    end

                    ST_PAY_LSB: begin
                        sample_lsb <= rx_data;
                        crc_reg    <= crc8_next(crc_reg, rx_data);
                        state      <= ST_PAY_MSB;
                    end

                    ST_PAY_MSB: begin
                        sample_data  <= $signed({rx_data, sample_lsb});
                        sample_valid <= 1'b1;
                        sample_idx   <= rx_cnt;
                        crc_reg      <= crc8_next(crc_reg, rx_data);

                        if (rx_cnt == sample_count - 16'd1) begin
                            sample_last <= 1'b1;
                            state       <= ST_CRC;
                        end else begin
                            rx_cnt <= rx_cnt + 16'd1;
                            state  <= ST_PAY_LSB;
                        end
                    end

                    ST_CRC: begin
                        if (rx_data == crc_reg)
                            pkt_done <= 1'b1;
                        else
                            pkt_crc_err <= 1'b1;
                        state <= ST_SYNC0;
                    end

                    default: state <= ST_SYNC0;
                endcase
            end else if (state != ST_SYNC0) begin
                if (timeout_cnt == TIMEOUT_CYCLES - 1) begin
                    state       <= ST_SYNC0;
                    timeout_cnt <= 24'd0;
                end else begin
                    timeout_cnt <= timeout_cnt + 24'd1;
                end
            end
        end
    end

endmodule