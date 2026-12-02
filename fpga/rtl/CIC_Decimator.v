//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 18:07:36
// Design Name: FPGA_DSP_Engine
// Module Name: CIC_Decimator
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

module CIC_Decimator #(
    parameter integer FFT_LOG2 = 10
)(
    input  wire               clk,
    input  wire               rst,
    input  wire               flush,

    input  wire               cfg_override,
    input  wire [7:0]         cfg_ratio,
    input  wire [7:0]         flags,
    input  wire [15:0]        sample_count,
    input  wire [7:0]         adc_bits,

    input  wire signed [15:0] in_data,
    input  wire               in_valid,
    input  wire               in_last,

    output reg  signed [15:0] out_data,
    output reg                out_valid,
    output reg                out_last,
    output reg  [7:0]         active_ratio,
    output reg  [2:0]         frac_bits,
    output wire               cic_active
);

    wire [7:0] auto_ratio = (!flags[0] || (sample_count <= (16'd1 << FFT_LOG2)))
                            ? 8'd1
                            : {2'b00, sample_count[15:FFT_LOG2]};

    wire [7:0] ovr_ratio  = (cfg_ratio == 8'd0)   ? 8'd1   :
                            (cfg_ratio >  8'd128) ? 8'd128 : cfg_ratio;

    wire [7:0] req_ratio  = cfg_override ? ovr_ratio : auto_ratio;

    function [4:0] calc_shift;
        input [7:0] r;
        begin
            if      (r >= 8'd102) calc_shift = 5'd21;
            else if (r >= 8'd81)  calc_shift = 5'd20;
            else if (r >= 8'd65)  calc_shift = 5'd19;
            else if (r >= 8'd51)  calc_shift = 5'd18;
            else if (r >= 8'd41)  calc_shift = 5'd17;
            else if (r >= 8'd33)  calc_shift = 5'd16;
            else if (r >= 8'd26)  calc_shift = 5'd15;
            else if (r >= 8'd21)  calc_shift = 5'd14;
            else if (r >= 8'd17)  calc_shift = 5'd13;
            else if (r >= 8'd13)  calc_shift = 5'd12;
            else if (r >= 8'd11)  calc_shift = 5'd11;
            else if (r >= 8'd9)   calc_shift = 5'd10;
            else if (r >= 8'd7)   calc_shift = 5'd9;
            else if (r >= 8'd6)   calc_shift = 5'd8;
            else if (r >= 8'd5)   calc_shift = 5'd7;
            else if (r >= 8'd4)   calc_shift = 5'd6;
            else if (r >= 8'd3)   calc_shift = 5'd5;
            else if (r >= 8'd2)   calc_shift = 5'd3;
            else                  calc_shift = 5'd0;
        end
    endfunction

    function [2:0] calc_frac_bits;
        input [7:0] b;
        begin
            case (b)
                8'd8:    calc_frac_bits = 3'd7;
                8'd9:    calc_frac_bits = 3'd6;
                8'd10:   calc_frac_bits = 3'd5;
                8'd11:   calc_frac_bits = 3'd4;
                8'd12:   calc_frac_bits = 3'd3;
                8'd13:   calc_frac_bits = 3'd2;
                8'd14:   calc_frac_bits = 3'd1;
                default: calc_frac_bits = 3'd0;
            endcase
        end
    endfunction

    reg [4:0] shift_reg;
    reg [7:0] dec_cnt;

    assign cic_active = (active_ratio > 8'd1);

    reg signed [39:0] int1, int2, int3;
    reg signed [39:0] c0, c1, c2, c3;
    reg signed [39:0] d1, d2, d3;
    reg [3:0]         vld_pipe;
    reg [3:0]         last_pipe;

    wire signed [23:0] in_shifted = $signed({{8{in_data[15]}}, in_data}) <<< frac_bits;
    wire signed [15:0] in_scaled  = (!in_shifted[23] && (|in_shifted[22:15]))  ?  16'sd32767 :
                                    ( in_shifted[23] && !(&in_shifted[22:15])) ? -16'sd32768 :
                                                                                  in_shifted[15:0];

    wire signed [39:0] in_ext     = {{24{in_scaled[15]}}, in_scaled};
    wire signed [39:0] round_bias = (shift_reg != 5'd0) ? (40'sd1 <<< (shift_reg - 5'd1)) : 40'sd0;
    wire signed [39:0] shifted    = (c3 + round_bias) >>> shift_reg;

    always @(posedge clk) begin
        if (rst) begin
            active_ratio <= 8'd1;
            shift_reg    <= 5'd0;
            frac_bits    <= 3'd0;
            dec_cnt      <= 8'd0;
            int1         <= 40'sd0;
            int2         <= 40'sd0;
            int3         <= 40'sd0;
            c0           <= 40'sd0;
            c1           <= 40'sd0;
            c2           <= 40'sd0;
            c3           <= 40'sd0;
            d1           <= 40'sd0;
            d2           <= 40'sd0;
            d3           <= 40'sd0;
            vld_pipe     <= 4'd0;
            last_pipe    <= 4'd0;
            out_data     <= 16'sd0;
            out_valid    <= 1'b0;
            out_last     <= 1'b0;
        end else if (flush) begin
            active_ratio <= req_ratio;
            shift_reg    <= calc_shift(req_ratio);
            frac_bits    <= calc_frac_bits(adc_bits);
            dec_cnt      <= 8'd0;
            int1         <= 40'sd0;
            int2         <= 40'sd0;
            int3         <= 40'sd0;
            d1           <= 40'sd0;
            d2           <= 40'sd0;
            d3           <= 40'sd0;
            vld_pipe     <= 4'd0;
            last_pipe    <= 4'd0;
            out_valid    <= 1'b0;
            out_last     <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            out_last  <= 1'b0;

            if (cfg_override && (dec_cnt == 8'd0)) begin
                active_ratio <= req_ratio;
                shift_reg    <= calc_shift(req_ratio);
                frac_bits    <= calc_frac_bits(adc_bits);
            end

            if (!cic_active) begin
                vld_pipe  <= 4'd0;
                last_pipe <= 4'd0;
                if (in_valid) begin
                    out_data  <= in_scaled;
                    out_valid <= 1'b1;
                    out_last  <= in_last;
                end
            end else begin
                vld_pipe[0]  <= 1'b0;
                last_pipe[0] <= 1'b0;

                if (in_valid) begin
                    int1 <= int1 + in_ext;
                    int2 <= int2 + int1;
                    int3 <= int3 + int2;

                    if (dec_cnt == active_ratio - 8'd1) begin
                        dec_cnt      <= 8'd0;
                        c0           <= int3;
                        vld_pipe[0]  <= 1'b1;
                        last_pipe[0] <= in_last;
                    end else begin
                        dec_cnt <= dec_cnt + 8'd1;
                    end
                end

                vld_pipe[1]  <= vld_pipe[0];
                last_pipe[1] <= last_pipe[0];
                if (vld_pipe[0]) begin
                    c1 <= c0 - d1;
                    d1 <= c0;
                end

                vld_pipe[2]  <= vld_pipe[1];
                last_pipe[2] <= last_pipe[1];
                if (vld_pipe[1]) begin
                    c2 <= c1 - d2;
                    d2 <= c1;
                end

                vld_pipe[3]  <= vld_pipe[2];
                last_pipe[3] <= last_pipe[2];
                if (vld_pipe[2]) begin
                    c3 <= c2 - d3;
                    d3 <= c2;
                end

                if (vld_pipe[3]) begin
                    out_valid <= 1'b1;
                    out_last  <= last_pipe[3];
                    if (!shifted[39] && (|shifted[38:15]))
                        out_data <= 16'sd32767;
                    else if (shifted[39] && !(&shifted[38:15]))
                        out_data <= -16'sd32768;
                    else
                        out_data <= shifted[15:0];
                end
            end
        end
    end

endmodule