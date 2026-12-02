//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 28.11.2026 14:42:57
// Design Name: FPGA_DSP_Engine
// Module Name: Speed_SevenSeg_Display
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

module Speed_SevenSeg_Display (
    input  wire               clk,
    input  wire               rst,

    input  wire signed [15:0] speed_cms,
    input  wire               target_valid,
    input  wire               update_en,

    output reg  [6:0]         seg,
    output reg                dp,
    output reg  [3:0]         an
);

    localparam [3:0] CODE_DASH  = 4'hA,
                     CODE_BLANK = 4'hF;

    // -------------------------------------------------------------------------
    // 1. Exact cm/s -> 0.1 km/h conversion: round(abs(speed_cms) * 0.36)
    //    23593 / 65536 = 0.36000061 -> 0 LSB error over 0..999.9 km/h
    // -------------------------------------------------------------------------
    wire [15:0] speed_abs      = speed_cms[15] ? (~speed_cms + 16'd1) : speed_cms;
    wire [30:0] speed_dkmh_mul = (speed_abs * 15'd23593) + 31'd32768;
    wire [14:0] speed_dkmh_raw = speed_dkmh_mul[30:16];
    wire [13:0] speed_dkmh_sat = (speed_dkmh_raw > 15'd9999) ? 14'd9999 : speed_dkmh_raw[13:0];

    // -------------------------------------------------------------------------
    // 2. 14-Cycle Sequential Double-Dabble (14-bit Binary -> 4-Digit BCD)
    // -------------------------------------------------------------------------
    reg        conv_busy;
    reg [3:0]  bit_cnt;
    reg [29:0] shift_reg;

    reg        disp_valid;
    reg [3:0]  bcd_d3, bcd_d2, bcd_d1, bcd_d0;

    wire [3:0] n0 = (shift_reg[17:14] >= 4'd5) ? (shift_reg[17:14] + 4'd3) : shift_reg[17:14];
    wire [3:0] n1 = (shift_reg[21:18] >= 4'd5) ? (shift_reg[21:18] + 4'd3) : shift_reg[21:18];
    wire [3:0] n2 = (shift_reg[25:22] >= 4'd5) ? (shift_reg[25:22] + 4'd3) : shift_reg[25:22];
    wire [3:0] n3 = (shift_reg[29:26] >= 4'd5) ? (shift_reg[29:26] + 4'd3) : shift_reg[29:26];

    wire [29:0] shift_next = {n3[2:0], n2, n1, n0, shift_reg[13:0], 1'b0};

    always @(posedge clk) begin
        if (rst) begin
            conv_busy  <= 1'b0;
            bit_cnt    <= 4'd0;
            shift_reg  <= 30'd0;
            disp_valid <= 1'b0;
            bcd_d3     <= 4'd0;
            bcd_d2     <= 4'd0;
            bcd_d1     <= 4'd0;
            bcd_d0     <= 4'd0;
        end else if (update_en) begin
            if (!target_valid) begin
                conv_busy  <= 1'b0;
                disp_valid <= 1'b0;
            end else begin
                shift_reg  <= {16'd0, speed_dkmh_sat};
                bit_cnt    <= 4'd14;
                conv_busy  <= 1'b1;
            end
        end else if (conv_busy) begin
            if (bit_cnt == 4'd1) begin
                bcd_d3     <= shift_next[29:26];
                bcd_d2     <= shift_next[25:22];
                bcd_d1     <= shift_next[21:18];
                bcd_d0     <= shift_next[17:14];
                disp_valid <= 1'b1;
                conv_busy  <= 1'b0;
            end else begin
                shift_reg  <= shift_next;
                bit_cnt    <= bit_cnt - 4'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. 4-Digit Time-Division Multiplexer (100 MHz / 2^18 = 381.5 Hz refresh)
    // -------------------------------------------------------------------------
    reg [17:0] refresh_cnt;

    always @(posedge clk) begin
        if (rst)
            refresh_cnt <= 18'd0;
        else
            refresh_cnt <= refresh_cnt + 18'd1;
    end

    wire [1:0] digit_sel = refresh_cnt[17:16];

    reg [3:0] active_code;
    reg       active_dp;
    reg [3:0] active_an;

    always @(*) begin
        active_dp = 1'b1;
        case (digit_sel)
            2'd0: begin
                active_an   = 4'b1110;
                active_code = disp_valid ? bcd_d0 : CODE_DASH;
            end
            2'd1: begin
                active_an   = 4'b1101;
                active_code = disp_valid ? bcd_d1 : CODE_DASH;
                active_dp   = disp_valid ? 1'b0   : 1'b1;
            end
            2'd2: begin
                active_an   = 4'b1011;
                if (!disp_valid)
                    active_code = CODE_DASH;
                else if ((bcd_d3 == 4'd0) && (bcd_d2 == 4'd0))
                    active_code = CODE_BLANK;
                else
                    active_code = bcd_d2;
            end
            2'd3: begin
                active_an   = 4'b0111;
                if (!disp_valid)
                    active_code = CODE_DASH;
                else if (bcd_d3 == 4'd0)
                    active_code = CODE_BLANK;
                else
                    active_code = bcd_d3;
            end
        endcase
    end

    // Active-low segment decoder: seg[6:0] = {CG, CF, CE, CD, CC, CB, CA}
    function [6:0] decode_seg;
        input [3:0] code;
        begin
            case (code)
                4'd0:       decode_seg = 7'b1000000;
                4'd1:       decode_seg = 7'b1111001;
                4'd2:       decode_seg = 7'b0100100;
                4'd3:       decode_seg = 7'b0110000;
                4'd4:       decode_seg = 7'b0011001;
                4'd5:       decode_seg = 7'b0010010;
                4'd6:       decode_seg = 7'b0000010;
                4'd7:       decode_seg = 7'b1111000;
                4'd8:       decode_seg = 7'b0000000;
                4'd9:       decode_seg = 7'b0010000;
                CODE_DASH:  decode_seg = 7'b0111111;
                default:    decode_seg = 7'b1111111;
            endcase
        end
    endfunction

    always @(posedge clk) begin
        if (rst) begin
            an  <= 4'b1111;
            seg <= 7'b1111111;
            dp  <= 1'b1;
        end else begin
            an  <= active_an;
            seg <= decode_seg(active_code);
            dp  <= active_dp;
        end
    end

endmodule