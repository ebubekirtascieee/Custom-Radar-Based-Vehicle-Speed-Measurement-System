//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 28.11.2026 14:15:59
// Design Name: FPGA_DSP_Engine
// Module Name: Radar_Target_Detector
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

module Radar_Target_Detector #(
    parameter [9:0]  BIN_MIN       = 10'd6,
    parameter [9:0]  BIN_MAX       = 10'd126,
    parameter [15:0] SNR_THRESH_Q8 = 16'd3584,
    parameter        INV_COS_MEM   = "inv_cos_lut_90.mem"
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        flush,

    input  wire [53:0] in_pwr,
    input  wire [9:0]  in_bin,
    input  wire        in_valid,
    input  wire        in_last,

    input  wire [7:0]  flags,
    input  wire [7:0]  angle_deg,

    output reg  signed [15:0] speed_cms,
    output reg  [15:0]        peak_bin_q4,
    output reg  [15:0]        peak_snr_q8,
    output reg                target_valid,
    output reg                fft_count_ok,
    output reg                done
);

    localparam [6:0]  HALF_CNT    = ((BIN_MAX - BIN_MIN) >> 1) + 7'd1;
    localparam [35:0] CONST_125_C = 36'd37474057250;

    localparam [3:0] ST_COLLECT       = 4'd0,
                     ST_MED_INIT      = 4'd1,
                     ST_MED_SCAN      = 4'd2,
                     ST_MED_LAST      = 4'd3,
                     ST_NEIGH_L       = 4'd4,
                     ST_NEIGH_C       = 4'd5,
                     ST_NEIGH_R       = 4'd6,
                     ST_SNR_INTERP    = 4'd7,
                     ST_INTERP_DIV    = 4'd8,
                     ST_DOPPLER_SETUP = 4'd9,
                     ST_DOPPLER_DIV   = 4'd10,
                     ST_VEL_MUL1      = 4'd11,
                     ST_VEL_MUL2      = 4'd12,
                     ST_DONE          = 4'd13;

    (* rom_style = "distributed" *) reg [15:0] inv_cos_lut [0:89];
    (* ram_style = "distributed" *) reg [13:0] log_mem     [0:127];

    initial begin
        $readmemh(INV_COS_MEM, inv_cos_lut);
    end

    function [5:0] find_msb54;
        input [53:0] val;
        integer i;
        begin
            find_msb54 = 6'd0;
            for (i = 0; i < 54; i = i + 1) begin
                if (val[i])
                    find_msb54 = i[5:0];
            end
        end
    endfunction

    function [7:0] log2_frac_lut;
        input [5:0] idx;
        begin
            case (idx)
                6'd0:  log2_frac_lut = 8'd0;    6'd1:  log2_frac_lut = 8'd6;
                6'd2:  log2_frac_lut = 8'd11;   6'd3:  log2_frac_lut = 8'd17;
                6'd4:  log2_frac_lut = 8'd22;   6'd5:  log2_frac_lut = 8'd28;
                6'd6:  log2_frac_lut = 8'd33;   6'd7:  log2_frac_lut = 8'd38;
                6'd8:  log2_frac_lut = 8'd44;   6'd9:  log2_frac_lut = 8'd49;
                6'd10: log2_frac_lut = 8'd54;   6'd11: log2_frac_lut = 8'd59;
                6'd12: log2_frac_lut = 8'd63;   6'd13: log2_frac_lut = 8'd68;
                6'd14: log2_frac_lut = 8'd73;   6'd15: log2_frac_lut = 8'd78;
                6'd16: log2_frac_lut = 8'd82;   6'd17: log2_frac_lut = 8'd87;
                6'd18: log2_frac_lut = 8'd92;   6'd19: log2_frac_lut = 8'd96;
                6'd20: log2_frac_lut = 8'd100;  6'd21: log2_frac_lut = 8'd105;
                6'd22: log2_frac_lut = 8'd109;  6'd23: log2_frac_lut = 8'd113;
                6'd24: log2_frac_lut = 8'd118;  6'd25: log2_frac_lut = 8'd122;
                6'd26: log2_frac_lut = 8'd126;  6'd27: log2_frac_lut = 8'd130;
                6'd28: log2_frac_lut = 8'd134;  6'd29: log2_frac_lut = 8'd138;
                6'd30: log2_frac_lut = 8'd142;  6'd31: log2_frac_lut = 8'd146;
                6'd32: log2_frac_lut = 8'd150;  6'd33: log2_frac_lut = 8'd154;
                6'd34: log2_frac_lut = 8'd157;  6'd35: log2_frac_lut = 8'd161;
                6'd36: log2_frac_lut = 8'd165;  6'd37: log2_frac_lut = 8'd169;
                6'd38: log2_frac_lut = 8'd172;  6'd39: log2_frac_lut = 8'd176;
                6'd40: log2_frac_lut = 8'd179;  6'd41: log2_frac_lut = 8'd183;
                6'd42: log2_frac_lut = 8'd186;  6'd43: log2_frac_lut = 8'd190;
                6'd44: log2_frac_lut = 8'd193;  6'd45: log2_frac_lut = 8'd197;
                6'd46: log2_frac_lut = 8'd200;  6'd47: log2_frac_lut = 8'd203;
                6'd48: log2_frac_lut = 8'd207;  6'd49: log2_frac_lut = 8'd210;
                6'd50: log2_frac_lut = 8'd213;  6'd51: log2_frac_lut = 8'd216;
                6'd52: log2_frac_lut = 8'd220;  6'd53: log2_frac_lut = 8'd223;
                6'd54: log2_frac_lut = 8'd226;  6'd55: log2_frac_lut = 8'd229;
                6'd56: log2_frac_lut = 8'd232;  6'd57: log2_frac_lut = 8'd235;
                6'd58: log2_frac_lut = 8'd238;  6'd59: log2_frac_lut = 8'd241;
                6'd60: log2_frac_lut = 8'd244;  6'd61: log2_frac_lut = 8'd247;
                6'd62: log2_frac_lut = 8'd250;  6'd63: log2_frac_lut = 8'd253;
            endcase
        end
    endfunction

    function [26:0] decode_fc_khz;
        input [2:0] band;
        begin
            case (band)
                3'd0: decode_fc_khz = 27'd2450000;
                3'd1: decode_fc_khz = 27'd2400000;
                3'd2: decode_fc_khz = 27'd2480000;
                3'd3: decode_fc_khz = 27'd5800000;
                3'd4: decode_fc_khz = 27'd10525000;
                3'd5: decode_fc_khz = 27'd24125000;
                3'd6: decode_fc_khz = 27'd24150000;
                3'd7: decode_fc_khz = 27'd77000000;
            endcase
        end
    endfunction

    // 2-stage pipelined log2 writer for bins 0..127
    reg [53:0] log_pwr_d1;
    reg [5:0]  log_msb_d1;
    reg [6:0]  log_bin_d1;
    reg        log_vld_d1;

    wire [53:0] log_shifted = (log_msb_d1 >= 6'd6)
                              ? (log_pwr_d1 >> (log_msb_d1 - 6'd6))
                              : (log_pwr_d1 << (6'd6 - log_msb_d1));
    wire [13:0] log_wr_val  = (log_pwr_d1 == 54'd0)
                              ? 14'd0
                              : {log_msb_d1, log2_frac_lut(log_shifted[5:0])};

    always @(posedge clk) begin
        if (log_vld_d1)
            log_mem[log_bin_d1] <= #1 log_wr_val;
    end

    // FSM, OS-CFAR median, shared 36-bit restoring divider, and velocity datapath
    reg [3:0]  state;
    reg [10:0] bin_cnt;
    reg [53:0] max_pwr;
    reg [6:0]  pk_bin;

    reg [3:0]  bit_pos;
    reg [13:0] med_log2;
    reg [13:0] cand_log2;
    reg [6:0]  scan_idx;
    reg [6:0]  ge_cnt;
    reg        scan_vld;
    reg [13:0] scan_val;

    reg [13:0] L_left, L_center, L_right;
    reg [15:0] inv_cos_q12;
    reg        delta_neg;
    reg [3:0]  delta_mag;

    reg [26:0] div_rem;
    reg [35:0] div_quot;
    reg [26:0] div_divisor;
    reg [5:0]  div_cnt;

    reg [15:0] k_doppler_q24;
    reg [27:0] vel_prod1;
    reg [43:0] vel_prod2;

    wire [6:0]  ang_clamped = (angle_deg >= 8'd89) ? 7'd89 : angle_deg[6:0];
    wire [13:0] diff_log2   = (L_center > med_log2) ? (L_center - med_log2) : 14'd0;
    wire [23:0] snr_prod    = (diff_log2 * 10'd771) + 24'd128;
    wire [15:0] snr_calc_q8 = snr_prod[23:8];

    wire [14:0] parab_den   = {L_center, 1'b0} - {1'b0, L_left} - {1'b0, L_right};
    wire        parab_neg   = (L_left > L_right);
    wire [13:0] parab_abs   = parab_neg ? (L_left - L_right) : (L_right - L_left);
    wire [17:0] parab_num18 = {1'b0, parab_abs, 3'd0} + {4'd0, parab_den[14:1]};

    wire [26:0] fc_khz_now  = decode_fc_khz(flags[5:3]);
    wire [35:0] dopp_num36  = CONST_125_C + {10'd0, fc_khz_now[26:1]};

    wire [27:0] rem_next    = {div_rem, div_quot[35]};
    wire [27:0] rem_sub     = rem_next - {1'b0, div_divisor};

    wire [6:0]  med_final_cnt = ge_cnt + ((scan_val >= cand_log2) ? 7'd1 : 7'd0);
    wire [43:0] vel_rounded   = vel_prod2 + 44'd8388608;
    wire [19:0] vel_cms_raw   = vel_rounded[43:24];

    always @(posedge clk) begin
        if (rst || flush) begin
            state         <= ST_COLLECT;
            log_pwr_d1    <= 54'd0;
            log_msb_d1    <= 6'd0;
            log_bin_d1    <= 7'd0;
            log_vld_d1    <= 1'b0;
            bin_cnt       <= 11'd0;
            max_pwr       <= 54'd0;
            pk_bin        <= BIN_MIN[6:0];
            bit_pos       <= 4'd13;
            med_log2      <= 14'd0;
            cand_log2     <= 14'd0;
            scan_idx      <= BIN_MIN[6:0];
            ge_cnt        <= 7'd0;
            scan_vld      <= 1'b0;
            scan_val      <= 14'd0;
            L_left        <= 14'd0;
            L_center      <= 14'd0;
            L_right       <= 14'd0;
            inv_cos_q12   <= 16'd4096;
            delta_neg     <= 1'b0;
            delta_mag     <= 4'd0;
            div_rem       <= 27'd0;
            div_quot      <= 36'd0;
            div_divisor   <= 27'd1;
            div_cnt       <= 6'd0;
            k_doppler_q24 <= 16'd0;
            vel_prod1     <= 28'd0;
            vel_prod2     <= 44'd0;
            fft_count_ok  <= 1'b0;
            done          <= 1'b0;
            if (rst) begin
                speed_cms    <= 16'sd0;
                peak_bin_q4  <= 16'd0;
                peak_snr_q8  <= 16'd0;
                target_valid <= 1'b0;
            end
        end else begin
            done       <= 1'b0;
            log_vld_d1 <= 1'b0;

            case (state)
                ST_COLLECT: begin
                    if (in_valid) begin
                        bin_cnt <= bin_cnt + 11'd1;

                        if (in_bin < 10'd128) begin
                            log_pwr_d1 <= in_pwr;
                            log_msb_d1 <= find_msb54(in_pwr);
                            log_bin_d1 <= in_bin[6:0];
                            log_vld_d1 <= 1'b1;
                        end

                        if ((in_bin >= BIN_MIN) && (in_bin <= BIN_MAX)) begin
                            if (in_pwr > max_pwr) begin
                                max_pwr <= in_pwr;
                                pk_bin  <= in_bin[6:0];
                            end
                        end

                        if (in_last) begin
                            fft_count_ok <= (bin_cnt == 11'd1023);
                            med_log2     <= 14'd0;
                            bit_pos      <= 4'd13;
                            state        <= ST_MED_INIT;
                        end
                    end
                end

                ST_MED_INIT: begin
                    cand_log2 <= med_log2 | (14'd1 << bit_pos);
                    scan_idx  <= BIN_MIN[6:0];
                    ge_cnt    <= 7'd0;
                    scan_vld  <= 1'b0;
                    state     <= ST_MED_SCAN;
                end

                ST_MED_SCAN: begin
                    if (scan_vld && (scan_val >= cand_log2))
                        ge_cnt <= ge_cnt + 7'd1;

                    scan_val <= log_mem[scan_idx];
                    scan_vld <= 1'b1;

                    if (scan_idx == BIN_MAX[6:0])
                        state <= ST_MED_LAST;
                    else
                        scan_idx <= scan_idx + 7'd1;
                end

                ST_MED_LAST: begin
                    if (med_final_cnt >= HALF_CNT)
                        med_log2 <= cand_log2;

                    if (bit_pos == 4'd0) begin
                        state <= ST_NEIGH_L;
                    end else begin
                        bit_pos <= bit_pos - 4'd1;
                        state   <= ST_MED_INIT;
                    end
                end

                ST_NEIGH_L: begin
                    L_left      <= log_mem[pk_bin - 7'd1];
                    inv_cos_q12 <= inv_cos_lut[ang_clamped];
                    state       <= ST_NEIGH_C;
                end

                ST_NEIGH_C: begin
                    L_center <= log_mem[pk_bin];
                    state    <= ST_NEIGH_R;
                end

                ST_NEIGH_R: begin
                    L_right <= log_mem[pk_bin + 7'd1];
                    state   <= ST_SNR_INTERP;
                end

                ST_SNR_INTERP: begin
                    peak_snr_q8  <= snr_calc_q8;
                    target_valid <= (max_pwr != 54'd0) && (snr_calc_q8 >= SNR_THRESH_Q8);
                    delta_neg    <= parab_neg;

                    if (parab_den == 15'd0) begin
                        delta_mag <= 4'd0;
                        state     <= ST_DOPPLER_SETUP;
                    end else begin
                        div_rem     <= 27'd0;
                        div_quot    <= {parab_num18, 18'd0};
                        div_divisor <= {12'd0, parab_den};
                        div_cnt     <= 6'd18;
                        state       <= ST_INTERP_DIV;
                    end
                end

                ST_INTERP_DIV: begin
                    if (!rem_sub[27]) begin
                        div_rem  <= rem_sub[26:0];
                        div_quot <= {div_quot[34:0], 1'b1};
                    end else begin
                        div_rem  <= rem_next[26:0];
                        div_quot <= {div_quot[34:0], 1'b0};
                    end

                    if (div_cnt == 6'd1) begin
                        state <= ST_DOPPLER_SETUP;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_DOPPLER_SETUP: begin
                    if (parab_den == 15'd0)
                        delta_mag <= 4'd0;
                    else if (div_quot[17:0] > 18'd8)
                        delta_mag <= 4'd8;
                    else
                        delta_mag <= div_quot[3:0];

                    div_rem     <= 27'd0;
                    div_quot    <= dopp_num36;
                    div_divisor <= fc_khz_now;
                    div_cnt     <= 6'd36;
                    state       <= ST_DOPPLER_DIV;
                end

                ST_DOPPLER_DIV: begin
                    if (!rem_sub[27]) begin
                        div_rem  <= rem_sub[26:0];
                        div_quot <= {div_quot[34:0], 1'b1};
                    end else begin
                        div_rem  <= rem_next[26:0];
                        div_quot <= {div_quot[34:0], 1'b0};
                    end

                    if (div_cnt == 6'd1) begin
                        peak_bin_q4 <= delta_neg
                                       ? ({5'd0, pk_bin, 4'd0} - {12'd0, delta_mag})
                                       : ({5'd0, pk_bin, 4'd0} + {12'd0, delta_mag});
                        state <= ST_VEL_MUL1;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_VEL_MUL1: begin
                    k_doppler_q24 <= div_quot[15:0];
                    vel_prod1     <= peak_bin_q4[11:0] * inv_cos_q12;
                    state         <= ST_VEL_MUL2;
                end

                ST_VEL_MUL2: begin
                    vel_prod2 <= vel_prod1 * k_doppler_q24;
                    state     <= ST_DONE;
                end

                ST_DONE: begin
                    if (!target_valid)
                        speed_cms <= 16'sd0;
                    else if (|vel_cms_raw[19:15])
                        speed_cms <= 16'sd32767;
                    else
                        speed_cms <= $signed({1'b0, vel_cms_raw[14:0]});

                    done  <= 1'b1;
                    state <= ST_COLLECT;
                end

                default: state <= ST_COLLECT;
            endcase
        end
    end

endmodule