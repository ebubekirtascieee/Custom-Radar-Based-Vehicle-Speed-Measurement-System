//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 28.11.2026 15:23:43
// Design Name: FPGA_DSP_Engine
// Module Name: VGA_FFT_Display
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

module VGA_FFT_Display (
    input  wire        clk,
    input  wire        rst,

    // Basys 3 Pushbuttons (Active-High)
    input  wire        btn_up,     // T18 (BTNU): Shift power axis UP
    input  wire        btn_down,   // U18 (BTNC): Shift power axis DOWN
    input  wire        btn_left,   // W19 (BTNL): Reset offset & zoom
    input  wire        btn_right,  // T17 (BTNR): Toggle 1x / 2x vertical zoom

    // From FFT_Power_Stage (PWR1)
    input  wire [53:0] pwr_data,
    input  wire [9:0]  pwr_bin,
    input  wire        pwr_valid,

    // From Radar_Target_Detector (DET1)
    input  wire [15:0] peak_bin_q4,
    input  wire        target_valid,
    input  wire        frame_done,

    // From VGA_Controller (VGA_CTRL1)
    input  wire        pix_ce,
    input  wire [9:0]  pixel_x,
    input  wire [9:0]  pixel_y,
    input  wire        video_on,
    input  wire        frame_tick,

    // 12-bit RGB outputs (4-bit per channel on Basys 3)
    output reg  [3:0]  vga_r,
    output reg  [3:0]  vga_g,
    output reg  [3:0]  vga_b
);

    // Centered 512 x 432 plot area (128 bins x 4 px wide, 0..432 px tall)
    localparam [9:0] PLOT_X0     = 10'd64,
                     PLOT_X1     = 10'd576,  // exclusive: 64..575
                     PLOT_Y_TOP  = 10'd24,
                     PLOT_Y_BOT  = 10'd455,  // inclusive: 24..455 (432 rows)
                     RULER_Y_TOP = 10'd458,
                     RULER_Y_BOT = 10'd467;  // inclusive: 10 px tall ruler
    localparam [8:0] PLOT_HEIGHT = 9'd432;

    localparam signed [9:0] OFF_MIN = -10'sd384,
                            OFF_MAX =  10'sd384;

    // 2-bank ping-pong buffer: bank 0 = [0..127], bank 1 = [128..255]
    (* ram_style = "distributed" *) reg [8:0] bar_mem [0:255];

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

    // round(8 * log2(1 + idx/16)) for 4-bit mantissa -> <= 1 px error
    function [3:0] log2_px_lut;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  log2_px_lut = 4'd0;
                4'd1:  log2_px_lut = 4'd1;
                4'd2:  log2_px_lut = 4'd1;
                4'd3:  log2_px_lut = 4'd2;
                4'd4:  log2_px_lut = 4'd3;
                4'd5:  log2_px_lut = 4'd3;
                4'd6:  log2_px_lut = 4'd4;
                4'd7:  log2_px_lut = 4'd4;
                4'd8:  log2_px_lut = 4'd5;
                4'd9:  log2_px_lut = 4'd5;
                4'd10: log2_px_lut = 4'd6;
                4'd11: log2_px_lut = 4'd6;
                4'd12: log2_px_lut = 4'd6;
                4'd13: log2_px_lut = 4'd7;
                4'd14: log2_px_lut = 4'd7;
                4'd15: log2_px_lut = 4'd8;
            endcase
        end
    endfunction

    // -------------------------------------------------------------------------
    // 1. Button Synchronizer, Debouncer (~10.5 ms) & Hold-to-Repeat
    // -------------------------------------------------------------------------
    wire [3:0] btn_raw = {btn_right, btn_left, btn_down, btn_up};
    reg  [3:0] btn_sync1, btn_sync2, btn_deb, btn_deb_prev;
    reg  [19:0] deb_cnt [0:3];

    reg  signed [9:0] y_offset;
    reg               zoom_2x;
    reg  [4:0]        rep_cnt;

    wire [3:0] btn_rise = btn_deb & ~btn_deb_prev;
    wire signed [9:0] step_sz = zoom_2x ? 10'sd8 : 10'sd16;

    integer k;
    always @(posedge clk) begin
        if (rst) begin
            btn_sync1    <= 4'd0;
            btn_sync2    <= 4'd0;
            btn_deb      <= 4'd0;
            btn_deb_prev <= 4'd0;
            for (k = 0; k < 4; k = k + 1)
                deb_cnt[k] <= 20'd0;
            y_offset <= 10'sd0;
            zoom_2x  <= 1'b0;
            rep_cnt  <= 5'd0;
        end else begin
            btn_sync1    <= btn_raw;
            btn_sync2    <= btn_sync1;
            btn_deb_prev <= btn_deb;

            for (k = 0; k < 4; k = k + 1) begin
                if (btn_sync2[k] == btn_deb[k]) begin
                    deb_cnt[k] <= 20'd0;
                end else if (&deb_cnt[k]) begin
                    btn_deb[k] <= btn_sync2[k];
                    deb_cnt[k] <= 20'd0;
                end else begin
                    deb_cnt[k] <= deb_cnt[k] + 20'd1;
                end
            end

            // Left button: instant reset to default view
            if (btn_rise[2]) begin
                y_offset <= 10'sd0;
                zoom_2x  <= 1'b0;
                rep_cnt  <= 5'd0;
            end else begin
                // Right button: toggle 1x / 2x vertical scale
                if (btn_rise[3])
                    zoom_2x <= ~zoom_2x;

                // Up / Down tap + hold auto-repeat (~400 ms delay, ~84 ms repeat)
                if (btn_rise[0]) begin
                    y_offset <= ((y_offset + step_sz) > OFF_MAX) ? OFF_MAX : (y_offset + step_sz);
                    rep_cnt  <= 5'd24;
                end else if (btn_rise[1]) begin
                    y_offset <= ((y_offset - step_sz) < OFF_MIN) ? OFF_MIN : (y_offset - step_sz);
                    rep_cnt  <= 5'd24;
                end else if (frame_tick) begin
                    if (btn_deb[0] && !btn_deb[1]) begin
                        if (rep_cnt == 5'd0) begin
                            y_offset <= ((y_offset + step_sz) > OFF_MAX) ? OFF_MAX : (y_offset + step_sz);
                            rep_cnt  <= 5'd5;
                        end else begin
                            rep_cnt <= rep_cnt - 5'd1;
                        end
                    end else if (btn_deb[1] && !btn_deb[0]) begin
                        if (rep_cnt == 5'd0) begin
                            y_offset <= ((y_offset - step_sz) < OFF_MIN) ? OFF_MIN : (y_offset - step_sz);
                            rep_cnt  <= 5'd5;
                        end else begin
                            rep_cnt <= rep_cnt - 5'd1;
                        end
                    end else begin
                        rep_cnt <= 5'd0;
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 2. 2-Stage 54-bit Power -> 9-bit Log2 Height Writer (Back Buffer)
    // -------------------------------------------------------------------------
    reg        disp_bank;
    reg        has_frame;
    reg        swap_pending;
    reg [6:0]  pend_peak_bin;
    reg        pend_target_valid;
    reg [6:0]  disp_peak_bin;
    reg        disp_target_valid;

    reg [53:0] s1_pwr;
    reg [5:0]  s1_msb;
    reg [6:0]  s1_bin;
    reg        s1_vld;

    wire [53:0] s1_shifted = (s1_msb >= 6'd4)
                             ? (s1_pwr >> (s1_msb - 6'd4))
                             : (s1_pwr << (6'd4 - s1_msb));
    wire [9:0]  bar_h_sum  = {1'b0, s1_msb, 3'd0} + {6'd0, log2_px_lut(s1_shifted[3:0])};
    wire [8:0]  bar_h_wr   = (s1_pwr == 54'd0)         ? 9'd0 :
                             (bar_h_sum > PLOT_HEIGHT) ? PLOT_HEIGHT :
                                                         bar_h_sum[8:0];

    wire [15:0] peak_bin_rnd = peak_bin_q4 + 16'd8;

    always @(posedge clk) begin
        if (s1_vld)
            bar_mem[{~disp_bank, s1_bin}] <= bar_h_wr;
    end

    always @(posedge clk) begin
        if (rst) begin
            disp_bank         <= 1'b0;
            has_frame         <= 1'b0;
            swap_pending      <= 1'b0;
            pend_peak_bin     <= 7'd0;
            pend_target_valid <= 1'b0;
            disp_peak_bin     <= 7'd0;
            disp_target_valid <= 1'b0;
            s1_pwr            <= 54'd0;
            s1_msb            <= 6'd0;
            s1_bin            <= 7'd0;
            s1_vld            <= 1'b0;
        end else begin
            s1_vld <= 1'b0;
            if (pwr_valid && (pwr_bin < 10'd128)) begin
                s1_pwr <= pwr_data;
                s1_msb <= find_msb54(pwr_data);
                s1_bin <= pwr_bin[6:0];
                s1_vld <= 1'b1;
            end

            if (frame_done) begin
                pend_peak_bin     <= (peak_bin_rnd[15:4] > 12'd127) ? 7'd127 : peak_bin_rnd[10:4];
                pend_target_valid <= target_valid;
                swap_pending      <= 1'b1;
            end

            if (frame_tick && swap_pending) begin
                disp_bank         <= ~disp_bank;
                disp_peak_bin     <= pend_peak_bin;
                disp_target_valid <= pend_target_valid;
                has_frame         <= 1'b1;
                swap_pending      <= 1'b0;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. Front-Buffer Read, Vertical Pan/Zoom & 100 Hz Alternating Ruler
    // -------------------------------------------------------------------------
    wire       in_plot_x  = (pixel_x >= PLOT_X0) && (pixel_x < PLOT_X1);
    wire       in_plot_y  = (pixel_y >= PLOT_Y_TOP) && (pixel_y <= PLOT_Y_BOT);
    wire       in_ruler_y = (pixel_y >= RULER_Y_TOP) && (pixel_y <= RULER_Y_BOT);
    wire [8:0] plot_x     = pixel_x - PLOT_X0;
    wire [6:0] bin_idx    = plot_x[8:2];
    wire [1:0] bar_subx   = plot_x[1:0];
    wire [8:0] dist_bot   = PLOT_Y_BOT - pixel_y;

    reg [8:0] bar_h_rd;

    always @(posedge clk) begin
        bar_h_rd <= bar_mem[{disp_bank, bin_idx}];
    end

    // Apply signed vertical offset + optional 2x scale, clamped to [0..432]
    wire signed [10:0] h_pre    = $signed({2'b00, bar_h_rd}) + $signed({y_offset[9], y_offset});
    wire        [10:0] h_scaled = zoom_2x ? {h_pre[9:0], 1'b0} : {1'b0, h_pre[9:0]};
    wire        [8:0]  bar_h_disp = ((bar_h_rd == 9'd0) || h_pre[10]) ? 9'd0 :
                                    (h_scaled > 11'd432)              ? PLOT_HEIGHT :
                                                                        h_scaled[8:0];

    // Exact 100 Hz ruler: block_idx = floor(plot_x * 25 / 1024)
    wire [13:0] freq_x25     = {1'b0, plot_x, 4'd0} + {2'b00, plot_x, 3'd0} + {5'd0, plot_x};
    wire        ruler_is_odd = freq_x25[10];
    wire        ruler_mark   = (plot_x == 9'd205) || (plot_x == 9'd206) ||
                               (plot_x == 9'd410) || (plot_x == 9'd411);

    wire draw_bar   = video_on && has_frame && in_plot_x && in_plot_y &&
                      (bar_subx != 2'd3) && (dist_bot < bar_h_disp);
    wire draw_ruler = video_on && in_plot_x && in_ruler_y;
    wire is_peak    = disp_target_valid && (bin_idx == disp_peak_bin);

    always @(posedge clk) begin
        if (rst) begin
            vga_r <= 4'h0;
            vga_g <= 4'h0;
            vga_b <= 4'h0;
        end else if (pix_ce) begin
            if (draw_bar) begin
                if (is_peak) begin
                    vga_r <= 4'h0;
                    vga_g <= 4'hF;
                    vga_b <= 4'h0;
                end else begin
                    vga_r <= 4'hF;
                    vga_g <= 4'hF;
                    vga_b <= 4'hF;
                end
            end else if (draw_ruler) begin
                if (ruler_mark) begin
                    vga_r <= 4'hF;
                    vga_g <= 4'hF;
                    vga_b <= 4'h0;  // Yellow 500 Hz / 1000 Hz markers
                end else if (ruler_is_odd) begin
                    vga_r <= 4'h0;
                    vga_g <= 4'hF;
                    vga_b <= 4'hF;  // Cyan (100-200, 300-400, 500-600... Hz)
                end else begin
                    vga_r <= 4'hF;
                    vga_g <= 4'h0;
                    vga_b <= 4'h0;  // Red (0-100, 200-300, 400-500... Hz)
                end
            end else begin
                vga_r <= 4'h0;
                vga_g <= 4'h0;
                vga_b <= 4'h0;
            end
        end
    end

endmodule