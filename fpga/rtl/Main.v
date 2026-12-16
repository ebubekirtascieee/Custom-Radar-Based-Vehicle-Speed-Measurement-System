//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 10:46:51
// Design Name: FPGA_DSP_Engine
// Module Name: Main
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

module Main (
    input  wire        clk,
    input  wire        rst,
    input  wire        btn_up,
    input  wire        btn_down,
    input  wire        btn_left,
    input  wire        btn_right,
    input  wire        rx,
    output wire        tx,
    output wire [15:0] led,
    output wire [6:0]  seg,
    output wire        dp,
    output wire [3:0]  an,
    output wire [3:0]  vgaRed,
    output wire [3:0]  vgaGreen,
    output wire [3:0]  vgaBlue,
    output wire        Hsync,
    output wire        Vsync
);

    wire [7:0]         rx_data, flags, adc_bits, angle_deg;
    wire               rx_valid, rx_frame_err;
    wire               pkt_start, pkt_done, pkt_crc_err, pkt_busy;
    wire [3:0]         radar_mode;
    wire [15:0]        frame_id, sample_count, reserved, sample_idx;
    wire signed [15:0] sample_data;
    wire               sample_valid, sample_last;

    wire signed [15:0] cic_data;
    wire               cic_valid, cic_last, cic_active;
    wire [7:0]         active_ratio;
    wire [2:0]         cic_frac_bits;

    wire signed [15:0] dc_axis_tdata;
    wire               dc_axis_tvalid, dc_axis_tlast, dc_axis_tready;
    wire signed [15:0] dc_mean;
    wire               buf_full, dc_frame_done, dc_busy;

    wire signed [15:0] fir_axis_tdata;
    wire               fir_axis_tvalid, fir_axis_tlast, fir_axis_tready;
    wire               fir_cfg_set, fir_cfg_done, fir_frame_done;

    wire signed [15:0] hann_axis_tdata;
    wire               hann_axis_tvalid, hann_axis_tlast, hann_axis_tready;
    wire               hann_frame_done;

    wire signed [26:0] fft_axis_re, fft_axis_im;
    wire [9:0]         fft_axis_bin;
    wire               fft_axis_tvalid, fft_axis_tlast, fft_axis_tready;
    wire               fft_cfg_done, fft_err, fft_frame_done;

    wire [53:0]        pwr_axis_data;
    wire [9:0]         pwr_axis_bin;
    wire               pwr_axis_tvalid, pwr_axis_tlast, pwr_frame_done;

    wire signed [15:0] det_speed_cms;
    wire [15:0]        det_peak_bin_q4, det_peak_snr_q8;
    wire               det_target_valid, det_fft_ok, det_done;

    wire               vga_pix_ce, vga_video_on, vga_frame_tick;
    wire [9:0]         vga_pixel_x, vga_pixel_y;

    wire [7:0]         tx_data;
    wire               tx_start, tx_busy, tx_done;
    wire               tx_pkt_busy, tx_pkt_done;

    UART_Controller UART1 (
        .clk          (clk),
        .rst          (rst),
        .rx           (rx),
        .rx_data      (rx_data),
        .rx_valid     (rx_valid),
        .rx_frame_err (rx_frame_err),
        .tx_data      (tx_data),
        .tx_start     (tx_start),
        .tx           (tx),
        .tx_busy      (tx_busy),
        .tx_done      (tx_done)
    );

    HIL_Packet_Parser PARSER1 (
        .clk          (clk),
        .rst          (rst),
        .rx_data      (rx_data),
        .rx_valid     (rx_valid),
        .pkt_start    (pkt_start),
        .pkt_done     (pkt_done),
        .pkt_crc_err  (pkt_crc_err),
        .pkt_busy     (pkt_busy),
        .radar_mode   (radar_mode),
        .flags        (flags),
        .frame_id     (frame_id),
        .sample_count (sample_count),
        .adc_bits     (adc_bits),
        .angle_deg    (angle_deg),
        .reserved     (reserved),
        .sample_data  (sample_data),
        .sample_valid (sample_valid),
        .sample_last  (sample_last),
        .sample_idx   (sample_idx)
    );

    CIC_Decimator #(
        .FFT_LOG2 (10)
    ) CIC1 (
        .clk          (clk),
        .rst          (rst),
        .flush        (pkt_start),
        .cfg_override (1'b0),
        .cfg_ratio    (8'd25),
        .flags        (flags),
        .sample_count (sample_count),
        .adc_bits     (adc_bits),
        .in_data      (sample_data),
        .in_valid     (sample_valid),
        .in_last      (sample_last),
        .out_data     (cic_data),
        .out_valid    (cic_valid),
        .out_last     (cic_last),
        .active_ratio (active_ratio),
        .frac_bits    (cic_frac_bits),
        .cic_active   (cic_active)
    );

    Frame_Buffer_DC_Remover #(
        .FRAME_LOG2 (10)
    ) DC_REM1 (
        .clk            (clk),
        .rst            (rst),
        .flush          (pkt_start),
        .in_data        (cic_data),
        .in_valid       (cic_valid),
        .in_last        (cic_last),
        .read_start     (pkt_done),
        .m_axis_tdata   (dc_axis_tdata),
        .m_axis_tvalid  (dc_axis_tvalid),
        .m_axis_tlast   (dc_axis_tlast),
        .m_axis_tready  (dc_axis_tready),
        .dc_mean        (dc_mean),
        .buf_full       (buf_full),
        .frame_out_done (dc_frame_done),
        .busy           (dc_busy)
    );

    FIR_Stage_Wrapper FIR1 (
        .clk            (clk),
        .rst            (rst),
        .flush          (pkt_start),
        .cic_active     (cic_active),
        .s_axis_tdata   (dc_axis_tdata),
        .s_axis_tvalid  (dc_axis_tvalid),
        .s_axis_tlast   (dc_axis_tlast),
        .s_axis_tready  (dc_axis_tready),
        .m_axis_tdata   (fir_axis_tdata),
        .m_axis_tvalid  (fir_axis_tvalid),
        .m_axis_tlast   (fir_axis_tlast),
        .m_axis_tready  (fir_axis_tready),
        .cfg_set_active (fir_cfg_set),
        .cfg_done       (fir_cfg_done),
        .frame_done     (fir_frame_done)
    );

    Hann_Window #(
        .FRAME_LOG2 (10),
        .MEM_FILE   ("hann_window_512.mem")
    ) HANN1 (
        .clk           (clk),
        .rst           (rst),
        .flush         (pkt_start),
        .s_axis_tdata  (fir_axis_tdata),
        .s_axis_tvalid (fir_axis_tvalid),
        .s_axis_tlast  (fir_axis_tlast),
        .s_axis_tready (fir_axis_tready),
        .m_axis_tdata  (hann_axis_tdata),
        .m_axis_tvalid (hann_axis_tvalid),
        .m_axis_tlast  (hann_axis_tlast),
        .m_axis_tready (hann_axis_tready),
        .frame_done    (hann_frame_done)
    );

    FFT_Stage_Wrapper FFT1 (
        .clk           (clk),
        .rst           (rst),
        .flush         (pkt_start),
        .s_axis_re     (hann_axis_tdata),
        .s_axis_im     (16'sd0),
        .s_axis_tvalid (hann_axis_tvalid),
        .s_axis_tlast  (hann_axis_tlast),
        .s_axis_tready (hann_axis_tready),
        .m_axis_re     (fft_axis_re),
        .m_axis_im     (fft_axis_im),
        .m_axis_bin    (fft_axis_bin),
        .m_axis_tvalid (fft_axis_tvalid),
        .m_axis_tlast  (fft_axis_tlast),
        .m_axis_tready (fft_axis_tready),
        .cfg_done      (fft_cfg_done),
        .fft_err       (fft_err),
        .frame_done    (fft_frame_done)
    );

    FFT_Power_Stage PWR1 (
        .clk           (clk),
        .rst           (rst),
        .flush         (pkt_start),
        .s_axis_re     (fft_axis_re),
        .s_axis_im     (fft_axis_im),
        .s_axis_bin    (fft_axis_bin),
        .s_axis_tvalid (fft_axis_tvalid),
        .s_axis_tlast  (fft_axis_tlast),
        .s_axis_tready (fft_axis_tready),
        .m_axis_pwr    (pwr_axis_data),
        .m_axis_bin    (pwr_axis_bin),
        .m_axis_tvalid (pwr_axis_tvalid),
        .m_axis_tlast  (pwr_axis_tlast),
        .m_axis_tready (1'b1),
        .frame_done    (pwr_frame_done)
    );

    Radar_Target_Detector #(
        .BIN_MIN       (10'd6),
        .BIN_MAX       (10'd126),
        .SNR_THRESH_Q8 (16'd3584),
        .INV_COS_MEM   ("inv_cos_lut_90.mem")
    ) DET1 (
        .clk          (clk),
        .rst          (rst),
        .flush        (pkt_start),
        .in_pwr       (pwr_axis_data),
        .in_bin       (pwr_axis_bin),
        .in_valid     (pwr_axis_tvalid),
        .in_last      (pwr_axis_tlast),
        .flags        (flags),
        .angle_deg    (angle_deg),
        .speed_cms    (det_speed_cms),
        .peak_bin_q4  (det_peak_bin_q4),
        .peak_snr_q8  (det_peak_snr_q8),
        .target_valid (det_target_valid),
        .fft_count_ok (det_fft_ok),
        .done         (det_done)
    );

    Speed_SevenSeg_Display SEG1 (
        .clk          (clk),
        .rst          (rst),
        .speed_cms    (det_speed_cms),
        .target_valid (det_target_valid),
        .update_en    (det_done),
        .seg          (seg),
        .dp           (dp),
        .an           (an)
    );

    VGA_Controller VGA_CTRL1 (
        .clk        (clk),
        .rst        (rst),
        .pix_ce     (vga_pix_ce),
        .pixel_x    (vga_pixel_x),
        .pixel_y    (vga_pixel_y),
        .video_on   (vga_video_on),
        .frame_tick (vga_frame_tick),
        .hsync      (Hsync),
        .vsync      (Vsync)
    );

    VGA_FFT_Display VGA_DISP1 (
        .clk          (clk),
        .rst          (rst),
        .btn_up       (btn_up),
        .btn_down     (btn_down),
        .btn_left     (btn_left),
        .btn_right    (btn_right),
        .pwr_data     (pwr_axis_data),
        .pwr_bin      (pwr_axis_bin),
        .pwr_valid    (pwr_axis_tvalid),
        .peak_bin_q4  (det_peak_bin_q4),
        .target_valid (det_target_valid),
        .frame_done   (det_done),
        .pix_ce       (vga_pix_ce),
        .pixel_x      (vga_pixel_x),
        .pixel_y      (vga_pixel_y),
        .video_on     (vga_video_on),
        .frame_tick   (vga_frame_tick),
        .vga_r        (vgaRed),
        .vga_g        (vgaGreen),
        .vga_b        (vgaBlue)
    );

    reg ok_toggle, err_latch;

    always @(posedge clk) begin
        if (rst) begin
            ok_toggle <= 1'b0;
            err_latch <= 1'b0;
        end else begin
            if (det_done) begin
                ok_toggle <= ~ok_toggle;
                err_latch <= 1'b0;
            end
            if (pkt_crc_err || fft_err)
                err_latch <= 1'b1;
        end
    end

    wire       fft_ok        = det_fft_ok && !fft_err;
    wire       reply_trigger = det_done | pkt_crc_err;
    wire [7:0] reply_status  = {4'b0000, cic_active, 1'b0, pkt_crc_err, (det_done & det_target_valid)};

    // Spectrum streaming (packet C, 0xCC 0x78): opt-in per frame with
    // RESERVED[15] of the host header.  Sent right after the telemetry packet.
    wire [7:0] spec_tx_data;
    wire       spec_tx_start, spec_busy, spec_sending, spec_sent;
    wire [7:0] tel_tx_data;
    wire       tel_tx_start;

    // A reply that arrives while a spectrum packet owns the UART is held, not dropped
    reg reply_pend;
    reg [7:0] pend_status;
    wire tel_send = (reply_trigger | reply_pend) & ~spec_sending;
    always @(posedge clk) begin
        if (rst) begin
            reply_pend  <= 1'b0;
            pend_status <= 8'd0;
        end else if (reply_trigger & spec_sending) begin
            reply_pend  <= 1'b1;
            pend_status <= reply_status;
        end else if (tel_send & ~tx_pkt_busy & ~tx_busy) begin
            reply_pend  <= 1'b0;
        end
    end

    Spectrum_Tx #(
        .NBINS_LOG2 (7)
    ) SPEC_TX1 (
        .clk        (clk),
        .rst        (rst),
        .pwr_data   (pwr_axis_data),
        .pwr_bin    (pwr_axis_bin),
        .pwr_valid  (pwr_axis_tvalid),
        .frame_done (det_done),
        .enable     (reserved[15]),
        .frame_id   (frame_id),
        .go         (~tx_pkt_busy & ~reply_trigger & ~reply_pend),
        .tx_data    (spec_tx_data),
        .tx_start   (spec_tx_start),
        .tx_busy    (tx_busy),
        .tx_done    (tx_done),
        .busy       (spec_busy),
        .sending    (spec_sending),
        .sent       (spec_sent)
    );

    assign tx_data  = spec_sending ? spec_tx_data : tel_tx_data;
    assign tx_start = spec_tx_start | tel_tx_start;

    Tx_HIL_Parser TX_PARSER1 (
        .clk         (clk),
        .rst         (rst),
        .send_start  (tel_send),
        .frame_id    (frame_id),
        .speed_cms   (det_speed_cms),
        .peak_bin_q4 (det_peak_bin_q4),
        .peak_snr_q8 (det_peak_snr_q8),
        .range_cm    (16'd0),
        .status      (reply_pend ? pend_status : reply_status),
        .tx_data     (tel_tx_data),
        .tx_start    (tel_tx_start),
        .tx_busy     (tx_busy),
        .tx_done     (tx_done),
        .busy        (tx_pkt_busy),
        .done        (tx_pkt_done)
    );

    assign led = {active_ratio[5:0], det_target_valid, fft_ok,
                  radar_mode, fir_cfg_set, pkt_busy, err_latch, ok_toggle};

endmodule