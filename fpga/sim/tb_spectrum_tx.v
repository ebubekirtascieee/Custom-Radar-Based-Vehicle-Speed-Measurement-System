// Testbench: UART_Controller + Tx_HIL_Parser + Spectrum_Tx with the same TX glue
// as Main.v.  Writes every byte seen on the tx line to tb_spectrum_tx.bytes.
// Run: fpga/sim/run_spectrum_tb.sh
`timescale 1ns / 1ps
module tb;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;                       // 100 MHz

    reg  [53:0] pwr_data = 0;
    reg  [9:0]  pwr_bin  = 0;
    reg         pwr_valid = 0;
    reg         det_done = 0, pkt_crc_err = 0;
    reg  [15:0] frame_id = 0, reserved = 0;

    wire tx, tx_busy, tx_done;
    wire [7:0] rx_data; wire rx_valid, rx_frame_err;
    wire [7:0] tx_data; wire tx_start;
    wire tx_pkt_busy, tx_pkt_done;

    UART_Controller UART1 (.clk(clk), .rst(rst), .rx(1'b1), .rx_data(rx_data), .rx_valid(rx_valid),
        .rx_frame_err(rx_frame_err), .tx_data(tx_data), .tx_start(tx_start), .tx(tx),
        .tx_busy(tx_busy), .tx_done(tx_done));

    // ---- glue copied from Main.v ----
    wire       reply_trigger = det_done | pkt_crc_err;
    wire [7:0] reply_status  = {4'b0000, 1'b0, 1'b0, pkt_crc_err, det_done};
    wire [7:0] spec_tx_data; wire spec_tx_start, spec_busy, spec_sending, spec_sent;
    wire [7:0] tel_tx_data;  wire tel_tx_start;
    reg reply_pend; reg [7:0] pend_status;
    wire tel_send = (reply_trigger | reply_pend) & ~spec_sending;
    always @(posedge clk) begin
        if (rst) begin reply_pend <= 0; pend_status <= 0; end
        else if (reply_trigger & spec_sending) begin reply_pend <= 1; pend_status <= reply_status; end
        else if (tel_send & ~tx_pkt_busy & ~tx_busy) reply_pend <= 0;
    end
    Spectrum_Tx #(.NBINS_LOG2(7)) SPEC_TX1 (.clk(clk), .rst(rst), .pwr_data(pwr_data), .pwr_bin(pwr_bin),
        .pwr_valid(pwr_valid), .frame_done(det_done), .enable(reserved[15]), .frame_id(frame_id),
        .go(~tx_pkt_busy & ~reply_trigger & ~reply_pend), .tx_data(spec_tx_data), .tx_start(spec_tx_start),
        .tx_busy(tx_busy), .tx_done(tx_done), .busy(spec_busy), .sending(spec_sending), .sent(spec_sent));
    assign tx_data  = spec_sending ? spec_tx_data : tel_tx_data;
    assign tx_start = spec_tx_start | tel_tx_start;
    Tx_HIL_Parser TX_PARSER1 (.clk(clk), .rst(rst), .send_start(tel_send), .frame_id(frame_id),
        .speed_cms(16'sd2778), .peak_bin_q4(16'd400), .peak_snr_q8(16'd5000), .range_cm(16'd0),
        .status(reply_pend ? pend_status : reply_status), .tx_data(tel_tx_data), .tx_start(tel_tx_start),
        .tx_busy(tx_busy), .tx_done(tx_done), .busy(tx_pkt_busy), .done(tx_pkt_done));
    // ---------------------------------

    // UART receiver model on the tx line (921600 baud = 1085.07 ns/bit)
    integer fd;
    real BIT = 1.0e9 / 921600.0;
    reg [7:0] b; integer i;
    initial begin
        fd = $fopen("tb_spectrum_tx.bytes", "w");
        forever begin
            @(negedge tx);
            #(BIT * 1.5);
            for (i = 0; i < 8; i = i + 1) begin b[i] = tx; #(BIT); end
            $fwrite(fd, "%02x\n", b);
        end
    end

    // Power value for frame f, bin k (bin 0 = 0, peak around bin 40 + f)
    function [53:0] pval;
        input integer f, k;
        reg [53:0] base;
        begin
            if (k == 0) pval = 0;
            else begin
                base = 54'd1000 + k * k * 37 + f * 11;
                if (k == 40 + f) base = base << 20;
                pval = base;
            end
        end
    endfunction

    task frame(input integer f, input en);
        integer k;
        begin
            frame_id = 16'h1000 + f;
            reserved = en ? 16'h8000 : 16'h0000;
            for (k = 0; k < 1024; k = k + 1) begin
                @(posedge clk); pwr_valid <= 1; pwr_bin <= k; pwr_data <= pval(f, k);
                @(posedge clk); pwr_valid <= 0;                 // 1 bin every 2 clocks
            end
            repeat (200) @(posedge clk);                       // CFAR latency
            @(posedge clk); det_done <= 1;
            @(posedge clk); det_done <= 0;
        end
    endtask

    initial begin
        repeat (10) @(posedge clk); rst <= 0;
        frame(0, 1);
        #(BIT * 10 * 300);
        frame(1, 0);                                           // not requested
        #(BIT * 10 * 30);
        frame(2, 1);
        // CRC-error reply while the spectrum packet is still going out -> held, not lost
        #(BIT * 10 * 100);
        @(posedge clk); pkt_crc_err <= 1; @(posedge clk); pkt_crc_err <= 0;
        #(BIT * 10 * 320);
        $fclose(fd);
        $finish;
    end
endmodule
