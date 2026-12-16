//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Salih Burak Aydogdu
//
// Module Name: Spectrum_Tx
// Project Name: EE401
// Description:
//   Streams the FFT power spectrum that the FPGA computed (the same bins the
//   VGA display draws) to the host, so a PC dashboard can show the board's own
//   bins instead of a software re-computation.
//
//   Capture: every power sample with bin < NBINS is compressed to a 16-bit
//   pseudo-log2 value (Mitchell approximation) and written into a ping-pong
//   buffer.  Value = {2'b00, msb[5:0], mant[7:0]}, i.e. log2(P) ~ value / 256
//   (P = 0 -> 0).  Host: dB = value / 256 * 10*log10(2).
//
//   Packet C (FPGA -> HOST, RESP_SPECTRUM), sent after the 14-byte telemetry
//   packet of the same frame, only if the request bit was set in that frame:
//     0..1   SYNC      0xCC 0x78
//     2..3   FRAME_ID  uint16 LE
//     4..5   NBINS     uint16 LE  (bins 0 .. NBINS-1)
//     6..    BIN[k]    uint16 LE, k = 0 .. NBINS-1
//     last   CRC8      CRC-8/SMBUS over bytes 2 .. 6+2*NBINS-1
//   128 bins -> 263 bytes -> 2.85 ms at 921600 baud.
//////////////////////////////////////////////////////////////////////////////////

`timescale 1ns / 1ps

module Spectrum_Tx #(
    parameter integer NBINS_LOG2 = 7
)(
    input  wire        clk,
    input  wire        rst,

    // From FFT_Power_Stage
    input  wire [53:0] pwr_data,
    input  wire [9:0]  pwr_bin,
    input  wire        pwr_valid,

    // Frame control
    input  wire        frame_done,   // detector finished this frame (all bins seen)
    input  wire        enable,       // host requested the spectrum for this frame
    input  wire [15:0] frame_id,
    input  wire        go,           // telemetry transmitter idle -> may start sending

    // To UART_Controller (muxed in Main)
    output reg  [7:0]  tx_data,
    output reg         tx_start,
    input  wire        tx_busy,
    input  wire        tx_done,

    output wire        busy,         // a packet is pending or being sent
    output wire        sending,      // owns the UART TX (mux select in Main)
    output reg         sent          // one-cycle pulse after the CRC byte
);

    localparam integer NBINS     = 1 << NBINS_LOG2;
    localparam integer LAST_DATA = 6 + 2 * NBINS - 1;   // index of last bin byte
    localparam integer CRC_IDX   = 6 + 2 * NBINS;       // index of CRC byte

    // ---------------------------------------------------------------------
    // 1. Log compression pipeline (3 stages) and ping-pong capture buffer
    // ---------------------------------------------------------------------
    (* ram_style = "distributed" *) reg [15:0] mem [0:2*NBINS-1];

    function [5:0] find_msb54;
        input [53:0] val;
        integer i;
        begin
            find_msb54 = 6'd0;
            for (i = 0; i < 54; i = i + 1)
                if (val[i]) find_msb54 = i[5:0];
        end
    endfunction

    reg                  wbank;
    reg [53:0]           p1, p2;
    reg [NBINS_LOG2-1:0] b1, b2, b3;
    reg                  v1, v2, v3;
    reg [5:0]            msb2;
    reg [15:0]           val3;
    wire [53:0]          norm2 = p2 << (6'd53 - msb2);

    always @(posedge clk) begin
        p1 <= pwr_data;
        b1 <= pwr_bin[NBINS_LOG2-1:0];
        v1 <= pwr_valid && (pwr_bin < NBINS);

        p2   <= p1;
        b2   <= b1;
        v2   <= v1;
        msb2 <= find_msb54(p1);

        b3   <= b2;
        v3   <= v2;
        val3 <= (p2 == 54'd0) ? 16'd0 : {2'b00, msb2, norm2[52:45]};

        if (v3)
            mem[{wbank, b3}] <= val3;
    end

    // ---------------------------------------------------------------------
    // 2. Frame hand-off and packet FSM
    // ---------------------------------------------------------------------
    localparam [1:0] ST_IDLE = 2'd0,
                     ST_ARM  = 2'd1,
                     ST_LOAD = 2'd2,
                     ST_WAIT = 2'd3;

    reg [1:0]  state;
    reg        rbank;
    reg [15:0] lat_fid;
    reg [8:0]  byte_idx;
    reg [7:0]  crc_reg;

    assign busy    = (state != ST_IDLE);
    assign sending = (state == ST_LOAD) || (state == ST_WAIT);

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

    wire [8:0]  data_off = byte_idx - 9'd6;
    wire [15:0] rd_word  = mem[{rbank, data_off[NBINS_LOG2:1]}];

    reg [7:0] cur_byte;
    always @(*) begin
        case (byte_idx)
            9'd0:    cur_byte = 8'hCC;
            9'd1:    cur_byte = 8'h78;
            9'd2:    cur_byte = lat_fid[7:0];
            9'd3:    cur_byte = lat_fid[15:8];
            9'd4:    cur_byte = NBINS[7:0];
            9'd5:    cur_byte = NBINS[15:8];
            CRC_IDX: cur_byte = crc_reg;
            default: cur_byte = data_off[0] ? rd_word[15:8] : rd_word[7:0];
        endcase
    end

    always @(posedge clk) begin
        if (rst) begin
            state    <= ST_IDLE;
            wbank    <= 1'b0;
            rbank    <= 1'b1;
            lat_fid  <= 16'd0;
            byte_idx <= 9'd0;
            crc_reg  <= 8'd0;
            tx_data  <= 8'd0;
            tx_start <= 1'b0;
            sent     <= 1'b0;
        end else begin
            tx_start <= 1'b0;
            sent     <= 1'b0;

            case (state)
                ST_IDLE: begin
                    // Swap banks at the end of every frame; the finished bank
                    // stays stable while it is sent.  Frames that end while a
                    // packet is still going out are simply not sent.
                    if (frame_done && enable) begin
                        rbank   <= wbank;
                        wbank   <= ~wbank;
                        lat_fid <= frame_id;
                        state   <= ST_ARM;
                    end
                end

                // The telemetry packet starts on the same edge as frame_done,
                // so its busy flag is already high here; wait until it is done.
                ST_ARM: begin
                    if (go) begin
                        byte_idx <= 9'd0;
                        crc_reg  <= 8'd0;
                        state    <= ST_LOAD;
                    end
                end

                ST_LOAD: begin
                    if (!tx_busy) begin
                        tx_data  <= cur_byte;
                        tx_start <= 1'b1;
                        if (byte_idx >= 9'd2 && byte_idx <= LAST_DATA)
                            crc_reg <= crc8_next(crc_reg, cur_byte);
                        state <= ST_WAIT;
                    end
                end

                ST_WAIT: begin
                    if (tx_done) begin
                        if (byte_idx == CRC_IDX) begin
                            sent  <= 1'b1;
                            state <= ST_IDLE;
                        end else begin
                            byte_idx <= byte_idx + 9'd1;
                            state    <= ST_LOAD;
                        end
                    end
                end
            endcase
        end
    end

endmodule
