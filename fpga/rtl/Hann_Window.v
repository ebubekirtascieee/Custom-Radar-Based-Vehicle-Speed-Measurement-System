//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 28.11.2026 12:45:40
// Design Name: FPGA_DSP_Engine
// Module Name: Hann_Window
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

module Hann_Window #(
    parameter integer FRAME_LOG2 = 10,
    parameter         MEM_FILE   = "hann_window_512.mem"
)(
    input  wire               clk,
    input  wire               rst,
    input  wire               flush,

    input  wire signed [15:0] s_axis_tdata,
    input  wire               s_axis_tvalid,
    input  wire               s_axis_tlast,
    output wire               s_axis_tready,

    output reg  signed [15:0] m_axis_tdata,
    output reg                m_axis_tvalid,
    output reg                m_axis_tlast,
    input  wire               m_axis_tready,

    output reg                frame_done
);

    localparam integer FRAME_LEN = (1 << FRAME_LOG2);
    localparam integer HALF_LEN  = (1 << (FRAME_LOG2 - 1));

    (* rom_style = "block" *) reg [15:0] hann_rom [0:HALF_LEN-1];

    initial begin
        $readmemh(MEM_FILE, hann_rom);
    end

    wire pipe_en = (!m_axis_tvalid || m_axis_tready);
    assign s_axis_tready = pipe_en;

    reg  [FRAME_LOG2-1:0] sample_idx;
    wire [FRAME_LOG2-2:0] rom_addr = sample_idx[FRAME_LOG2-1]
                                     ? ~sample_idx[FRAME_LOG2-2:0]
                                     :  sample_idx[FRAME_LOG2-2:0];

    reg  [15:0]        s1_coeff;
    reg  signed [15:0] s1_data;
    reg                s1_valid;
    reg                s1_last;

    reg  signed [31:0] s2_prod;
    reg                s2_valid;
    reg                s2_last;

    wire signed [31:0] prod_rnd = (s2_prod + 32'sd16384) >>> 15;
    wire signed [15:0] prod_sat = (!prod_rnd[31] && (|prod_rnd[30:15]))  ?  16'sd32767 :
                                  ( prod_rnd[31] && !(&prod_rnd[30:15])) ? -16'sd32768 :
                                                                            prod_rnd[15:0];

    always @(posedge clk) begin
        if (pipe_en && s_axis_tvalid)
            s1_coeff <= hann_rom[rom_addr];
    end

    always @(posedge clk) begin
        if (pipe_en && s1_valid)
            s2_prod <= s1_data * $signed(s1_coeff);
    end

    always @(posedge clk) begin
        if (rst || flush) begin
            sample_idx    <= {FRAME_LOG2{1'b0}};
            s1_data       <= 16'sd0;
            s1_valid      <= 1'b0;
            s1_last       <= 1'b0;
            s2_valid      <= 1'b0;
            s2_last       <= 1'b0;
            m_axis_tdata  <= 16'sd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
            frame_done    <= 1'b0;
        end else begin
            frame_done <= m_axis_tvalid && m_axis_tready && m_axis_tlast;

            if (pipe_en) begin
                s1_valid <= s_axis_tvalid;
                s1_last  <= s_axis_tvalid ? s_axis_tlast : 1'b0;
                if (s_axis_tvalid) begin
                    s1_data <= s_axis_tdata;
                    if (s_axis_tlast || (sample_idx == FRAME_LEN - 1))
                        sample_idx <= {FRAME_LOG2{1'b0}};
                    else
                        sample_idx <= sample_idx + 1'b1;
                end

                s2_valid <= s1_valid;
                s2_last  <= s1_last;

                m_axis_tvalid <= s2_valid;
                m_axis_tlast  <= s2_last;
                if (s2_valid)
                    m_axis_tdata <= prod_sat;
            end
        end
    end

endmodule