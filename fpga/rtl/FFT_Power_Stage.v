//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 28.11.2026 13:22:40
// Design Name: FPGA_DSP_Engine
// Module Name: FFT_Power_Stage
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

module FFT_Power_Stage (
    input  wire               clk,
    input  wire               rst,
    input  wire               flush,

    input  wire signed [26:0] s_axis_re,
    input  wire signed [26:0] s_axis_im,
    input  wire [9:0]         s_axis_bin,
    input  wire               s_axis_tvalid,
    input  wire               s_axis_tlast,
    output wire               s_axis_tready,

    output reg  [53:0]        m_axis_pwr,
    output reg  [9:0]         m_axis_bin,
    output reg                m_axis_tvalid,
    output reg                m_axis_tlast,
    input  wire               m_axis_tready,

    output reg                frame_done
);

    wire pipe_en = (!m_axis_tvalid || m_axis_tready);
    assign s_axis_tready = pipe_en;

    reg signed [26:0] re_d1, im_d1;
    reg signed [53:0] re_sq, im_sq;

    reg [9:0] bin_d1, bin_d2;
    reg       vld_d1, vld_d2;
    reg       last_d1, last_d2;

    // Reset-free datapath registers for clean Artix-7 DSP48E1 packing
    always @(posedge clk) begin
        if (pipe_en) begin
            re_d1      <= s_axis_re;
            im_d1      <= s_axis_im;
            re_sq      <= re_d1 * re_d1;
            im_sq      <= im_d1 * im_d1;
            m_axis_pwr <= {1'b0, re_sq[52:0]} + {1'b0, im_sq[52:0]};
        end
    end

    always @(posedge clk) begin
        if (rst || flush) begin
            bin_d1        <= 10'd0;
            bin_d2        <= 10'd0;
            m_axis_bin    <= 10'd0;
            vld_d1        <= 1'b0;
            vld_d2        <= 1'b0;
            m_axis_tvalid <= 1'b0;
            last_d1       <= 1'b0;
            last_d2       <= 1'b0;
            m_axis_tlast  <= 1'b0;
            frame_done    <= 1'b0;
        end else begin
            frame_done <= m_axis_tvalid && m_axis_tready && m_axis_tlast;

            if (pipe_en) begin
                bin_d1        <= s_axis_bin;
                vld_d1        <= s_axis_tvalid;
                last_d1       <= s_axis_tvalid ? s_axis_tlast : 1'b0;

                bin_d2        <= bin_d1;
                vld_d2        <= vld_d1;
                last_d2       <= last_d1;

                m_axis_bin    <= bin_d2;
                m_axis_tvalid <= vld_d2;
                m_axis_tlast  <= last_d2;
            end
        end
    end

endmodule

