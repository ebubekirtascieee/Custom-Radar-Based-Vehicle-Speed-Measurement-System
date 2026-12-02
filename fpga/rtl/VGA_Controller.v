//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 10:46:51
// Design Name: FPGA_DSP_Engine
// Module Name: VGA_Controller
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

module VGA_Controller (
    input  wire       clk,
    input  wire       rst,

    output wire       pix_ce,
    output reg  [9:0] pixel_x,
    output reg  [9:0] pixel_y,
    output wire       video_on,
    output wire       frame_tick,

    output reg        hsync,
    output reg        vsync
);

    // 640x480 @ 59.52 Hz (25.000 MHz pixel enable from 100 MHz / 4)
    localparam [9:0] H_DISP  = 10'd640,
                     H_FP    = 10'd16,
                     H_SYNC  = 10'd96,
                     H_TOTAL = 10'd800;

    localparam [9:0] V_DISP  = 10'd480,
                     V_FP    = 10'd10,
                     V_SYNC  = 10'd2,
                     V_TOTAL = 10'd525;

    reg [1:0] div_cnt;

    assign pix_ce     = (div_cnt == 2'd3);
    assign video_on   = (pixel_x < H_DISP) && (pixel_y < V_DISP);
    assign frame_tick = pix_ce && (pixel_x == 10'd0) && (pixel_y == V_DISP);

    always @(posedge clk) begin
        if (rst) begin
            div_cnt <= 2'd0;
            pixel_x <= 10'd0;
            pixel_y <= 10'd0;
            hsync   <= 1'b1;
            vsync   <= 1'b1;
        end else begin
            div_cnt <= div_cnt + 2'd1;

            if (pix_ce) begin
                hsync <= !((pixel_x >= (H_DISP + H_FP)) &&
                           (pixel_x <  (H_DISP + H_FP + H_SYNC)));
                vsync <= !((pixel_y >= (V_DISP + V_FP)) &&
                           (pixel_y <  (V_DISP + V_FP + V_SYNC)));

                if (pixel_x == H_TOTAL - 10'd1) begin
                    pixel_x <= 10'd0;
                    if (pixel_y == V_TOTAL - 10'd1)
                        pixel_y <= 10'd0;
                    else
                        pixel_y <= pixel_y + 10'd1;
                end else begin
                    pixel_x <= pixel_x + 10'd1;
                end
            end
        end
    end

endmodule