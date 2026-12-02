//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 18:31:49
// Design Name: FPGA_DSP_Engine
// Module Name: Frame_Buffer_DC_Remover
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

module Frame_Buffer_DC_Remover #(
    parameter integer FRAME_LOG2 = 10
)(
    input  wire               clk,
    input  wire               rst,
    input  wire               flush,

    input  wire signed [15:0] in_data,
    input  wire               in_valid,
    input  wire               in_last,
    input  wire               read_start,

    output reg  signed [15:0] m_axis_tdata,
    output reg                m_axis_tvalid,
    output reg                m_axis_tlast,
    input  wire               m_axis_tready,

    output reg  signed [15:0] dc_mean,
    output reg                buf_full,
    output reg                frame_out_done,
    output wire               busy
);

    localparam integer FRAME_LEN = (1 << FRAME_LOG2);
    localparam integer SUM_W     = 16 + FRAME_LOG2;

    localparam [1:0] ST_IDLE       = 2'd0,
                     ST_RD         = 2'd1,
                     ST_SUB        = 2'd2,
                     ST_WAIT_READY = 2'd3;

    (* ram_style = "block" *) reg signed [15:0] mem [0:FRAME_LEN-1];

    reg [FRAME_LOG2:0]       wr_cnt;
    reg signed [SUM_W-1:0]   sum_acc;
    reg [1:0]                state;
    reg [FRAME_LOG2-1:0]     rd_idx;
    reg signed [15:0]        rd_raw;

    assign busy = (state != ST_IDLE);

    wire signed [SUM_W-1:0] in_ext      = {{FRAME_LOG2{in_data[15]}}, in_data};
    wire signed [SUM_W-1:0] sum_rounded = sum_acc + $signed({{(SUM_W-FRAME_LOG2){1'b0}}, 1'b1, {(FRAME_LOG2-1){1'b0}}});
    wire signed [SUM_W-1:0] mean_calc   = sum_rounded >>> FRAME_LOG2;

    wire signed [16:0] diff_ext = $signed({rd_raw[15], rd_raw}) - $signed({dc_mean[15], dc_mean});
    wire signed [15:0] diff_sat = (diff_ext[16:15] == 2'b01) ?  16'sd32767 :
                                  (diff_ext[16:15] == 2'b10) ? -16'sd32768 :
                                                                diff_ext[15:0];

    always @(posedge clk) begin
        if (rst) begin
            wr_cnt         <= {(FRAME_LOG2+1){1'b0}};
            sum_acc        <= {SUM_W{1'b0}};
            buf_full       <= 1'b0;
            state          <= ST_IDLE;
            rd_idx         <= {FRAME_LOG2{1'b0}};
            rd_raw         <= 16'sd0;
            dc_mean        <= 16'sd0;
            m_axis_tdata   <= 16'sd0;
            m_axis_tvalid  <= 1'b0;
            m_axis_tlast   <= 1'b0;
            frame_out_done <= 1'b0;
        end else if (flush) begin
            wr_cnt         <= {(FRAME_LOG2+1){1'b0}};
            sum_acc        <= {SUM_W{1'b0}};
            buf_full       <= 1'b0;
            state          <= ST_IDLE;
            rd_idx         <= {FRAME_LOG2{1'b0}};
            m_axis_tvalid  <= 1'b0;
            m_axis_tlast   <= 1'b0;
            frame_out_done <= 1'b0;
        end else begin
            frame_out_done <= 1'b0;

            if (in_valid && !buf_full) begin
                mem[wr_cnt[FRAME_LOG2-1:0]] <= in_data;
                sum_acc <= sum_acc + in_ext;
                if (wr_cnt == FRAME_LEN - 1) begin
                    wr_cnt   <= FRAME_LEN;
                    buf_full <= 1'b1;
                end else begin
                    wr_cnt <= wr_cnt + 1'b1;
                end
            end

            case (state)
                ST_IDLE: begin
                    m_axis_tvalid <= 1'b0;
                    m_axis_tlast  <= 1'b0;
                    if (read_start && buf_full) begin
                        dc_mean <= mean_calc[15:0];
                        rd_idx  <= {FRAME_LOG2{1'b0}};
                        state   <= ST_RD;
                    end
                end

                ST_RD: begin
                    rd_raw <= mem[rd_idx];
                    state  <= ST_SUB;
                end

                ST_SUB: begin
                    m_axis_tdata  <= diff_sat;
                    m_axis_tvalid <= 1'b1;
                    m_axis_tlast  <= (rd_idx == FRAME_LEN - 1);
                    state         <= ST_WAIT_READY;
                end

                ST_WAIT_READY: begin
                    if (m_axis_tready) begin
                        m_axis_tvalid <= 1'b0;
                        m_axis_tlast  <= 1'b0;
                        if (rd_idx == FRAME_LEN - 1) begin
                            frame_out_done <= 1'b1;
                            state          <= ST_IDLE;
                        end else begin
                            rd_idx <= rd_idx + 1'b1;
                            state  <= ST_RD;
                        end
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule