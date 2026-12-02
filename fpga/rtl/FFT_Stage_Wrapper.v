//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 28.11.2026 13:11:02
// Design Name: FPGA_DSP_Engine
// Module Name: FFT_Stage_Wrapper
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

module FFT_Stage_Wrapper (
    input  wire               clk,
    input  wire               rst,
    input  wire               flush,

    input  wire signed [15:0] s_axis_re,
    input  wire signed [15:0] s_axis_im,
    input  wire               s_axis_tvalid,
    input  wire               s_axis_tlast,
    output wire               s_axis_tready,

    output reg  signed [26:0] m_axis_re,
    output reg  signed [26:0] m_axis_im,
    output reg  [9:0]         m_axis_bin,
    output reg                m_axis_tvalid,
    output reg                m_axis_tlast,
    input  wire               m_axis_tready,

    output reg                cfg_done,
    output reg                fft_err,
    output reg                frame_done
);

    localparam [1:0] ST_RST      = 2'd0,
                     ST_WAIT_RST = 2'd1,
                     ST_SEND_CFG = 2'd2,
                     ST_RUN      = 2'd3;

    reg [1:0] state;
    reg [3:0] rst_cnt;
    reg       fft_aresetn;
    reg       cfg_tvalid;

    wire        cfg_tready;
    wire        fft_s_tready;
    wire [63:0] fft_m_tdata;
    wire [15:0] fft_m_tuser;
    wire        fft_m_tvalid;
    wire        fft_m_tlast;

    wire        ev_frame_started;
    wire        ev_tlast_unexpected;
    wire        ev_tlast_missing;
    wire        ev_status_halt;
    wire        ev_data_in_halt;
    wire        ev_data_out_halt;

    wire fft_m_tready    = (!m_axis_tvalid || m_axis_tready);
    assign s_axis_tready = (state == ST_RUN) ? fft_s_tready : 1'b0;

    fft_1024 u_fft_ip (
        .aclk                        (clk),
        .aresetn                     (fft_aresetn),
        .s_axis_config_tdata         (8'h01),
        .s_axis_config_tvalid        (cfg_tvalid),
        .s_axis_config_tready        (cfg_tready),
        .s_axis_data_tdata           ({s_axis_im, s_axis_re}),
        .s_axis_data_tvalid          ((state == ST_RUN) ? s_axis_tvalid : 1'b0),
        .s_axis_data_tready          (fft_s_tready),
        .s_axis_data_tlast           (s_axis_tlast),
        .m_axis_data_tdata           (fft_m_tdata),
        .m_axis_data_tuser           (fft_m_tuser),
        .m_axis_data_tvalid          (fft_m_tvalid),
        .m_axis_data_tready          (fft_m_tready),
        .m_axis_data_tlast           (fft_m_tlast),
        .event_frame_started         (ev_frame_started),
        .event_tlast_unexpected      (ev_tlast_unexpected),
        .event_tlast_missing         (ev_tlast_missing),
        .event_status_channel_halt   (ev_status_halt),
        .event_data_in_channel_halt  (ev_data_in_halt),
        .event_data_out_channel_halt (ev_data_out_halt)
    );

    always @(posedge clk) begin
        if (rst || flush) begin
            state         <= ST_RST;
            rst_cnt       <= 4'd0;
            fft_aresetn   <= 1'b0;
            cfg_tvalid    <= 1'b0;
            cfg_done      <= 1'b0;
            fft_err       <= 1'b0;
            frame_done    <= 1'b0;
            m_axis_re     <= 27'sd0;
            m_axis_im     <= 27'sd0;
            m_axis_bin    <= 10'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
        end else begin
            frame_done <= m_axis_tvalid && m_axis_tready && m_axis_tlast;

            if (ev_tlast_unexpected || ev_tlast_missing)
                fft_err <= 1'b1;

            case (state)
                ST_RST: begin
                    fft_aresetn <= 1'b0;
                    if (rst_cnt == 4'd7) begin
                        fft_aresetn <= 1'b1;
                        rst_cnt     <= 4'd0;
                        state       <= ST_WAIT_RST;
                    end else begin
                        rst_cnt <= rst_cnt + 4'd1;
                    end
                end

                ST_WAIT_RST: begin
                    if (rst_cnt == 4'd3) begin
                        cfg_tvalid <= 1'b1;
                        state      <= ST_SEND_CFG;
                    end else begin
                        rst_cnt <= rst_cnt + 4'd1;
                    end
                end

                ST_SEND_CFG: begin
                    if (cfg_tvalid && cfg_tready) begin
                        cfg_tvalid <= 1'b0;
                        cfg_done   <= 1'b1;
                        state      <= ST_RUN;
                    end
                end

                ST_RUN: begin
                    if (fft_m_tready) begin
                        m_axis_tvalid <= fft_m_tvalid;
                        m_axis_tlast  <= fft_m_tlast;
                        if (fft_m_tvalid) begin
                            m_axis_re  <= $signed(fft_m_tdata[26:0]);
                            m_axis_im  <= $signed(fft_m_tdata[58:32]);
                            m_axis_bin <= fft_m_tuser[9:0];
                        end
                    end
                end

                default: state <= ST_RST;
            endcase
        end
    end

endmodule