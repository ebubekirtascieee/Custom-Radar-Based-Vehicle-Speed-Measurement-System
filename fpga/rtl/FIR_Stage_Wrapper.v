//////////////////////////////////////////////////////////////////////////////////
// Company: Ozyegin University
// Engineer: Ebubekir Tasci
// 
// Create Date: 27.11.2026 19:24:40
// Design Name: FIR_Stage_Wrapper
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

module FIR_Stage_Wrapper (
    input  wire               clk,
    input  wire               rst,
    input  wire               flush,
    input  wire               cic_active,

    input  wire signed [15:0] s_axis_tdata,
    input  wire               s_axis_tvalid,
    input  wire               s_axis_tlast,
    output wire               s_axis_tready,

    output reg  signed [15:0] m_axis_tdata,
    output reg                m_axis_tvalid,
    output reg                m_axis_tlast,
    input  wire               m_axis_tready,

    output reg                cfg_set_active,
    output reg                cfg_done,
    output reg                frame_done
);

    localparam [1:0] ST_RST      = 2'd0,
                     ST_WAIT_RST = 2'd1,
                     ST_SEND_CFG = 2'd2,
                     ST_RUN      = 2'd3;

    reg [1:0] state;
    reg [3:0] rst_cnt;
    reg       fir_aresetn;
    reg       cfg_tvalid;
    reg [7:0] cfg_tdata;

    wire        cfg_tready;
    wire        fir_s_tready;
    wire        fir_m_tvalid;
    wire        fir_m_tlast;
    wire [39:0] fir_m_tdata;

    wire fir_m_tready    = (!m_axis_tvalid || m_axis_tready);
    assign s_axis_tready = (state == ST_RUN) ? fir_s_tready : 1'b0;

    wire signed [32:0] fir_raw = $signed(fir_m_tdata[32:0]);
    wire signed [32:0] fir_rnd = (fir_raw + 33'sd32768) >>> 16;
    wire signed [15:0] fir_sat = (!fir_rnd[32] && (|fir_rnd[31:15]))  ?  16'sd32767 :
                                 ( fir_rnd[32] && !(&fir_rnd[31:15])) ? -16'sd32768 :
                                                                         fir_rnd[15:0];

    fir_lpf_63 u_fir_ip (
        .aclk                 (clk),
        .aresetn              (fir_aresetn),
        .s_axis_data_tvalid   ((state == ST_RUN) ? s_axis_tvalid : 1'b0),
        .s_axis_data_tready   (fir_s_tready),
        .s_axis_data_tlast    (s_axis_tlast),
        .s_axis_data_tdata    (s_axis_tdata),
        .s_axis_config_tvalid (cfg_tvalid),
        .s_axis_config_tready (cfg_tready),
        .s_axis_config_tdata  (cfg_tdata),
        .m_axis_data_tvalid   (fir_m_tvalid),
        .m_axis_data_tready   (fir_m_tready),
        .m_axis_data_tlast    (fir_m_tlast),
        .m_axis_data_tdata    (fir_m_tdata)
    );

    always @(posedge clk) begin
        if (rst || flush) begin
            state          <= ST_RST;
            rst_cnt        <= 4'd0;
            fir_aresetn    <= 1'b0;
            cfg_tvalid     <= 1'b0;
            cfg_tdata      <= 8'd0;
            cfg_done       <= 1'b0;
            frame_done     <= 1'b0;
            m_axis_tdata   <= 16'sd0;
            m_axis_tvalid  <= 1'b0;
            m_axis_tlast   <= 1'b0;
            if (rst)
                cfg_set_active <= 1'b0;
        end else begin
            frame_done <= m_axis_tvalid && m_axis_tready && m_axis_tlast;

            case (state)
                ST_RST: begin
                    fir_aresetn <= 1'b0;
                    if (rst_cnt == 4'd7) begin
                        fir_aresetn <= 1'b1;
                        rst_cnt     <= 4'd0;
                        state       <= ST_WAIT_RST;
                    end else begin
                        rst_cnt <= rst_cnt + 4'd1;
                    end
                end

                ST_WAIT_RST: begin
                    if (rst_cnt == 4'd3) begin
                        cfg_tdata  <= {7'd0, cic_active};
                        cfg_tvalid <= 1'b1;
                        state      <= ST_SEND_CFG;
                    end else begin
                        rst_cnt <= rst_cnt + 4'd1;
                    end
                end

                ST_SEND_CFG: begin
                    if (cfg_tvalid && cfg_tready) begin
                        cfg_tvalid     <= 1'b0;
                        cfg_set_active <= cfg_tdata[0];
                        cfg_done       <= 1'b1;
                        state          <= ST_RUN;
                    end
                end

                ST_RUN: begin
                    if (fir_m_tready) begin
                        m_axis_tvalid <= fir_m_tvalid;
                        m_axis_tlast  <= fir_m_tlast;
                        if (fir_m_tvalid)
                            m_axis_tdata <= fir_sat;
                    end
                end

                default: state <= ST_RST;
            endcase
        end
    end

endmodule