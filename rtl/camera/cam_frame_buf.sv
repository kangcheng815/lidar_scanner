// 320x240 camera frame buffer with separate write (PCLK) and read (system)
// clocks. Same 65,536 + 11,264 split as rtl/ram_qvga.v; at DW = 12 (RGB444)
// it costs about 30 RAMB36, at DW = 16 (raw RGB565) about 38. 1-cycle read
// latency like ram_qvga.
`timescale 1ns / 1ps
module cam_frame_buf #(
    parameter int DW = 12
) (
    input  logic        wclk,
    input  logic        we,
    input  logic [16:0] waddr,
    input  logic [DW-1:0] wdata,
    input  logic        rclk,
    input  logic [16:0] raddr,
    output logic [DW-1:0] rdata
);
    localparam int HI_DEPTH = 320 * 240 - 65536;

    (* ram_style = "block" *) logic [DW-1:0] lo [0:65535];
    (* ram_style = "block" *) logic [DW-1:0] hi [0:HI_DEPTH-1];
    logic [DW-1:0] lo_q, hi_q;
    logic        sel;

    always_ff @(posedge wclk) begin
        if (we && !waddr[16]) lo[waddr[15:0]] <= wdata;
        if (we &&  waddr[16]) hi[waddr[13:0]] <= wdata;
    end
    always_ff @(posedge rclk) begin
        lo_q <= lo[raddr[15:0]];
        hi_q <= hi[raddr[13:0]];
        sel  <= raddr[16];
    end
    assign rdata = sel ? hi_q : lo_q;

    // synthesis translate_off
    initial begin
        for (int k = 0; k < 65536; k++) lo[k] = '0;
        for (int k = 0; k < HI_DEPTH; k++) hi[k] = '0;
    end
    function automatic logic [DW-1:0] peek(input logic [16:0] a);
        return a[16] ? hi[a[13:0]] : lo[a[15:0]];
    endfunction
    // synthesis translate_on
endmodule
