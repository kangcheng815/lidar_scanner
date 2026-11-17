// 76,800-word (320x240) simple dual-port RAM, 1-cycle read latency.
//
// Written as one 76,800-deep array, Vivado rounds the depth up to 3 x 32K and
// spends 3 RAMB36 per data bit. Splitting it into a 65,536-word part and an
// 11,264-word part costs about 2.5 per bit instead, which is what lets two
// framebuffers, the Z-buffer and the point ROM fit in the 135 RAMB36 of the
// XC7A100T.
`timescale 1ns / 1ps
module ram_qvga #(
    parameter WIDTH = 12
) (
    input  wire             clk,
    input  wire             we,
    input  wire [16:0]      waddr,
    input  wire [WIDTH-1:0] wdata,
    input  wire [16:0]      raddr,
    output wire [WIDTH-1:0] rdata
);
    localparam HI_DEPTH = 320 * 240 - 65536;

    (* ram_style = "block" *) reg [WIDTH-1:0] lo [0:65535];
    (* ram_style = "block" *) reg [WIDTH-1:0] hi [0:HI_DEPTH-1];
    reg [WIDTH-1:0] lo_q, hi_q;
    reg             sel;

    always @(posedge clk) begin
        if (we && !waddr[16]) lo[waddr[15:0]] <= wdata;
        lo_q <= lo[raddr[15:0]];
    end
    always @(posedge clk) begin
        if (we && waddr[16]) hi[waddr[13:0]] <= wdata;
        hi_q <= hi[raddr[13:0]];
    end
    always @(posedge clk) sel <= raddr[16];
    assign rdata = sel ? hi_q : lo_q;

    // synthesis translate_off
    integer k;
    initial begin
        for (k = 0; k < 65536; k = k + 1) lo[k] = 0;
        for (k = 0; k < HI_DEPTH; k = k + 1) hi[k] = 0;
    end
    // testbench access to one word
    function [WIDTH-1:0] peek(input [16:0] a);
        peek = a[16] ? hi[a[13:0]] : lo[a[15:0]];
    endfunction
    // synthesis translate_on
endmodule
