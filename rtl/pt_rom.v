// 32,768-point scene ROM, the block-RAM stand-in for the DDR2 point store.
//
// One point is 44 bits (tools/pointcloud.py pack_rom), coordinates unsigned in
// 4 mm steps:  [43:33] X  [32:22] Y  [21:12] Z  [11:0] RGB444
// and leaves this module in the 64-bit record of SPEC.md section 3.4.
//
// The ROM is split so it fits next to two framebuffers and the Z-buffer:
//   points     0..16383  block RAM (16K x 2 per RAMB36, 22 tiles)
//          16384..24575  block RAM (8K x 4, 11 tiles)
//          24576..28671  block RAM (4K x 9, 5 tiles)
//          28672..32767  LUT ROM (about 3,500 LUTs)
// A single 32K-deep array would take 44 tiles. 1-cycle read latency.
`timescale 1ns / 1ps
module pt_rom #(
    parameter FILE0 = "room_0.mem",
    parameter FILE1 = "room_1.mem",
    parameter FILE2 = "room_2.mem",
    parameter FILE3 = "room_3.mem"
) (
    input  wire        clk,
    input  wire [14:0] addr,
    output wire [63:0] q
);
    (* rom_style = "block" *)       reg [43:0] b0 [0:16383];
    (* rom_style = "block" *)       reg [43:0] b1 [0:8191];
    (* rom_style = "block" *)       reg [43:0] b2 [0:4095];
    (* rom_style = "distributed" *) reg [43:0] b3 [0:4095];
    initial begin
        $readmemh(FILE0, b0);
        $readmemh(FILE1, b1);
        $readmemh(FILE2, b2);
        $readmemh(FILE3, b3);
    end

    reg [43:0] q0, q1, q2, q3;
    reg [1:0]  sel;
    always @(posedge clk) begin
        q0  <= b0[addr[13:0]];
        q1  <= b1[addr[12:0]];
        q2  <= b2[addr[11:0]];
        q3  <= b3[addr[11:0]];
        sel <= !addr[14] ? 2'd0 : !addr[13] ? 2'd1 : !addr[12] ? 2'd2 : 2'd3;
    end
    wire [43:0] w = (sel == 2'd0) ? q0 : (sel == 2'd1) ? q1 : (sel == 2'd2) ? q2 : q3;

    // 4 mm steps -> mm
    assign q = {3'b000, w[43:33], 2'b00,
                3'b000, w[32:22], 2'b00,
                4'b0000, w[21:12], 2'b00,
                w[11:0], 4'b0000};
endmodule
