// 8-digit multiplexed 7-segment driver for the Nexys A7 (active-low anodes
// and segments). digits holds 8 nibbles, digit 7 leftmost; 4'hF = blank.
// dp_mask[i] lights the decimal point of digit i.
`timescale 1ns / 1ps
module seg7_driver (
    input  wire        clk,
    input  wire [31:0] digits,
    input  wire [7:0]  dp_mask,
    output reg  [7:0]  an,
    output reg  [6:0]  seg,   // {g,f,e,d,c,b,a}
    output reg         dp
);
    reg [19:0] cnt = 0;
    always @(posedge clk) cnt <= cnt + 1'b1;
    wire [2:0] sel = cnt[19:17];  // ~763 Hz per digit at 100 MHz

    reg [3:0] nib;
    always @* begin
        nib = digits[sel*4 +: 4];
        case (nib)
        4'h0: seg = 7'b1000000;
        4'h1: seg = 7'b1111001;
        4'h2: seg = 7'b0100100;
        4'h3: seg = 7'b0110000;
        4'h4: seg = 7'b0011001;
        4'h5: seg = 7'b0010010;
        4'h6: seg = 7'b0000010;
        4'h7: seg = 7'b1111000;
        4'h8: seg = 7'b0000000;
        4'h9: seg = 7'b0010000;
        4'hE: seg = 7'b0000110;  // 'E'
        default: seg = 7'b1111111;
        endcase
        an = ~(8'b1 << sel);
        dp = ~dp_mask[sel];
    end
endmodule
