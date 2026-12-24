// 640x480 @ 60 Hz scan-out of the 320x240 front framebuffer, with the HUD.
//
// Everything runs on the 100 MHz clock; a clock enable every 4th cycle gives
// the 25 MHz pixel rate, so there is no second clock domain.
//
// HUD (drawn here, never stored in the framebuffer):
//   crosshair at the screen centre
//   hide phase   paint swatch, top left
//   seek phase   one square per remaining shot, top right; time bar, bottom
//   found        green frame        escaped  red frame
`timescale 1ns / 1ps
module vga_game (
    input  wire        clk,
    input  wire        rst,
    // framebuffer read port (1-cycle latency)
    output wire [16:0] fb_addr,
    input  wire [11:0] fb_q,
    // game state for the HUD
    input  wire [1:0]  phase,       // 0 hide, 1 seek, 2 found, 3 escaped
    input  wire [11:0] paint,
    input  wire [1:0]  shots,
    input  wire [7:0]  secs,
    // to the game
    output reg         frame_tick,  // one clk pulse at the start of vertical blanking
    output reg  [11:0] center_rgb,  // scene colour under the crosshair
    // VGA
    output reg  [3:0]  vga_r, vga_g, vga_b,
    output reg         vga_hs, vga_vs,
    output reg         vga_de
);
    localparam H_ACT = 640, H_FP = 16, H_SYNC = 96, H_TOTAL = 800;
    localparam V_ACT = 480, V_FP = 10, V_SYNC = 2,  V_TOTAL = 525;

    reg [1:0] div;
    wire      ce = (div == 2'd3);
    reg [9:0] hc, vc;

    // the address is stable for 4 clocks, so fb_q is valid well before ce
    assign fb_addr = {vc[8:1], 8'd0} + {vc[8:1], 6'd0} + hc[9:1];

    wire active = (hc < H_ACT) && (vc < V_ACT);

    function [9:0] absdiff(input [9:0] a, input [9:0] b);
        absdiff = a > b ? a - b : b - a;
    endfunction
    wire [9:0] dxc = absdiff(hc, 10'd320);
    wire [9:0] dyc = absdiff(vc, 10'd240);
    wire xhair = (dyc == 0 && dxc >= 3 && dxc <= 8) || (dxc == 0 && dyc >= 3 && dyc <= 8);

    wire in_sw     = hc >= 8 && hc < 48 && vc >= 8 && vc < 48;
    wire in_sw_core = hc >= 10 && hc < 46 && vc >= 10 && vc < 46;
    wire in_shot_y = vc >= 8 && vc < 24;
    wire shot0 = in_shot_y && hc >= 616 && hc < 632;
    wire shot1 = in_shot_y && hc >= 592 && hc < 608;
    wire shot2 = in_shot_y && hc >= 568 && hc < 584;
    wire in_shots = (shot0 && shots >= 1) || (shot1 && shots >= 2) || (shot2 && shots >= 3);
    wire [9:0] bar_w = {secs, 2'b00};
    wire in_bar = vc >= 464 && vc < 472 && hc >= 16 && hc < 10'd16 + bar_w;
    wire in_frame = hc < 8 || hc >= H_ACT - 8 || vc < 8 || vc >= V_ACT - 8;

    reg [11:0] pix;
    always @* begin
        pix = fb_q;
        if (xhair) pix = 12'hFFF;
        case (phase)
        2'd0: if (in_sw) pix = in_sw_core ? paint : 12'hFFF;
        2'd1: begin
            if (in_shots) pix = 12'hFFF;
            if (in_bar)   pix = 12'hFD0;
        end
        2'd2: if (in_frame) pix = 12'h0F0;
        2'd3: if (in_frame) pix = 12'hF00;
        endcase
    end

    always @(posedge clk) begin
        div        <= div + 1'b1;
        frame_tick <= 1'b0;
        if (ce) begin
            {vga_r, vga_g, vga_b} <= active ? pix : 12'h000;
            vga_de <= active;
            vga_hs <= ~(hc >= H_ACT + H_FP && hc < H_ACT + H_FP + H_SYNC);
            vga_vs <= ~(vc >= V_ACT + V_FP && vc < V_ACT + V_FP + V_SYNC);
            if (hc == 320 && vc == 240) center_rgb <= fb_q;
            if (hc == 0 && vc == V_ACT) frame_tick <= 1'b1;

            if (hc == H_TOTAL - 1) begin
                hc <= 0;
                vc <= (vc == V_TOTAL - 1) ? 10'd0 : vc + 1'b1;
            end else
                hc <= hc + 1'b1;
        end
        if (rst) begin
            div    <= 0;
            hc     <= 0;
            vc     <= 0;
            vga_hs <= 1'b1;
            vga_vs <= 1'b1;
            vga_de <= 1'b0;
        end
    end
endmodule
