// Game top level for the Nexys A7-100T: camouflage hide-and-seek played on a
// point cloud stored in block RAM (data/room_*.mem). See game_core.v for rules.
//
//   BTNU / BTND   walk forward / back        (W / S)
//   BTNL / BTNR   strafe left / right        (A / D)
//   BTNC          hide phase: stand the body here; after a round: play again
//   USB mouse on the HID port (J5): look around; left = pick a colour from
//                 the scene / paint the figure under the crosshair / fire,
//                 right = hand over to the seeker
//   CPU_RESETN    restart
//
//   VGA 640x480 @ 60 Hz
//   7-seg digits 2..0  seconds left      digit 4  shots left     digit 7  phase
//   LED[1:0] phase (0 hide, 1 seek, 2 found, 3 escaped)   LED[2] body placed
//   LED[15]  mouse initialised
//
// To use another scene, regenerate data/room_*.mem (tools/ply_to_mem.py) and
// set SPAWN_X / SPAWN_Y / SPLAT_K below.
`timescale 1ns / 1ps
module top_game (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire        BTNC, BTNU, BTNL, BTNR, BTND,
    inout  wire        PS2_CLK,
    inout  wire        PS2_DATA,
    output wire [3:0]  VGA_R, VGA_G, VGA_B,
    output wire        VGA_HS, VGA_VS,
    output wire [15:0] LED,
    output wire [7:0]  AN,
    output wire        CA, CB, CC, CD, CE, CF, CG, DP
);
    wire clk = CLK100MHZ;

    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk) rst_sync <= {rst_sync[0], ~CPU_RESETN};
    wire rst = rst_sync[1];

    // buttons: synchronise, then accept a level seen on 4 samples 0.66 ms apart
    reg [15:0] tick_cnt = 0;
    always @(posedge clk) tick_cnt <= tick_cnt + 1'b1;
    wire tick = (tick_cnt == 0);

    wire [4:0] btn_raw = {BTNC, BTNU, BTND, BTNL, BTNR};
    reg  [4:0] btn_s0, btn_s1;
    reg  [3:0] hist [0:4];
    reg  [4:0] btn = 0;
    integer i;
    always @(posedge clk) begin
        btn_s0 <= btn_raw;
        btn_s1 <= btn_s0;
        if (tick)
            for (i = 0; i < 5; i = i + 1) begin
                hist[i] <= {hist[i][2:0], btn_s1[i]};
                if (hist[i] == 4'b1111) btn[i] <= 1'b1;
                if (hist[i] == 4'b0000) btn[i] <= 1'b0;
            end
    end

    wire signed [8:0] m_dx, m_dy;
    wire m_left, m_right, m_valid, m_ready;
    ps2_mouse u_mouse (
        .clk(clk), .rst(rst), .ps2_clk(PS2_CLK), .ps2_data(PS2_DATA),
        .dx(m_dx), .dy(m_dy), .btn_l(m_left), .btn_r(m_right),
        .valid(m_valid), .ready(m_ready)
    );

    wire [1:0]  phase, shots;
    wire [7:0]  secs;
    wire        body_en;
    wire [11:0] paint;
    game_core #(
        .SPAWN_X(900), .SPAWN_Y(1400), .SPAWN_YAW(0), .SPLAT_K(20000)
    ) u_game (
        .clk(clk), .rst(rst),
        .btn_c(btn[4]), .btn_u(btn[3]), .btn_d(btn[2]), .btn_l(btn[1]), .btn_r(btn[0]),
        .m_dx(m_dx), .m_dy(m_dy), .m_valid(m_valid), .m_left(m_left), .m_right(m_right),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B),
        .vga_hs(VGA_HS), .vga_vs(VGA_VS), .vga_de(),
        .phase(phase), .shots(shots), .secs(secs), .body_en(body_en), .paint(paint)
    );

    assign LED = {m_ready, 12'd0, body_en, phase};

    wire [19:0] secs_bcd;
    bin2bcd16 u_bcd (.bin({8'd0, secs}), .bcd(secs_bcd));

    wire [6:0] seg;
    seg7_driver u_seg (
        .clk(clk),
        .digits({2'b00, phase, 8'hFF, 2'b00, shots, 4'hF, secs_bcd[11:0]}),
        .dp_mask(8'b0000_0000),
        .an(AN), .seg(seg), .dp(DP)
    );
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
endmodule
