// Stepper bring-up top level for the Nexys A7-100T: a 28BYJ-48 on a ULN2003
// board, IN1..IN4 on PMOD JC pins 1..4.
//
//   SW[0]       coils on (off = motor free, no current)
//   SW[2:1]     half-step rate: 100 / 250 / 500 / 800 Hz
//   SW[4:3]     target step for BTNU / BTND: 1 / 5 / 15 / 90 deg
//   SW[13]      BTNC does one full turn instead of going to the target
//   BTNU / BTND target angle + / - (0..359 deg, wraps)
//   BTNC        go to the target angle (shorter way round), or one full turn
//   BTNL / BTNR jog backward / forward while held
//   CPU_RESETN  stop, and take the current shaft position as 0 deg
//
//   7-seg digits 7..4  shaft angle, 0.1 deg (from the half-step count)
//   7-seg digits 2..0  target angle, deg
//   LED[3:0] coils IN4..IN1   LED[14] coils on   LED[15] moving
`timescale 1ns / 1ps
module top_motor #(
    parameter CLK_HZ = 100_000_000,
    parameter SPR    = 4096          // half-steps per turn; measure with SW[13]
) (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire [15:0] SW,
    input  wire        BTNC, BTNU, BTND, BTNL, BTNR,
    output wire [15:0] LED,
    output wire [7:0]  AN,
    output wire        CA, CB, CC, CD, CE, CF, CG, DP,
    output wire [3:0]  JC             // JC[0] = PMOD JC pin 1 = IN1
);
    wire clk = CLK100MHZ;

    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk) rst_sync <= {rst_sync[0], ~CPU_RESETN};
    wire rst = rst_sync[1];

    reg [15:0] sw = 0;
    always @(posedge clk) sw <= SW;

    // buttons: synchronize, then 4 equal samples 1 ms apart
    reg [31:0] ms_cnt = 0;
    wire ms = (ms_cnt == CLK_HZ / 1000 - 1);
    always @(posedge clk) ms_cnt <= ms ? 32'd0 : ms_cnt + 1'b1;

    wire [4:0] btn_raw = {BTNC, BTNU, BTND, BTNL, BTNR};
    reg  [4:0] btn_s0 = 0, btn_s1 = 0, btn = 0, btn_q = 0;
    reg  [3:0] hist [0:4];
    integer i;
    initial for (i = 0; i < 5; i = i + 1) hist[i] = 4'b0000;
    always @(posedge clk) begin
        btn_s0 <= btn_raw;
        btn_s1 <= btn_s0;
        btn_q  <= btn;
        if (ms)
            for (i = 0; i < 5; i = i + 1) begin
                hist[i] <= {hist[i][2:0], btn_s1[i]};
                if (hist[i] == 4'b1111) btn[i] <= 1'b1;
                if (hist[i] == 4'b0000) btn[i] <= 1'b0;
            end
    end
    wire [4:0] press = btn & ~btn_q;
    wire b_c = press[4], b_u = press[3], b_d = press[2];
    wire jog_rev = btn[1], jog_fwd = btn[0];

    // target angle in whole degrees
    reg [8:0] tgt_deg = 0;
    reg [8:0] inc;
    always @* case (sw[4:3])
        2'd0: inc = 9'd1;
        2'd1: inc = 9'd5;
        2'd2: inc = 9'd15;
        default: inc = 9'd90;
    endcase
    always @(posedge clk) begin
        if (rst) tgt_deg <= 0;
        else if (b_u) tgt_deg <= (tgt_deg + inc >= 9'd360) ? tgt_deg + inc - 9'd360 : tgt_deg + inc;
        else if (b_d) tgt_deg <= (tgt_deg < inc) ? tgt_deg + 9'd360 - inc : tgt_deg - inc;
    end

    // degrees <-> half-steps by fixed-point reciprocals (exact for SPR = 4096)
    localparam [63:0] K_STEP = ((64'd1 << 24) * SPR + 180) / 360;
    localparam [63:0] K_DEG  = ((64'd3600 << 24) + SPR / 2) / SPR;
    // registered (2 clocks behind): the target only changes on a button press,
    // at least 1 ms before the BTNC press that uses it
    wire [15:0] pos;
    reg  [63:0] tgt_prod = 0, deg_prod = 0;
    reg  [15:0] tgt_steps = 0, pos_deg10 = 0;  // pos_deg10: 0..3600
    always @(posedge clk) begin
        tgt_prod  <= tgt_deg * K_STEP + (64'd1 << 23);
        deg_prod  <= pos * K_DEG + (64'd1 << 23);
        tgt_steps <= tgt_prod[39:24];
        pos_deg10 <= deg_prod[39:24];
    end

    wire [3:0] coil;
    wire       moving;
    stepper_ctrl #(.CLK_HZ(CLK_HZ), .SPR(SPR)) u_step (
        .rewind(1'b0), .away(),
        .clk(clk), .rst(rst), .en(sw[0]), .speed(sw[2:1]),
        .jog_fwd(jog_fwd), .jog_rev(jog_rev),
        .go(b_c && !sw[13]), .target(tgt_steps),
        .rev(b_c && sw[13]), .zero(1'b0),
        .coil(coil), .pos(pos), .moving(moving)
    );
    assign JC = coil;

    assign LED = {moving, sw[0], 10'd0, coil};

    wire [19:0] pos_bcd, tgt_bcd;
    bin2bcd16 u_bcd_p (.bin(pos_deg10),        .bcd(pos_bcd));
    bin2bcd16 u_bcd_t (.bin({7'd0, tgt_deg}),  .bcd(tgt_bcd));

    // blank leading zeros (4'hF is blank in seg7_driver)
    wire [3:0] p_h = (pos_bcd[15:12] == 0) ? 4'hF : pos_bcd[15:12];
    wire [3:0] p_t = (pos_bcd[15:8]  == 0) ? 4'hF : pos_bcd[11:8];
    wire [3:0] t_h = (tgt_bcd[11:8]  == 0) ? 4'hF : tgt_bcd[11:8];
    wire [3:0] t_t = (tgt_bcd[11:4]  == 0) ? 4'hF : tgt_bcd[7:4];

    wire [6:0] seg;
    seg7_driver u_seg (
        .clk(clk),
        .digits({p_h, p_t, pos_bcd[7:4], pos_bcd[3:0], 4'hF, t_h, t_t, tgt_bcd[3:0]}),
        .dp_mask(8'b0010_0000),  // XXX.X
        .an(AN), .seg(seg), .dp(DP)
    );
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
endmodule
