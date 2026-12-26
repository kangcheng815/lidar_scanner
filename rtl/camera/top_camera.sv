// Stand-alone OV7670 bring-up for the Nexys A7 (milestone 5 / plan stage C1).
//
// Camera -> dvp_rx -> cam_frame_buf -> VGA (640x480, each camera pixel 2x2,
// crosshair at the centre). No LiDAR, DDR2 or game logic.
//
// Controls
//   CPU_RESETN  reset everything, including the camera (RESET pin)
//   BTNC        run the SCCB init sequence again
//   SW[0]       colour-bar test pattern (re-runs init when changed)
//   SW[1]       VGA shows colour bars made in the FPGA (camera not used): checks
//               the VGA cable and monitor
//   SW[2]       7-seg shows the raw bytes of two pixels, {first, second} byte each,
//               taken at the centre of bars 2n and 2n+1 on line 120; n = SW[4:3]
//   SW[15:14]   what the right three 7-seg digits show:
//                 00 good frames   01 bad frames
//                 10 bytes in the last line (expect 280 hex = 640)
//                 11 lines in the last frame (expect 0F0 hex = 240)
// 7-seg (hex)  [PID][VER][status][3 digits per SW[15:14]]
//               status: 0 init running, 1 init done + PID ok, E NACK or wrong PID
// LEDs         0 init done   1 PID == 76   2 NACK seen   3 last frame good
//              4 frame heartbeat (bit 4 of the frame count, ~1 Hz)
//              15:12 / 11:8 / 7:5 R / G / B of the pixel under the crosshair (top bits)
`timescale 1ns / 1ps
module top_camera #(
    parameter int SCCB_QDIV = 250,          // 100 kHz SCCB
    parameter int INIT_WAIT = 1_000_000     // 10 ms
) (
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic        BTNC,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R, VGA_G, VGA_B,
    output logic        VGA_HS, VGA_VS,
    // OV7670 (no-FIFO module)
    output logic        CAM_XCLK,
    output logic        CAM_RESET,          // active low
    output logic        CAM_PWDN,           // active high
    input  logic        CAM_PCLK,
    input  logic        CAM_VSYNC,
    input  logic        CAM_HREF,
    input  logic [7:0]  CAM_D,
    inout  wire         CAM_SIOC,
    inout  wire         CAM_SIOD
);
    wire clk = CLK100MHZ;

    // ---- reset and inputs (100 MHz) ----
    logic [2:0] rst_s = 3'b111;
    always_ff @(posedge clk) rst_s <= {rst_s[1:0], !CPU_RESETN};
    wire rst = rst_s[2];

    logic [2:0] btn_s, bar_s;
    always_ff @(posedge clk) begin
        btn_s <= {btn_s[1:0], BTNC};
        bar_s <= {bar_s[1:0], SW[0]};
    end
    wire bars      = bar_s[1];
    wire init_kick = (btn_s[1] && !btn_s[2]) || (bar_s[1] != bar_s[2]);

    // ---- camera clock and control pins ----
    logic [1:0] xdiv;
    always_ff @(posedge clk) xdiv <= xdiv + 1'b1;
    assign CAM_XCLK  = xdiv[1];             // 25 MHz (OV7670 accepts 10-48 MHz)
    assign CAM_RESET = !rst;
    assign CAM_PWDN  = 1'b0;

    // ---- SCCB init ----
    logic       init_busy, init_done, init_nack, id_ok;
    logic [7:0] pid, ver;
    ov7670_init #(.QDIV(SCCB_QDIV), .WAIT_CYC(INIT_WAIT)) init (
        .clk(clk), .rst(rst), .start(init_kick), .bars(bars),
        .wr(1'b0), .wr_addr(8'h00), .wr_data(8'h00),
        .busy(init_busy), .done(init_done), .nack(init_nack),
        .pid(pid), .ver(ver), .id_ok(id_ok),
        .sioc(CAM_SIOC), .siod(CAM_SIOD));

    // ---- capture (PCLK domain) ----
    logic [1:0] prst_s = 2'b11;
    always_ff @(posedge CAM_PCLK) prst_s <= {prst_s[0], rst};
    wire prst = prst_s[1];

    logic        we, frame_end, frame_ok;
    logic [16:0] waddr;
    logic [11:0] wdata;
    logic [15:0] raw;
    logic [10:0] line_bytes;
    logic [9:0]  lines;
    dvp_rx rx (
        .pclk(CAM_PCLK), .rst(prst), .vsync(CAM_VSYNC), .href(CAM_HREF), .d(CAM_D),
        .we(we), .waddr(waddr), .wdata(wdata), .raw(raw),
        .frame_end(frame_end), .frame_ok(frame_ok),
        .line_bytes(line_bytes), .lines(lines));

    // raw pixels at the centre of each of the 8 bars, line 120
    logic [15:0] bar_raw [0:7];
    always_ff @(posedge CAM_PCLK)
        for (int n = 0; n < 8; n++)
            if (we && waddr == 17'(120 * 320 + 20 + 40 * n)) bar_raw[n] <= raw;

    // frame_end -> toggle; the status words are stable for a whole frame
    logic ftog = 1'b0;
    always_ff @(posedge CAM_PCLK) if (frame_end) ftog <= !ftog;

    // ---- frame statistics (100 MHz) ----
    logic [2:0]  ftog_s;
    logic [11:0] n_good, n_bad, st_bytes, st_lines;
    logic        st_ok;
    logic [15:0] st_raw [0:7];
    always_ff @(posedge clk) begin
        ftog_s <= {ftog_s[1:0], ftog};
        if (rst) begin
            n_good <= 0; n_bad <= 0; st_ok <= 1'b0;
            st_bytes <= 0; st_lines <= 0;
        end else if (ftog_s[2] != ftog_s[1]) begin
            st_ok    <= frame_ok;
            for (int n = 0; n < 8; n++) st_raw[n] <= bar_raw[n];
            st_bytes <= {1'b0, line_bytes};
            st_lines <= {2'b0, lines};
            if (frame_ok) n_good <= n_good + 1'b1;
            else          n_bad  <= n_bad + 1'b1;
        end
    end

    // ---- frame buffer and VGA ----
    logic [16:0] fb_raddr;
    logic [11:0] fb_q, center_rgb;
    logic        frame_tick, vga_de;
    cam_frame_buf fb (
        .wclk(CAM_PCLK), .we(we), .waddr(waddr), .wdata(wdata),
        .rclk(clk), .raddr(fb_raddr), .rdata(fb_q));

    // SW[1]: bars made here. x follows the read address, which steps by one per
    // pixel and jumps back at the end of each line.
    logic [16:0] raddr_d;
    logic [8:0]  bar_x;
    logic [2:0]  bar_n;
    logic [1:0]  vbar_s;
    always_ff @(posedge clk) begin
        vbar_s  <= {vbar_s[0], SW[1]};
        raddr_d <= fb_raddr;
        if (fb_raddr < raddr_d)      bar_x <= 9'd0;
        else if (fb_raddr > raddr_d) bar_x <= bar_x + 1'b1;
        bar_n <= 3'd0;
        for (int n = 1; n < 8; n++) if (bar_x >= 9'(40 * n)) bar_n <= 3'(n);
    end
    // white, yellow, cyan, green, magenta, red, blue, black
    wire [11:0] vbar_rgb = {{4{!bar_n[1]}}, {4{!bar_n[2]}}, {4{!bar_n[0]}}};
    wire [11:0] vga_q    = vbar_s[1] ? vbar_rgb : fb_q;

    // phase 1 with no shots and no time left draws only the crosshair
    vga_game vga (
        .clk(clk), .rst(rst), .fb_addr(fb_raddr), .fb_q(vga_q),
        .phase(2'd1), .paint(12'h000), .shots(2'd0), .secs(8'd0),
        .frame_tick(frame_tick), .center_rgb(center_rgb),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B),
        .vga_hs(VGA_HS), .vga_vs(VGA_VS), .vga_de(vga_de));

    // ---- 7-segment and LEDs ----
    wire [3:0] status = init_busy ? 4'h0 : (init_nack || !id_ok) ? 4'hE : 4'h1;
    logic [11:0] shown;
    always_comb
        case (SW[15:14])
        2'd0:    shown = n_good;
        2'd1:    shown = n_bad;
        2'd2:    shown = st_bytes;
        default: shown = st_lines;
        endcase
    wire [31:0] digits = SW[2] ? {st_raw[{SW[4:3], 1'b0}], st_raw[{SW[4:3], 1'b1}]}
                               : {pid, ver, status, shown};

    logic [16:0] scan;
    always_ff @(posedge clk) scan <= scan + 1'b1;
    wire [2:0] sel = scan[16:14];           // ~760 Hz per digit
    wire [3:0] nib = digits[sel*4 +: 4];
    logic [6:0] seg;                        // {g,f,e,d,c,b,a}, active low
    always_comb
        case (nib)
        4'h0: seg = 7'b1000000;  4'h1: seg = 7'b1111001;
        4'h2: seg = 7'b0100100;  4'h3: seg = 7'b0110000;
        4'h4: seg = 7'b0011001;  4'h5: seg = 7'b0010010;
        4'h6: seg = 7'b0000010;  4'h7: seg = 7'b1111000;
        4'h8: seg = 7'b0000000;  4'h9: seg = 7'b0010000;
        4'hA: seg = 7'b0001000;  4'hB: seg = 7'b0000011;
        4'hC: seg = 7'b1000110;  4'hD: seg = 7'b0100001;
        4'hE: seg = 7'b0000110;  default: seg = 7'b0001110;
        endcase
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
    assign AN = ~(8'b1 << sel);
    // PID. VER. status. count, or raw. raw
    assign DP = SW[2] ? sel != 3'd4 : !(sel == 3'd6 || sel == 3'd4 || sel == 3'd3);

    assign LED = {center_rgb[11:8], center_rgb[7:4], center_rgb[3:1],
                  n_good[4], st_ok, init_nack, id_ok, init_done};
endmodule
