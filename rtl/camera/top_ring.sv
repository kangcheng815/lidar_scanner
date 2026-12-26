// OV7670 photo ring for the Nexys A7: the camera sits on the turntable axis and
// takes N photos evenly spaced over one forward turn, stop-and-go, and sends
// each one to the PC over the USB-UART (tools/ring_capture.py receives them).
//
// For each photo k = 0..N-1:
//   move forward to round(k * SPR / N) half-steps -> wait the settle time ->
//   let the frame in progress finish -> keep the next complete, error-free
//   frame (bad frames are counted and the next one is tried) -> freeze the
//   buffer -> send it -> release the buffer
// Auto exposure, gain and white balance run until the ring starts, are frozen
// for the whole ring (COM8 = E0, the values reached so far stay in use) and
// are released after the last photo, so all photos share one exposure. The
// turntable never turns backward during a ring; afterwards hold BTND to take it
// (and the cables) back to the start, ending with a forward take-up.
//
// Controls
//   CPU_RESETN  reset everything; the current turntable position becomes 0
//   BTNC        run the SCCB init sequence again
//   BTNU        start a ring (only with the camera ready and the turntable at 0)
//   BTND        hold: turn back to 0 after a ring
//   SW[0]       colour-bar test pattern (re-runs init when changed)
//   SW[1]       motor on. Off: the ring takes its N photos without moving
//   SW[2]       keep auto exposure running during the ring (normally off)
//   SW[5:4]     photos per turn: 00 26, 01 18, 10 36, 11 52
//   SW[7:6]     settle time after a move: 00 300 ms, 01 100 ms, 10 600 ms, 11 1 s
// 7-seg        [photo k][N][state][retries]  k, N and retries in decimal
//               state: 0 idle 1 lock 2 move 3 settle 4 capture 5 send 6 release 7 done
// LEDs         0 init done   1 PID == 76   2 NACK   3 exposure frozen
//              4 moving   5 settling   6 capturing   7 sending   8 ring done
//              9 away from 0 (hold BTND)   15 frame heartbeat
// VGA          live picture, the frozen photo while it waits, black while sending
//
// Packet per photo, little-endian, 153,628 bytes:
//   0  "CRNG"          4  version (1)     5  k          6  N
//   7  flags: bit 0 exposure frozen, bit 1 motor on, bit 2 colour bars
//   8  position, half-steps (u16)        10 target, half-steps (u16)
//   12 SPR (u16)       14 width 320 (u16) 16 height 240 (u16)
//   18 bad frames skipped (u8)           19 capture timeouts (u8)
//   20 ring number since reset (u8)      21 settle time, ms (u16)   23 0
//   24 320 x 240 pixels, row by row, RGB565 as the camera sends it (high byte first)
//   then CRC-32 (zlib) of everything before it (u32)
`timescale 1ns / 1ps
module top_ring #(
    parameter int CLK_HZ    = 100_000_000,
    parameter int SPR       = 4096,         // half-steps per turntable turn
    parameter int BAUD      = 921_600,
    parameter int SCCB_QDIV = 250,          // 100 kHz SCCB
    parameter int INIT_WAIT = 1_000_000,    // 10 ms
    parameter int MS        = CLK_HZ / 1000,  // clocks per "ms"; the testbench shrinks it
    parameter int W         = 320,
    parameter int H         = 240,
    parameter int SHOTS0    = 26,           // photos per turn for SW[5:4] = 0..3
    parameter int SHOTS1    = 18,
    parameter int SHOTS2    = 36,
    parameter int SHOTS3    = 52
) (
    input  logic        CLK100MHZ,
    input  logic        CPU_RESETN,
    input  logic        BTNC, BTNU, BTND,
    input  logic [15:0] SW,
    output logic [15:0] LED,
    output logic        CA, CB, CC, CD, CE, CF, CG, DP,
    output logic [7:0]  AN,
    output logic [3:0]  VGA_R, VGA_G, VGA_B,
    output logic        VGA_HS, VGA_VS,
    output logic [3:0]  JC,                 // ULN2003 IN1..IN4
    output logic        USB_TX,             // FPGA -> PC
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
    localparam int NPIX  = W * H;
    localparam int HDR   = 24;
    localparam int TOTAL = HDR + 2 * NPIX + 4;

    // ---- reset and inputs ----
    logic [2:0] rst_s = 3'b111;
    always_ff @(posedge clk) rst_s <= {rst_s[1:0], !CPU_RESETN};
    wire rst = rst_s[2];

    logic [2:0] btnc_s, btnu_s, btnd_s, bar_s;
    logic [7:0] sw;
    always_ff @(posedge clk) begin
        btnc_s <= {btnc_s[1:0], BTNC};
        btnu_s <= {btnu_s[1:0], BTNU};
        btnd_s <= {btnd_s[1:0], BTND};
        bar_s  <= {bar_s[1:0], SW[0]};
        sw     <= SW[7:0];
    end
    wire bars      = bar_s[1];
    wire init_kick = (btnc_s[1] && !btnc_s[2]) || (bar_s[1] != bar_s[2]);
    wire start_req = btnu_s[1] && !btnu_s[2];
    wire back_held = btnd_s[1];

    // ---- camera clock, control pins, SCCB ----
    logic [1:0] xdiv = 0;
    always_ff @(posedge clk) xdiv <= xdiv + 1'b1;
    assign CAM_XCLK  = xdiv[1];             // 25 MHz
    assign CAM_RESET = !rst;
    assign CAM_PWDN  = 1'b0;

    logic       init_busy, init_done, init_nack, id_ok, cam_wr;
    logic [7:0] pid, ver, cam_wdata;
    ov7670_init #(.QDIV(SCCB_QDIV), .WAIT_CYC(INIT_WAIT)) init (
        .clk(clk), .rst(rst), .start(init_kick), .bars(bars),
        .wr(cam_wr), .wr_addr(8'h13), .wr_data(cam_wdata),
        .busy(init_busy), .done(init_done), .nack(init_nack),
        .pid(pid), .ver(ver), .id_ok(id_ok),
        .sioc(CAM_SIOC), .siod(CAM_SIOD));

    // ---- capture (PCLK domain) ----
    logic [1:0] prst_s = 2'b11;
    always_ff @(posedge CAM_PCLK) prst_s <= {prst_s[0], rst};
    wire prst = prst_s[1];

    logic        we, frame_end, frame_ok;
    logic [16:0] waddr;
    logic [11:0] wdata_444;
    logic [15:0] raw;
    logic [10:0] line_bytes;
    logic [9:0]  lines;
    dvp_rx #(.W(W), .H(H)) rx (
        .pclk(CAM_PCLK), .rst(prst), .vsync(CAM_VSYNC), .href(CAM_HREF), .d(CAM_D),
        .we(we), .waddr(waddr), .wdata(wdata_444), .raw(raw),
        .frame_end(frame_end), .frame_ok(frame_ok),
        .line_bytes(line_bytes), .lines(lines));

    // arm (toggle from clk): finish the frame in progress, then keep the next
    // good one and stop writing. release (toggle): write every frame again.
    typedef enum logic [1:0] {C_LIVE, C_WAIT_END, C_GRAB, C_HELD} cap_t;
    cap_t       cap_st;
    logic       arm_tog, rel_tog, done_tog, ftog = 1'b0;
    logic [2:0] arm_s, rel_s;
    logic [7:0] grab_bad;
    always_ff @(posedge CAM_PCLK) begin
        arm_s <= {arm_s[1:0], arm_tog};
        rel_s <= {rel_s[1:0], rel_tog};
        if (frame_end) ftog <= !ftog;
        if (prst) begin
            cap_st   <= C_LIVE;
            done_tog <= 1'b0;
            grab_bad <= 8'd0;
        end else if (arm_s[2] != arm_s[1]) begin
            cap_st   <= C_WAIT_END;
            grab_bad <= 8'd0;
        end else if (rel_s[2] != rel_s[1])
            cap_st <= C_LIVE;
        else if (frame_end)
            case (cap_st)
            C_WAIT_END: cap_st <= C_GRAB;
            C_GRAB:
                if (frame_ok) begin
                    cap_st   <= C_HELD;
                    done_tog <= !done_tog;
                end else if (grab_bad != 8'hFF)
                    grab_bad <= grab_bad + 1'b1;
            default: ;
            endcase
    end

    logic [16:0] fb_raddr, vga_raddr, snd_raddr;
    logic [15:0] fb_q;
    cam_frame_buf #(.DW(16)) fb (
        .wclk(CAM_PCLK), .we(we && cap_st != C_HELD), .waddr(waddr), .wdata(raw),
        .rclk(clk), .raddr(fb_raddr), .rdata(fb_q));

    logic [2:0] done_s, ftog_s;
    always_ff @(posedge clk) begin
        done_s <= {done_s[1:0], done_tog};
        ftog_s <= {ftog_s[1:0], ftog};
    end
    wire photo_ready = done_s[2] != done_s[1];
    logic [7:0] n_frames;
    always_ff @(posedge clk)
        if (rst) n_frames <= 0;
        else if (ftog_s[2] != ftog_s[1]) n_frames <= n_frames + 1'b1;

    // ---- ring settings ----
    logic [7:0]  n_shots;
    logic [15:0] settle_ms, step_q, step_r;
    always_comb begin
        case (sw[5:4])
        2'd0: begin n_shots = 8'(SHOTS0); step_q = 16'(SPR / SHOTS0); step_r = 16'(SPR % SHOTS0); end
        2'd1: begin n_shots = 8'(SHOTS1); step_q = 16'(SPR / SHOTS1); step_r = 16'(SPR % SHOTS1); end
        2'd2: begin n_shots = 8'(SHOTS2); step_q = 16'(SPR / SHOTS2); step_r = 16'(SPR % SHOTS2); end
        default: begin n_shots = 8'(SHOTS3); step_q = 16'(SPR / SHOTS3); step_r = 16'(SPR % SHOTS3); end
        endcase
        case (sw[7:6])
        2'd0: settle_ms = 16'd300;
        2'd1: settle_ms = 16'd100;
        2'd2: settle_ms = 16'd600;
        default: settle_ms = 16'd1000;
        endcase
    end

    // ---- motor ----
    typedef enum logic [3:0] {R_IDLE, R_LOCK, R_MOVE, R_SETTLE, R_CAPTURE, R_SEND,
                              R_RELEASE, R_DONE, R_WAIT_SCCB} ring_t;
    ring_t       rs, rs_after;
    logic        go, moving, away;
    logic [15:0] pos, target;
    wire ring_on = rs != R_IDLE && rs != R_DONE;
    stepper_ctrl #(.CLK_HZ(CLK_HZ), .SPR(SPR), .MAX_POS(SPR), .FORWARD_ONLY(1)) motor (
        .clk(clk), .rst(rst), .en(sw[1] && (ring_on || (back_held && !ring_on))),
        .speed(back_held && !ring_on ? 2'd1 : 2'd2),
        .jog_fwd(1'b0), .jog_rev(1'b0), .go(go), .target(target), .rev(1'b0),
        .zero(1'b0), .rewind(back_held && !ring_on),
        .coil(JC), .pos(pos), .moving(moving), .away(away));

    // ---- ring sequencer ----
    logic [7:0]  k, ring_no, bad_k, timeouts;
    logic [15:0] rem, ms_left, retries;
    logic [31:0] tick = 0;
    logic [3:0]  dly;
    logic        frozen, snd_go, snd_busy, lock_on;
    wire ms_tick = tick == MS - 1;
    always_ff @(posedge clk) tick <= ms_tick ? 32'd0 : tick + 1'b1;

    always_ff @(posedge clk) begin
        go      <= 1'b0;
        cam_wr  <= 1'b0;
        snd_go  <= 1'b0;
        if (rst) begin
            rs      <= R_IDLE;
            ring_no <= 8'd0;
            frozen  <= 1'b0;
            arm_tog <= 1'b0;
            rel_tog <= 1'b0;
            retries <= 16'd0;
            timeouts <= 8'd0;
            k       <= 8'd0;
        end else case (rs)
        R_IDLE, R_DONE:
            if (start_req && init_done && id_ok && !away) begin
                k        <= 8'd0;
                target   <= 16'd0;
                rem      <= 16'(n_shots / 2);   // rounds k * SPR / N to nearest
                retries  <= 16'd0;
                timeouts <= 8'd0;
                lock_on  <= !sw[2];
                rs       <= R_LOCK;
            end
        R_LOCK:                                // freeze AEC / AGC / AWB
            if (!lock_on) rs <= R_MOVE;
            else begin
                cam_wr    <= 1'b1;
                cam_wdata <= 8'hE0;
                frozen    <= 1'b1;
                dly       <= 4'd3;
                rs_after  <= R_MOVE;
                rs        <= R_WAIT_SCCB;
            end
        R_WAIT_SCCB:
            if (dly != 0) dly <= dly - 1'b1;
            else if (init_done) rs <= rs_after;
        R_MOVE:
            if (dly == 0 && !go) begin
                if (sw[1]) go <= 1'b1;
                dly <= 4'd3;
            end else if (dly > 1) dly <= dly - 1'b1;
            else if (!moving) begin
                dly     <= 4'd0;
                ms_left <= settle_ms;
                rs      <= R_SETTLE;
            end
        R_SETTLE:
            if (ms_left == 0) begin
                arm_tog  <= !arm_tog;
                ms_left  <= 16'd2000;          // capture timeout
                rs       <= R_CAPTURE;
            end else if (ms_tick) ms_left <= ms_left - 1'b1;
        R_CAPTURE:
            if (photo_ready) begin
                bad_k   <= grab_bad;           // stable while the photo is held
                retries <= retries + grab_bad;
                snd_go  <= 1'b1;
                rs      <= R_SEND;
            end else if (ms_left == 0) begin   // no good frame: try again
                arm_tog  <= !arm_tog;
                ms_left  <= 16'd2000;
                if (timeouts != 8'hFF) timeouts <= timeouts + 1'b1;
                retries  <= retries + 1'b1;
            end else if (ms_tick) ms_left <= ms_left - 1'b1;
        R_SEND:
            if (!snd_go && !snd_busy) begin
                rel_tog <= !rel_tog;
                rs      <= R_RELEASE;
            end
        R_RELEASE:
            if (k == n_shots - 1) begin        // ring complete: release exposure
                ring_no <= ring_no + 1'b1;
                if (frozen) begin
                    cam_wr    <= 1'b1;
                    cam_wdata <= 8'hE7;
                    frozen    <= 1'b0;
                    dly       <= 4'd3;
                    rs_after  <= R_DONE;
                    rs        <= R_WAIT_SCCB;
                end else rs <= R_DONE;
            end else begin
                k        <= k + 1'b1;
                timeouts <= 8'd0;
                if (rem + step_r >= 16'(n_shots)) begin
                    target <= target + step_q + 1'b1;
                    rem    <= rem + step_r - 16'(n_shots);
                end else begin
                    target <= target + step_q;
                    rem    <= rem + step_r;
                end
                dly <= 4'd0;
                rs  <= R_MOVE;
            end
        default: rs <= R_IDLE;
        endcase
    end

    // ---- packet sender ----
    function automatic logic [31:0] crc32_byte(input logic [31:0] c, input logic [7:0] b);
        logic [31:0] x;
        x = c ^ {24'd0, b};
        for (int i = 0; i < 8; i++) x = x[0] ? (x >> 1) ^ 32'hEDB88320 : x >> 1;
        return x;
    endfunction

    logic [31:0] i_byte, crc;
    logic [15:0] word;
    logic [7:0]  hdr [0:HDR-1];
    logic [7:0]  tx_data;
    logic [1:0]  dly_s;
    logic        tx_busy;
    typedef enum logic [2:0] {S_IDLE, S_PREP, S_FETCH, S_TX, S_TXW} snd_t;
    snd_t        ss;
    assign snd_busy = ss != S_IDLE;
    wire tx_start = ss == S_TX && !tx_busy;

    always_ff @(posedge clk) begin
        if (rst) ss <= S_IDLE;
        else case (ss)
        S_IDLE:
            if (snd_go) begin
                hdr[0]  <= "C";  hdr[1] <= "R";  hdr[2] <= "N";  hdr[3] <= "G";
                hdr[4]  <= 8'd1;
                hdr[5]  <= k;
                hdr[6]  <= n_shots;
                hdr[7]  <= {5'd0, bars, sw[1], frozen};
                {hdr[9], hdr[8]}   <= pos;
                {hdr[11], hdr[10]} <= target;
                {hdr[13], hdr[12]} <= 16'(SPR);
                {hdr[15], hdr[14]} <= 16'(W);
                {hdr[17], hdr[16]} <= 16'(H);
                hdr[18] <= bad_k;
                hdr[19] <= timeouts;
                hdr[20] <= ring_no;
                {hdr[22], hdr[21]} <= settle_ms;
                hdr[23] <= 8'd0;
                i_byte  <= 0;
                crc     <= 32'hFFFFFFFF;
                ss      <= S_PREP;
            end
        S_PREP:
            if (i_byte < HDR) begin
                tx_data <= hdr[i_byte];
                ss      <= S_TX;
            end else if (i_byte < HDR + 2 * NPIX) begin
                if (!i_byte[0]) begin          // HDR is even: high byte comes first
                    snd_raddr <= 17'((i_byte - HDR) >> 1);
                    dly_s     <= 2'd3;
                    ss        <= S_FETCH;
                end else begin
                    tx_data <= word[7:0];
                    ss      <= S_TX;
                end
            end else begin
                tx_data <= ~crc[8 * (i_byte - HDR - 2 * NPIX) +: 8];
                ss      <= S_TX;
            end
        S_FETCH:
            if (dly_s != 0) dly_s <= dly_s - 1'b1;
            else begin
                word    <= fb_q;
                tx_data <= fb_q[15:8];
                ss      <= S_TX;
            end
        S_TX:
            if (!tx_busy) begin
                if (i_byte < HDR + 2 * NPIX) crc <= crc32_byte(crc, tx_data);
                ss <= S_TXW;
            end
        S_TXW:
            if (!tx_busy) begin
                if (i_byte == TOTAL - 1) ss <= S_IDLE;
                else begin
                    i_byte <= i_byte + 1'b1;
                    ss     <= S_PREP;
                end
            end
        default: ss <= S_IDLE;
        endcase
    end
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) utx (
        .clk(clk), .rst(rst), .data(tx_data), .start(tx_start), .busy(tx_busy), .tx(USB_TX));

    // ---- VGA ----
    logic [11:0] center_rgb;
    logic        frame_tick, vga_de;
    assign fb_raddr = snd_busy ? snd_raddr : vga_raddr;
    wire [11:0] vga_q = snd_busy ? 12'h000 : {fb_q[15:12], fb_q[10:7], fb_q[4:1]};
    vga_game vga (
        .clk(clk), .rst(rst), .fb_addr(vga_raddr), .fb_q(vga_q),
        .phase(2'd1), .paint(12'h000), .shots(2'd0), .secs(8'd0),
        .frame_tick(frame_tick), .center_rgb(center_rgb),
        .vga_r(VGA_R), .vga_g(VGA_G), .vga_b(VGA_B),
        .vga_hs(VGA_HS), .vga_vs(VGA_VS), .vga_de(vga_de));

    // ---- 7-segment and LEDs ----
    logic [3:0] st_digit;
    always_comb
        case (rs)
        R_IDLE:      st_digit = 4'd0;
        R_LOCK:      st_digit = 4'd1;
        R_MOVE:      st_digit = 4'd2;
        R_SETTLE:    st_digit = 4'd3;
        R_CAPTURE:   st_digit = 4'd4;
        R_SEND:      st_digit = 4'd5;
        R_RELEASE:   st_digit = 4'd6;
        R_DONE:      st_digit = 4'd7;
        default:     st_digit = 4'd1;      // waiting for an SCCB write
        endcase
    logic [19:0] k_bcd, n_bcd, r_bcd;
    bin2bcd16 bk (.bin({8'd0, k}),       .bcd(k_bcd));
    bin2bcd16 bn (.bin({8'd0, n_shots}), .bcd(n_bcd));
    bin2bcd16 br (.bin(retries > 999 ? 16'd999 : retries), .bcd(r_bcd));
    logic [6:0] seg;
    seg7_driver seg7 (
        .clk(clk),
        .digits({k_bcd[7:0], n_bcd[7:0], st_digit, r_bcd[11:0]}),
        .dp_mask(8'b0101_0000),
        .an(AN), .seg(seg), .dp(DP));
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;

    assign LED = {n_frames[4], 5'd0, away, rs == R_DONE, snd_busy, rs == R_CAPTURE,
                  rs == R_SETTLE, moving, frozen, init_nack, id_ok, init_done};
endmodule
