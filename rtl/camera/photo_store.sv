// OV7670 photos taken during a LiDAR scan, stored in DDR2 for point_color.
//
// The camera sits on the turntable axis. While a scan runs, photo k is taken at the
// first station at or past round(k * SPR / SHOTS) half-steps, k = 0..PHOTOS-1, while
// the LiDAR is drained and the turntable stands still: `hold` keeps scan_ctrl at the
// station until the photo is in memory. With a single-direction travel of about 200
// degrees and SHOTS = 26 that is 15 photos.
//
// A photo is the next complete frame after the one in progress. Its pixels go through
// a small FIFO into memory as they arrive (there is no room for a frame buffer next to
// the live renderer): photo k fills the FRAME_WORDS words from PHOTO_BASE + k *
// FRAME_WORDS, four RGB565 pixels a word, pixel 4j+L in bits 16L+15..16L, row by row
// as the sensor sends them (320 x 240). A frame that is cut short, has the wrong
// shape or overflows the FIFO is taken again, up to RETRIES times; after that the
// photo is left out and the scan goes on.
//
// Auto exposure, gain and white balance run until the scan starts, are frozen for the
// scan (COM8 = E0) so the photos match, and are released when it ends.
`timescale 1ns/1ps
module photo_store #(
    parameter integer CLK_HZ = 81250000,
    parameter integer SPR = 4096, SHOTS = 26, PHOTOS = 16,
    parameter integer PHOTO_BASE = 3887104,
    parameter integer SCCB_QDIV = 203,       // 100 kHz SCCB at 81.25 MHz
    parameter integer INIT_WAIT = 812500,    // 10 ms
    parameter integer MS = CLK_HZ / 1000,    // clocks per ms; the testbench shrinks it
    parameter integer TIMEOUT_MS = 1000,     // per attempt
    parameter integer RETRIES = 4,
    parameter integer FIFO_DEPTH = 512
) (
    input logic clk, rst,
    input logic enable,                      // take photos in the scans that start now
    input logic scanning,                    // level: a scan is under way
    input logic station,                     // level: scan_ctrl is about to leave a good station
    input logic [15:0] pos,
    output logic hold,                       // keep scan_ctrl at the station
    input logic [3:0] shot,                  // photo table, read by point_color
    output logic shot_ok,
    output logic [15:0] shot_pos,
    output logic [4:0] taken,                // photos in memory from the latest scan
    output logic [7:0] retries,              // bad frames retaken in the latest scan
    output logic camera_ready, frozen, busy,
    output logic req, we,
    output logic [21:0] addr,
    output logic [63:0] wdata,
    input logic ack,
    // camera
    input logic cam_pclk, cam_vsync, cam_href,
    input logic [7:0] cam_d,
    output logic cam_reset, cam_pwdn,
    inout wire cam_sioc, cam_siod
);
    localparam integer FRAME_WORDS = 320 * 240 / 4;
    localparam integer AW = $clog2(FIFO_DEPTH);
    assign cam_reset = !rst;
    assign cam_pwdn = 1'b0;
    assign we = 1'b1;

    // ---- SCCB: init once after reset, then single register writes ----
    logic init_kick, init_done, init_nack, id_ok, cam_wr;
    logic [7:0] cam_wdata;
    always_ff @(posedge clk) init_kick <= 0;  // the sequence also runs after rst
    ov7670_init #(.QDIV(SCCB_QDIV), .WAIT_CYC(INIT_WAIT)) init (
        .clk, .rst, .start(init_kick), .bars(1'b0),
        .wr(cam_wr), .wr_addr(8'h13), .wr_data(cam_wdata),
        .busy(), .done(init_done), .nack(init_nack), .pid(), .ver(), .id_ok,
        .sioc(cam_sioc), .siod(cam_siod));
    assign camera_ready = init_done && id_ok && !init_nack;

    // ---- PCLK side: grab one frame into the FIFO ----
    logic [1:0] prst_s = 2'b11;
    always_ff @(posedge cam_pclk) prst_s <= {prst_s[0], rst};
    wire prst = prst_s[1];
    logic px_we, frame_end, frame_ok;
    logic [16:0] px_addr;
    logic [15:0] px_raw;
    dvp_rx #(.W(320), .H(240)) rx (
        .pclk(cam_pclk), .rst(prst), .vsync(cam_vsync), .href(cam_href), .d(cam_d),
        .we(px_we), .waddr(px_addr), .wdata(), .raw(px_raw),
        .frame_end, .frame_ok, .line_bytes(), .lines());

    // arm (toggle): let the frame in progress end, push the next one, then toggle done
    // with grab_ok telling whether dvp_rx found it well formed.
    typedef enum logic [1:0] {G_IDLE, G_WAIT, G_GRAB} grab_t;
    grab_t grab;
    logic arm_tog = 0, done_tog = 0, grab_ok = 0;
    logic [2:0] arm_s = 0;
    logic [47:0] gather;
    logic push;
    logic [64:0] push_word;                  // {first word of the frame, four pixels}
    always_ff @(posedge cam_pclk) begin
        arm_s <= {arm_s[1:0], arm_tog};
        push <= 0;
        if (prst) grab <= G_IDLE;
        else if (arm_s[2] != arm_s[1]) grab <= G_WAIT;
        else if (frame_end) case (grab)
            G_WAIT: grab <= G_GRAB;
            G_GRAB: begin
                grab_ok <= frame_ok;
                done_tog <= !done_tog;
                grab <= G_IDLE;
            end
            default: ;
        endcase
        if (grab == G_GRAB && px_we) begin
            case (px_addr[1:0])
                2'd0: gather[15:0] <= px_raw;
                2'd1: gather[31:16] <= px_raw;
                2'd2: gather[47:32] <= px_raw;
                2'd3: begin
                    push <= 1;
                    push_word <= {px_addr[16:2] == 0, px_raw, gather};
                end
            endcase
        end
    end

    // ---- dual-clock FIFO, Gray-coded pointers ----
    (* ram_style="block" *) logic [64:0] fifo [0:FIFO_DEPTH-1];
    logic [AW:0] wptr = 0, wgray = 0, rptr = 0, rgray = 0;
    (* ASYNC_REG="TRUE" *) logic [AW:0] rgray_w1 = 0, rgray_w2 = 0, wgray_r1 = 0, wgray_r2 = 0;
    function automatic [AW:0] bin2gray(input logic [AW:0] b);
        bin2gray = b ^ (b >> 1);
    endfunction
    function automatic [AW:0] gray2bin(input logic [AW:0] g);
        for (int n = AW; n >= 0; n--) gray2bin[n] = n == AW ? g[n] : gray2bin[n+1] ^ g[n];
    endfunction
    wire full = wgray == {~rgray_w2[AW:AW-1], rgray_w2[AW-2:0]};
    always_ff @(posedge cam_pclk) begin
        rgray_w1 <= rgray;
        rgray_w2 <= rgray_w1;
        if (push && !full) begin
            fifo[wptr[AW-1:0]] <= push_word;
            wptr <= wptr + 1'b1;
            wgray <= bin2gray(wptr + 1'b1);
        end
    end
    wire empty = rgray == wgray_r2;
    logic pop;
    logic [64:0] fifo_q;
    always_ff @(posedge clk) begin
        wgray_r1 <= wgray;
        wgray_r2 <= wgray_r1;
        if (pop) begin
            fifo_q <= fifo[rptr[AW-1:0]];
            rptr <= rptr + 1'b1;
            rgray <= bin2gray(rptr + 1'b1);
        end
    end

    // ---- clk side: FIFO to memory ----
    logic [2:0] done_s = 0;
    logic [1:0] ok_s = 0;
    always_ff @(posedge clk) begin
        done_s <= {done_s[1:0], done_tog};
        ok_s <= {ok_s[0], grab_ok};          // settled long before done arrives
    end
    wire grabbed = done_s[2] != done_s[1];
    logic popped;                            // fifo_q holds a word to write
    logic [14:0] word_index;
    logic [15:0] words;                      // words of this frame in memory
    logic writing;
    assign pop = writing && !empty && !popped && !req;

    // ---- sequencer ----
    typedef enum logic [3:0] {P_IDLE, P_LOCK, P_RUN, P_ARM, P_CAPTURE, P_DRAIN, P_CHECK,
                              P_NEXT, P_UNLOCK, P_WAIT_SCCB} phase_t;
    phase_t phase, after_sccb;
    logic run;                               // photos in this scan
    logic [4:0] k;
    logic [15:0] slot_pos [0:PHOTOS];
    initial for (int j = 0; j <= PHOTOS; j++) slot_pos[j] = (j * SPR + SHOTS / 2) / SHOTS;
    logic [15:0] taken_pos [0:PHOTOS-1];
    logic [PHOTOS-1:0] valid;
    logic [3:0] attempts, dly;
    logic [31:0] tick = 0;
    logic [15:0] ms_left;
    logic [3:0] drain_wait;
    logic scanning_q;
    wire ms_tick = tick == MS - 1;
    always_ff @(posedge clk) tick <= ms_tick ? 32'd0 : tick + 1'b1;
    // A station that comes while exposure is still being frozen waits for it.
    wire starting = phase == P_LOCK || phase == P_WAIT_SCCB && after_sccb == P_RUN;
    wire want = (phase == P_RUN || starting) && station && run && k < PHOTOS && pos >= slot_pos[k];
    assign hold = want || phase == P_ARM || phase == P_CAPTURE || phase == P_DRAIN
                  || phase == P_CHECK || phase == P_NEXT;
    assign busy = phase != P_IDLE && phase != P_RUN || req;   // owns the memory
    assign shot_ok = valid[shot];
    assign shot_pos = taken_pos[shot];

    always_ff @(posedge clk) begin
        cam_wr <= 0;
        scanning_q <= scanning;
        if (pop) popped <= 1;
        if (rst) begin
            phase <= P_IDLE;
            run <= 0;
            frozen <= 0;
            valid <= 0;
            taken <= 0;
            retries <= 0;
            req <= 0;
            popped <= 0;
            writing <= 0;
            k <= 0;
        end else begin
            // Memory writes run on their own while `writing`.
            // Words left over from an attempt that timed out, and anything past the
            // end of the frame, are dropped: the frame must never spill out of its slot.
            if (popped && !req) begin
                wdata <= fifo_q[63:0];
                addr <= 22'(PHOTO_BASE) + 22'(k) * FRAME_WORDS + 22'(fifo_q[64] ? 15'd0 : word_index);
                word_index <= fifo_q[64] ? 15'd1 : word_index + 1'b1;
                if (fifo_q[64]) words <= 16'd1;
                else if (words != 0) words <= words + 1'b1;
                req <= fifo_q[64] || (words != 0 && word_index < FRAME_WORDS);
                popped <= 0;
            end
            if (req && ack) req <= 0;
            case (phase)
                P_IDLE: if (scanning && !scanning_q) begin
                    run <= enable && camera_ready;
                    valid <= 0;
                    taken <= 0;
                    retries <= 0;
                    k <= 0;
                    phase <= enable && camera_ready ? P_LOCK : P_RUN;
                end
                P_LOCK: begin                // freeze exposure for the whole scan
                    cam_wr <= 1;
                    cam_wdata <= 8'hE0;
                    frozen <= 1;
                    dly <= 4'd3;
                    after_sccb <= P_RUN;
                    phase <= P_WAIT_SCCB;
                end
                P_WAIT_SCCB: if (dly != 0) dly <= dly - 1'b1;
                else if (init_done) phase <= after_sccb;
                P_RUN: if (!scanning) phase <= frozen ? P_UNLOCK : P_IDLE;
                else if (want) begin
                    attempts <= 0;
                    phase <= P_ARM;
                end
                P_ARM: begin
                    arm_tog <= !arm_tog;
                    words <= 0;
                    writing <= 1;
                    ms_left <= 16'(TIMEOUT_MS);
                    phase <= P_CAPTURE;
                end
                P_CAPTURE: if (grabbed) begin
                    drain_wait <= 4'd15;
                    phase <= P_DRAIN;
                end else if (ms_left == 0) begin
                    phase <= P_CHECK;        // no frame: words stay short
                    writing <= 0;
                end else if (ms_tick) ms_left <= ms_left - 1'b1;
                P_DRAIN: begin
                    // The last words were pushed before done toggled; let the pointers
                    // cross, then wait for the FIFO and the bus to empty.
                    if (drain_wait != 0) drain_wait <= drain_wait - 1'b1;
                    else if (empty && !popped && !req && !pop) begin
                        writing <= 0;
                        phase <= P_CHECK;
                    end
                end
                P_CHECK: begin
                    if (ok_s[1] && words == FRAME_WORDS && ms_left != 0) begin
                        valid[k] <= 1;
                        taken_pos[k] <= pos;
                        taken <= taken + 1'b1;
                        phase <= P_NEXT;
                    end else begin
                        if (retries != 8'hff) retries <= retries + 1'b1;
                        if (attempts == RETRIES) phase <= P_NEXT;   // leave this photo out
                        else begin
                            attempts <= attempts + 1'b1;
                            phase <= P_ARM;
                        end
                    end
                end
                P_NEXT: begin
                    k <= k + 1'b1;
                    phase <= P_RUN;
                end
                P_UNLOCK: begin
                    cam_wr <= 1;
                    cam_wdata <= 8'hE7;
                    frozen <= 0;
                    dly <= 4'd3;
                    after_sccb <= P_IDLE;
                    phase <= P_WAIT_SCCB;
                end
                default: phase <= P_IDLE;
            endcase
        end
    end
endmodule
