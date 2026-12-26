// top_ring end to end, with the SCCB slave and DVP camera models of
// tb_camera.sv (compile the two together). Scaled down: CLK_HZ = 1 MHz for the
// stepper, ms and baud dividers (the clock itself still runs at 100 MHz), a
// 72-half-step turn and SW[5:4] = 01 meaning 3 photos per turn.
//
// The camera sends frames back to back; every third one (k % 3 == 2) has a
// short line, so dvp_rx rejects it. The test decodes the serial USB_TX line and
// checks for each of the 3 packets: magic, header fields, target = pos =
// round(k * 72 / 3), CRC-32, and that the 320 x 240 pixels are exactly one
// complete good camera frame, newer than the arm time. It also checks the COM8
// lock (E0 during the ring, E7 after), BTNU refused while away from 0, and
// BTND rewinding to 0.
`timescale 1ns / 1ps
module tb_ring;
    localparam int CLK_HZ = 1_000_000;
    localparam int BAUD   = 500_000;           // 2 clocks per bit
    localparam int DIV    = (CLK_HZ + BAUD / 2) / BAUD;
    localparam int SPR    = 72;
    localparam int N      = 3;
    localparam int NPIX   = 320 * 240;
    localparam int TOTAL  = 24 + 2 * NPIX + 4;

    reg clk = 0, resetn = 0, btnc = 0, btnu = 0, btnd = 0;
    reg [15:0] sw = 16'h0000;
    always #5 clk = ~clk;

    wire sioc, siod;
    pullup (sioc);
    pullup (siod);
    sccb_slave_model sccb (.sioc(sioc), .siod(siod));

    wire       pclk, vsync, href;
    wire [7:0] d;
    dvp_cam_model #(.PERIOD(40.0)) cam (.pclk(pclk), .vsync(vsync), .href(href), .d(d));

    wire [15:0] led;
    wire [7:0]  an;
    wire [3:0]  vr, vg, vb, jc;
    wire        ca, cb, cc, cd, ce, cf, cg, dp, hs, vs, xclk, cam_rst, cam_pwdn, utx;
    top_ring #(.CLK_HZ(CLK_HZ), .SPR(SPR), .BAUD(BAUD), .SCCB_QDIV(5), .INIT_WAIT(50),
               .SHOTS1(N)) top (
        .CLK100MHZ(clk), .CPU_RESETN(resetn), .BTNC(btnc), .BTNU(btnu), .BTND(btnd),
        .SW(sw), .LED(led),
        .CA(ca), .CB(cb), .CC(cc), .CD(cd), .CE(ce), .CF(cf), .CG(cg), .DP(dp), .AN(an),
        .VGA_R(vr), .VGA_G(vg), .VGA_B(vb), .VGA_HS(hs), .VGA_VS(vs),
        .JC(jc), .USB_TX(utx),
        .CAM_XCLK(xclk), .CAM_RESET(cam_rst), .CAM_PWDN(cam_pwdn),
        .CAM_PCLK(pclk), .CAM_VSYNC(vsync), .CAM_HREF(href), .CAM_D(d),
        .CAM_SIOC(sioc), .CAM_SIOD(siod));

    integer fails = 0;
    task check(input cond, input [8*64-1:0] what);
        if (!cond) begin fails = fails + 1; $display("  check failed: %0s", what); end
    endtask

    // ---- camera: frames back to back, every third one bad ----
    integer fr = 0;              // frame being sent
    initial begin
        cam.vs_pulse;
        forever begin
            cam.frame(fr, 240, (fr % 3 == 2) ? 100 : -1, 600, 0);
            fr = fr + 1;
        end
    end

    // ---- UART receiver ----
    reg [7:0]  pk [0:TOTAL-1];
    integer    nb = 0, npk = 0;
    reg [7:0]  rx;
    integer    i;
    initial forever begin
        @(negedge utx);
        #(DIV * 10 * 3 / 2 + 1);
        for (i = 0; i < 8; i = i + 1) begin
            rx[i] = utx;
            #(DIV * 10);
        end
        if (utx !== 1'b1) begin fails = fails + 1; $display("  check failed: stop bit"); end
        pk[nb] = rx;
        nb = nb + 1;
        if (nb == TOTAL) begin
            check_packet;
            nb  = 0;
            npk = npk + 1;
        end
    end

    function automatic [31:0] crc_step(input [31:0] c, input [7:0] b);
        reg [31:0] x;
        integer j;
        begin
            x = c ^ {24'd0, b};
            for (j = 0; j < 8; j = j + 1) x = x[0] ? (x >> 1) ^ 32'hEDB88320 : x >> 1;
            crc_step = x;
        end
    endfunction

    integer arm_fr [0:N-1];      // camera frame being sent when photo k was armed
    reg [7:0] com8_seen [0:N-1];
    integer bad_total = 0;

    task check_packet;
        integer j, x, y, k, want, bad, kf;
        reg [31:0] c;
        reg [15:0] p;
        begin
            k = pk[5];
            com8_seen[k % N] = sccb.regs[8'h13];
            check(pk[0] == "C" && pk[1] == "R" && pk[2] == "N" && pk[3] == "G", "magic CRNG");
            check(pk[4] == 1 && k == npk && pk[6] == N, "version, k in order, N");
            check(pk[7] == 8'b011, "flags: frozen, motor on, no bars");
            want = (k * SPR + N / 2) / N;
            check({pk[9], pk[8]} == want && {pk[11], pk[10]} == want, "pos = target = round(k*SPR/N)");
            check({pk[13], pk[12]} == SPR && {pk[15], pk[14]} == 320 && {pk[17], pk[16]} == 240,
                  "SPR, width, height");
            check(pk[19] == 0 && pk[20] == 0 && {pk[22], pk[21]} == 100 && pk[23] == 0,
                  "timeouts, ring number, settle ms");
            bad_total = bad_total + pk[18];
            c = 32'hFFFFFFFF;
            for (j = 0; j < TOTAL - 4; j = j + 1) c = crc_step(c, pk[j]);
            check(~c == {pk[TOTAL-1], pk[TOTAL-2], pk[TOTAL-3], pk[TOTAL-4]}, "CRC-32");
            // the frame number is the green field of pixel (0, 0)
            kf = pk[24][2:0] * 8 + pk[25][7:5];
            check(kf % 3 != 2, "photo is not a rejected frame");
            check(kf > arm_fr[k] % 64, "photo taken after the frame that was in progress at arm");
            bad = 0;
            for (y = 0; y < 240; y = y + 1)
                for (x = 0; x < 320; x = x + 1) begin
                    j = 24 + 2 * (y * 320 + x);
                    p = cam.pix565(kf, x, y);
                    if ({pk[j], pk[j + 1]} !== p) bad = bad + 1;
                end
            check(bad == 0, "all pixels from one good frame, high byte first");
            $display("  photo %0d: pos %0d, frame %0d (armed during %0d), %0d bad frame(s) skipped",
                     k, {pk[9], pk[8]}, kf, arm_fr[k], pk[18]);
        end
    endtask

    // note the frame in progress when each photo is armed
    initial forever begin
        @(top.arm_tog);
        if (top.k < N) arm_fr[top.k] = fr;
    end

    task press_u;
        begin
            btnu = 1;
            repeat (20) @(posedge clk);
            btnu = 0;
            repeat (20) @(posedge clk);
        end
    endtask

    integer t;
    initial begin
        repeat (10) @(posedge clk);
        resetn = 1;
        sw = 16'b0000_0000_0101_0010;   // settle 100 ms, 3 photos, motor on
        t = 0;
        while (!led[0] && t < 200000) begin @(posedge clk); t = t + 1; end
        check(led[0] && led[1] && !led[2], "init done, PID ok, no NACK");
        check(sccb.regs[8'h13] == 8'hE7, "auto exposure on after init");

        press_u;
        check(top.rs != top.R_IDLE, "BTNU starts the ring");
        t = 0;
        while (!led[8] && t < 40_000_000) begin @(posedge clk); t = t + 1; end
        check(led[8], "ring done (LED8)");
        repeat (100) @(posedge clk);
        check(npk == N, "N packets received");
        for (t = 0; t < N; t = t + 1) check(com8_seen[t] == 8'hE0, "COM8 = E0 during the ring");
        check(sccb.regs[8'h13] == 8'hE7, "COM8 = E7 after the ring");
        check(bad_total > 0 && top.retries == bad_total, "rejected frames counted");
        check(top.pos == 48 && led[9], "turntable at the last photo, away from 0");
        check(top.k_bcd[7:0] == 8'h02, "7-seg shows the last photo");

        press_u;
        check(top.rs == top.R_DONE, "BTNU refused while away from 0");

        btnd = 1;
        t = 0;
        while (led[9] && t < 5_000_000) begin @(posedge clk); t = t + 1; end
        btnd = 0;
        check(!led[9] && top.pos == 0, "BTND rewinds to 0");
        check(sccb.errors == 0, "no SCCB protocol errors");

        if (fails == 0) $display("PASS: top_ring 3-photo ring, packets, CRC, exposure lock, rewind");
        else            $display("FAIL: %0d check(s)", fails);
        $finish;
    end
endmodule
