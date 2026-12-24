// OV7670 camera path tests (rtl/camera/*). Three tops, each prints one PASS/FAIL line:
//
//   tb_cam_sccb  ov7670_init + sccb_master against an SCCB slave model:
//                bus protocol, chip ID read, every register write, SIOC rate,
//                colour-bar re-init, and a missing camera (NACK, no ID)
//   tb_cam_dvp   dvp_rx + cam_frame_buf against a DVP camera model:
//                partial first frame ignored, good frames bit-exact in the
//                buffer, short / long / odd lines, missing and extra lines,
//                VSYNC in the middle of a line, recovery afterwards
//   tb_cam_top   top_camera end to end: init, two frames, clock-crossed
//                statistics, 7-seg digits, SW[0] re-init; writes the
//                captured frame to sim/out/cam_top.ppm
`timescale 1ns / 1ps

// ---------------------------------------------------------------------------
// SCCB slave (OV7670 register file). 8-bit write ID 0x42. Answers only while
// present = 1. Counts protocol errors: a START with no STOP before it, a
// STOP in the middle of a byte (both also catch SIOD changing while SIOC is
// high), and SIOD changing less than MARGIN from a SIOC edge (setup/hold).
// The model's own SIOD output changes DELAY after the SIOC falling edge.
module sccb_slave_model #(
    parameter [7:0] ID = 8'h42,
    parameter real MARGIN = 10.0,
    parameter real DELAY  = 20.0
) (
    inout wire sioc,
    inout wire siod
);
    reg [7:0] regs [0:255];
    reg [7:0] log_addr [0:255];
    reg [7:0] log_data [0:255];
    reg       present = 1'b1;
    reg       drive_low = 1'b0;
    reg       active = 1'b0, matched = 1'b0, rd_mode = 1'b0;
    reg [7:0] sh, ptr;
    integer   bitc = 0, byte_i = 0, nwrites = 0, nreads = 0, errors = 0, k;

    assign #(DELAY) siod = drive_low ? 1'b0 : 1'bz;
    wire scl = sioc !== 1'b0;
    wire sda = siod !== 1'b0;

    realtime t_scl = -1.0e6, t_sda = -1.0e6;
    always @(scl) begin
        if ($realtime - t_sda < MARGIN) errors = errors + 1;
        t_scl = $realtime;
    end
    always @(sda) begin
        if ($realtime - t_scl < MARGIN) errors = errors + 1;
        t_sda = $realtime;
    end

    initial begin
        for (k = 0; k < 256; k = k + 1) regs[k] = 8'h00;
        regs[8'h0A] = 8'h76;    // PID
        regs[8'h0B] = 8'h73;    // VER
    end

    task clear_log;
        begin nwrites = 0; nreads = 0; errors = 0; end
    endtask

    always @(negedge sda) if (scl) begin            // START
        if (active) errors = errors + 1;
        active = 1'b1; bitc = 0; byte_i = 0; matched = 1'b0; rd_mode = 1'b0;
        drive_low = 1'b0;
    end
    always @(posedge sda) if (scl) begin            // STOP
        // the STOP's own rising SIOC counts as one clock
        if (active && bitc > 1) errors = errors + 1;
        active = 1'b0; drive_low = 1'b0;
    end

    always @(posedge scl) if (active) begin
        if (bitc < 8 && !(rd_mode && byte_i >= 1)) sh = {sh[6:0], sda};
        bitc = bitc + 1;
    end

    always @(negedge scl) if (active) begin
        if (bitc == 8) begin
            if (rd_mode && byte_i >= 1)
                drive_low = 1'b0;                   // master sends NA
            else begin
                if (byte_i == 0) begin
                    matched = present && sh[7:1] == ID[7:1];
                    rd_mode = sh[0];
                    if (matched && rd_mode) nreads = nreads + 1;
                end else if (matched) begin
                    if (byte_i == 1) ptr = sh;
                    else begin
                        regs[ptr] = sh;
                        log_addr[nwrites[7:0]] = ptr;
                        log_data[nwrites[7:0]] = sh;
                        nwrites = nwrites + 1;
                        ptr = ptr + 1;
                    end
                end
                drive_low = matched;                // ACK
            end
        end else if (bitc == 9) begin
            bitc = 0;
            byte_i = byte_i + 1;
            drive_low = 1'b0;
            if (rd_mode && matched && byte_i == 1) drive_low = !regs[ptr][7];
        end else if (rd_mode && matched && byte_i == 1 && bitc >= 1 && bitc <= 7)
            drive_low = !regs[ptr][7 - bitc];
    end
endmodule

// ---------------------------------------------------------------------------
// DVP camera: QVGA RGB565, data changes on the falling PCLK edge.
module dvp_cam_model #(
    parameter real PERIOD = 30.0,
    parameter integer HBLANK = 16,
    parameter integer VSLEN  = 12
) (
    output reg       pclk,
    output reg       vsync,
    output reg       href,
    output reg [7:0] d
);
    initial begin pclk = 0; vsync = 0; href = 0; d = 0; end
    always #(PERIOD / 2) pclk = ~pclk;

    function [15:0] pix565(input integer k, input integer x, input integer y);
        reg [4:0] r, b;
        reg [5:0] g;
        begin
            r = x[8:4] ^ k[4:0];
            g = y[7:2] + k[5:0];
            b = x[4:0] + y[4:0];
            pix565 = {r, g, b};
        end
    endfunction

    // what dvp_rx must store for that pixel
    function [11:0] pix444(input integer k, input integer x, input integer y);
        reg [15:0] p;
        begin
            p = pix565(k, x, y);
            pix444 = {p[15:12], p[10:7], p[4:1]};
        end
    endfunction

    task idle(input integer n);
        begin repeat (n) @(negedge pclk); end
    endtask

    task vs_pulse;
        begin
            @(negedge pclk) vsync = 1;
            idle(VSLEN);
            @(negedge pclk) vsync = 0;
            idle(20);
        end
    endtask

    // one line of nbytes; cut = raise VSYNC after half of it, with HREF still high
    task line(input integer k, input integer y, input integer nbytes, input integer cut);
        integer i;
        reg [15:0] p;
        begin
            for (i = 0; i < nbytes; i = i + 1) begin
                p = pix565(k, i / 2, y);
                @(negedge pclk);
                href = 1;
                d = (i % 2 == 0) ? p[15:8] : p[7:0];
                if (cut && i == nbytes / 2) begin
                    vsync = 1;
                    @(negedge pclk) href = 0;
                    idle(VSLEN);
                    @(negedge pclk) vsync = 0;
                    idle(20);
                    i = nbytes;
                end
            end
            @(negedge pclk) href = 0;
            d = 8'h00;
            idle(HBLANK);
        end
    endtask

    // nl lines; line bad_ln has bad_bytes bytes; cut: VSYNC inside the last line.
    // Ends with the VSYNC pulse that closes this frame and opens the next one.
    task frame(input integer k, input integer nl, input integer bad_ln,
               input integer bad_bytes, input integer cut);
        integer y;
        begin
            for (y = 0; y < nl; y = y + 1)
                if (cut && y == nl - 1) line(k, y, 640, 1);
                else line(k, y, y == bad_ln ? bad_bytes : 640, 0);
            if (!cut) vs_pulse;
        end
    endtask
endmodule

// ---------------------------------------------------------------------------
module tb_cam_sccb;
    localparam QDIV = 5;
    reg clk = 0, rst = 1, start = 0, bars = 0;
    always #5 clk = ~clk;

    wire sioc, siod;
    pullup (sioc);
    pullup (siod);

    wire       busy, done, nack, id_ok;
    wire [7:0] pid, ver;
    ov7670_init #(.QDIV(QDIV), .WAIT_CYC(50)) dut (
        .clk(clk), .rst(rst), .start(start), .bars(bars),
        .busy(busy), .done(done), .nack(nack), .pid(pid), .ver(ver), .id_ok(id_ok),
        .sioc(sioc), .siod(siod));
    sccb_slave_model cam (.sioc(sioc), .siod(siod));

    integer fails = 0, n;
    task check(input cond, input [8*64-1:0] what);
        if (!cond) begin fails = fails + 1; $display("  check failed: %0s", what); end
    endtask

    task wait_done;
        integer t;
        begin
            t = 0;
            @(posedge clk);
            while (!done && t < 200000) begin @(posedge clk); t = t + 1; end
            check(done, "init finished");
        end
    endtask

    task kick;
        begin @(posedge clk) start = 1; @(posedge clk) start = 0; end
    endtask

    // expected writes after the soft reset (independent copy of the table)
    reg [15:0] exp_tab [0:30];
    initial begin
        exp_tab[0]  = 16'h1204; exp_tab[1]  = 16'h1100; exp_tab[2]  = 16'h0C04;
        exp_tab[3]  = 16'h3E19; exp_tab[4]  = 16'h703A; exp_tab[5]  = 16'h7135;
        exp_tab[6]  = 16'h7211; exp_tab[7]  = 16'h73F1; exp_tab[8]  = 16'hA202;
        exp_tab[9]  = 16'h40D0; exp_tab[10] = 16'h8C00; exp_tab[11] = 16'h0400;
        exp_tab[12] = 16'h1500; exp_tab[13] = 16'h3A04; exp_tab[14] = 16'h1716;
        exp_tab[15] = 16'h1804; exp_tab[16] = 16'h3224; exp_tab[17] = 16'h1902;
        exp_tab[18] = 16'h1A7A; exp_tab[19] = 16'h030A; exp_tab[20] = 16'h1418;
        exp_tab[21] = 16'h4FB3; exp_tab[22] = 16'h50B3; exp_tab[23] = 16'h5100;
        exp_tab[24] = 16'h523D; exp_tab[25] = 16'h53A7; exp_tab[26] = 16'h54E4;
        exp_tab[27] = 16'h589E; exp_tab[28] = 16'h3DC0; exp_tab[29] = 16'hB084;
        exp_tab[30] = 16'h13E7;
    end

    // SIOC period inside a byte
    realtime t_prev = 0, t_per = 0;
    always @(posedge sioc) begin
        if (t_prev > 0 && $realtime - t_prev < 100 * QDIV) t_per = $realtime - t_prev;
        t_prev = $realtime;
    end

    initial begin
        repeat (5) @(posedge clk);
        rst = 0;

        // 1. normal bring-up
        wait_done;
        check(pid == 8'h76 && ver == 8'h73, "PID/VER read back 76/73");
        check(id_ok, "id_ok");
        check(!nack, "no NACK");
        check(cam.errors == 0, "no SCCB protocol errors");
        check(cam.nreads == 2, "two register reads");
        check(cam.nwrites == 32, "soft reset + 31 table writes");
        check(cam.log_addr[0] == 8'h12 && cam.log_data[0] == 8'h80, "first write is COM7 = 80 (reset)");
        for (n = 0; n < 31; n = n + 1)
            if ({cam.log_addr[n + 1], cam.log_data[n + 1]} != exp_tab[n]) begin
                fails = fails + 1;
                $display("  write %0d: got %h=%h, expected %h=%h", n + 1,
                         cam.log_addr[n + 1], cam.log_data[n + 1], exp_tab[n][15:8], exp_tab[n][7:0]);
            end
        check(t_per == 4 * QDIV * 10, "SIOC period = 4*QDIV clocks");

        // 2. colour bars: re-run with bars = 1
        cam.clear_log;
        bars = 1;
        kick;
        wait_done;
        check(cam.regs[8'h70] == 8'hBA, "SCALING_XSC = BA (colour bars)");
        check(cam.nwrites == 32 && cam.errors == 0, "re-init writes, no errors");

        // 3. no camera on the bus
        cam.clear_log;
        cam.present = 0;
        kick;
        wait_done;
        check(nack, "NACK reported without a camera");
        check(pid == 8'hFF && !id_ok, "PID reads FF, id_ok low");
        check(cam.nwrites == 0, "nothing written");

        if (fails == 0) $display("PASS: SCCB init, ID read, 32 writes, colour bars, no-camera NACK");
        else            $display("FAIL: %0d check(s)", fails);
        $finish;
    end
endmodule

// ---------------------------------------------------------------------------
module tb_cam_dvp;
    wire       pclk, vsync, href;
    wire [7:0] d;
    dvp_cam_model cam (.pclk(pclk), .vsync(vsync), .href(href), .d(d));

    reg rst = 1;
    wire        we, frame_end, frame_ok;
    wire [16:0] waddr;
    wire [11:0] wdata, rdata;
    wire [10:0] line_bytes;
    wire [9:0]  lines;
    dvp_rx dut (
        .pclk(pclk), .rst(rst), .vsync(vsync), .href(href), .d(d),
        .we(we), .waddr(waddr), .wdata(wdata),
        .frame_end(frame_end), .frame_ok(frame_ok), .line_bytes(line_bytes), .lines(lines));
    cam_frame_buf fb (
        .wclk(pclk), .we(we), .waddr(waddr), .wdata(wdata),
        .rclk(pclk), .raddr(17'd0), .rdata(rdata));

    integer fails = 0, nframes = 0, seen;
    always @(posedge pclk) if (frame_end) nframes = nframes + 1;

    task check(input cond, input [8*64-1:0] what);
        if (!cond) begin fails = fails + 1; $display("  check failed: %0s", what); end
    endtask

    // the frame just sent must have been reported once, with these results
    task expect_frame(input ok, input integer nl, input integer nb, input [8*64-1:0] what);
        begin
            repeat (4) @(posedge pclk);
            seen = seen + 1;
            if (nframes != seen || frame_ok !== ok || lines != nl || line_bytes != nb) begin
                fails = fails + 1;
                $display("  %0s: frames %0d (want %0d) ok %b (want %b) lines %0d (want %0d) bytes %0d (want %0d)",
                         what, nframes, seen, frame_ok, ok, lines, nl, line_bytes, nb);
            end
        end
    endtask

    task check_buffer(input integer k);
        integer x, y, bad;
        reg [11:0] got, want;
        begin
            bad = 0;
            for (y = 0; y < 240; y = y + 1)
                for (x = 0; x < 320; x = x + 1) begin
                    got  = fb.peek(y * 320 + x);
                    want = cam.pix444(k, x, y);
                    if (got !== want) begin
                        if (bad < 5) $display("  pixel (%0d,%0d): got %h want %h", x, y, got, want);
                        bad = bad + 1;
                    end
                end
            check(bad == 0, "frame buffer matches the camera frame");
        end
    endtask

    initial begin
        seen = 0;
        repeat (4) @(posedge pclk);
        rst = 0;

        // reset released in the middle of a frame: these lines must be ignored
        repeat (10) cam.line(9, 0, 640, 0);
        cam.vs_pulse;
        repeat (4) @(posedge pclk);
        check(nframes == 0, "partial first frame ignored");

        cam.frame(1, 240, -1, 0, 0);     expect_frame(1, 240, 640, "good frame 1");
        check_buffer(1);
        cam.frame(2, 240, 100, 638, 0);  expect_frame(0, 240, 640, "short line");
        cam.frame(3, 240, 5, 641, 0);    expect_frame(0, 240, 640, "odd byte count");
        cam.frame(4, 240, 7, 700, 0);    expect_frame(0, 240, 640, "long line");
        cam.frame(5, 239, -1, 0, 0);     expect_frame(0, 239, 640, "missing line");
        cam.frame(6, 241, -1, 0, 0);     expect_frame(0, 241, 640, "extra line");
        cam.frame(7, 120, -1, 0, 1);     expect_frame(0, 119, 320, "VSYNC inside a line");
        cam.frame(8, 240, -1, 0, 0);     expect_frame(1, 240, 640, "good frame after errors");
        check_buffer(8);

        if (fails == 0) $display("PASS: DVP capture, 2 good frames bit-exact, 6 bad frames detected");
        else            $display("FAIL: %0d check(s)", fails);
        $finish;
    end
endmodule

// ---------------------------------------------------------------------------
module tb_cam_top;
    reg clk = 0, resetn = 0, btnc = 0;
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
    wire        ca, cb, cc, cd, ce, cf, cg, dp, hs, vs, xclk, cam_rst, cam_pwdn;
    wire [3:0]  vr, vg, vb;
    top_camera #(.SCCB_QDIV(5), .INIT_WAIT(50)) top (
        .CLK100MHZ(clk), .CPU_RESETN(resetn), .BTNC(btnc), .SW(sw), .LED(led),
        .CA(ca), .CB(cb), .CC(cc), .CD(cd), .CE(ce), .CF(cf), .CG(cg), .DP(dp), .AN(an),
        .VGA_R(vr), .VGA_G(vg), .VGA_B(vb), .VGA_HS(hs), .VGA_VS(vs),
        .CAM_XCLK(xclk), .CAM_RESET(cam_rst), .CAM_PWDN(cam_pwdn),
        .CAM_PCLK(pclk), .CAM_VSYNC(vsync), .CAM_HREF(href), .CAM_D(d),
        .CAM_SIOC(sioc), .CAM_SIOD(siod));

    integer fails = 0, fd, x, y, bad;
    reg [11:0] p;
    task check(input cond, input [8*64-1:0] what);
        if (!cond) begin fails = fails + 1; $display("  check failed: %0s", what); end
    endtask

    task wait_init;
        integer t;
        begin
            t = 0;
            repeat (10) @(posedge clk);
            while (!led[0] && t < 200000) begin @(posedge clk); t = t + 1; end
            check(led[0], "init done (LED0)");
        end
    endtask

    initial begin
        repeat (10) @(posedge clk);
        check(cam_rst === 1'b0 && cam_pwdn === 1'b0, "camera held in reset during CPU reset");
        resetn = 1;
        repeat (10) @(posedge clk);
        check(cam_rst === 1'b1, "camera reset released");
        wait_init;
        check(led[1] && !led[2], "PID ok (LED1), no NACK (LED2)");

        cam.vs_pulse;
        cam.frame(1, 240, -1, 0, 0);
        cam.frame(2, 240, -1, 0, 0);
        repeat (20) @(posedge clk);
        check(top.n_good == 2 && top.n_bad == 0, "two good frames counted");
        check(top.st_bytes == 640 && top.st_lines == 240, "line bytes / lines crossed to 100 MHz");
        check(led[3], "last frame good (LED3)");
        check(top.digits == 32'h7673_1002, "7-seg shows 76 73 1 002");
        sw[15:14] = 2'd2; #1;
        check(top.digits[11:0] == 12'h280, "SW[15:14]=10 shows 280");
        sw[15:14] = 2'd3; #1;
        check(top.digits[11:0] == 12'h0F0, "SW[15:14]=11 shows 0F0");

        bad = 0;
        fd = $fopen("out/cam_top.ppm", "w");
        $fwrite(fd, "P3\n320 240\n15\n");
        for (y = 0; y < 240; y = y + 1)
            for (x = 0; x < 320; x = x + 1) begin
                p = top.fb.peek(y * 320 + x);
                if (p !== cam.pix444(2, x, y)) bad = bad + 1;
                $fwrite(fd, "%0d %0d %0d\n", p[11:8], p[7:4], p[3:0]);
            end
        $fclose(fd);
        check(bad == 0, "frame buffer holds frame 2");

        // SW[0] -> colour bars, init runs again
        sw[0] = 1;
        repeat (20) @(posedge clk);
        check(!led[0], "init restarted by SW[0]");
        wait_init;
        check(sccb.regs[8'h70] == 8'hBA, "colour-bar bit written");
        check(sccb.errors == 0, "no SCCB protocol errors");

        if (fails == 0) $display("PASS: top_camera init, capture, statistics, display, SW[0] re-init");
        else            $display("FAIL: %0d check(s)", fails);
        $finish;
    end
endmodule
