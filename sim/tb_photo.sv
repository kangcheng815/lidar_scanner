// photo_store: a scan with stations every 5 half-steps (SPR 72, 6 photos a turn, 4
// slots), the camera model sending frames back to back with every fifth one
// malformed, and a memory that answers after a random delay. Checks that the scan is
// held at the right stations only, that every photo in memory is one complete, good
// frame, the photo table, exposure frozen during the scan and released after it, and
// that a scan with photos switched off is never held.
`timescale 1ns/1ps
module tb_photo;
    localparam int SPR = 72, SHOTS = 6, PHOTOS = 4, BASE = 1000, FRAME_WORDS = 19200;
    logic clk = 0, rst = 1;
    always #5 clk = ~clk;

    wire sioc, siod;
    pullup (sioc);
    pullup (siod);
    sccb_slave_model sccb (.sioc(sioc), .siod(siod));
    wire pclk, vsync, href;
    wire [7:0] d;
    dvp_cam_model #(.PERIOD(40.0)) cam (.pclk(pclk), .vsync(vsync), .href(href), .d(d));

    logic enable = 0, scanning = 0, station = 0;
    logic [15:0] pos = 0;
    logic [3:0] shot = 0;
    wire hold, shot_ok, camera_ready, frozen, busy, req, we;
    wire [15:0] shot_pos;
    wire [4:0] taken;
    wire [7:0] retries;
    wire [21:0] addr;
    wire [63:0] wdata;
    logic ack = 0;
    wire cam_reset, cam_pwdn;
    photo_store #(.CLK_HZ(100_000_000), .SPR(SPR), .SHOTS(SHOTS), .PHOTOS(PHOTOS),
                  .PHOTO_BASE(BASE), .SCCB_QDIV(5), .INIT_WAIT(50), .MS(1000),
                  .TIMEOUT_MS(3000), .RETRIES(4)) dut (
        .clk, .rst, .enable, .scanning, .station, .pos, .hold, .shot, .shot_ok, .shot_pos,
        .taken, .retries, .camera_ready, .frozen, .busy, .req, .we, .addr, .wdata, .ack,
        .cam_pclk(pclk), .cam_vsync(vsync), .cam_href(href), .cam_d(d),
        .cam_reset, .cam_pwdn, .cam_sioc(sioc), .cam_siod(siod));

    integer fails = 0, retaken;
    task check(input cond, input [8*72-1:0] what);
        if (!cond) begin fails++; $display("  check failed: %0s", what); end
    endtask

    // Camera: frames back to back; every fifth one has a short line.
    integer fk = 0;
    initial forever begin
        cam.frame(fk, 240, fk % 5 == 3 ? 100 : -1, 600, 0);
        fk++;
    end

    // Memory
    logic [63:0] mem [int];
    logic [15:0] lfsr = 16'hbeef;
    logic [2:0] wait_n = 0;
    integer writes = 0;
    always @(posedge clk) begin
        lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        ack <= 0;
        if (req && !ack) begin
            if (wait_n == 0) wait_n <= 3'(lfsr[1:0]) + 1;
            else if (wait_n == 1) begin
                wait_n <= 0;
                ack <= 1;
                if (!we) begin fails++; $display("  photo_store read memory"); end
                if (addr < BASE || addr >= BASE + PHOTOS * FRAME_WORDS) begin
                    fails++;
                    $display("  write outside the photos: %0d", addr);
                end
                mem[addr] = wdata;
                writes++;
            end else wait_n <= wait_n - 1;
        end
    end
    always @(posedge clk) if (!scanning && req && !busy) begin
        fails++;
        $display("  memory request without busy");
    end

    // One run: stations at 0, 5, ... 40. Returns the stations that were held.
    integer held [$];
    task run_scan(input logic photos);
        held.delete();
        enable = photos;
        @(posedge clk) scanning <= 1;
        repeat (20) @(posedge clk);
        for (int p = 0; p <= 40; p += 5) begin
            pos <= p;
            repeat (30) @(posedge clk);              // move, settle, capture, drain
            station <= 1;
            @(posedge clk);
            if (hold) held.push_back(p);
            while (hold) @(posedge clk);
            station <= 0;
            @(posedge clk);
        end
        scanning <= 0;
        repeat (20) @(posedge clk);
        while (busy || sccb.regs[8'h13] != 8'hE7 || !camera_ready) @(posedge clk);
    endtask

    // Photo k in memory must be one good frame, pixel for pixel.
    task check_photo(input int k);
        logic [63:0] w;
        logic [15:0] p0;
        int frame, bad;
        if (!mem.exists(BASE + k * FRAME_WORDS)) begin
            fails++;
            $display("  photo %0d missing", k);
            return;
        end
        p0 = mem[BASE + k * FRAME_WORDS][15:0];
        frame = p0[15:11];                          // pix565: r = x[8:4] ^ k at x = 0
        if (frame % 5 == 3) begin fails++; $display("  photo %0d is a bad frame", k); end
        bad = 0;
        for (int i = 0; i < 320 * 240; i++) begin
            w = mem.exists(BASE + k * FRAME_WORDS + i / 4) ? mem[BASE + k * FRAME_WORDS + i / 4] : 'x;
            if (w[16 * (i % 4) +: 16] !== cam.pix565(frame, i % 320, i / 320)) bad++;
        end
        // The model's frame numbers wrap at 32 in r; g carries k[5:0] too.
        if (bad != 0) begin
            fails++;
            $display("  photo %0d: %0d pixels differ from frame %0d", k, bad, frame);
        end
    endtask

    initial begin
        repeat (10) @(posedge clk);
        rst <= 0;
        wait (camera_ready);
        check(sccb.regs[8'h13] == 8'hE7, "auto exposure on after init");
        fork
            run_scan(1);
            begin
                wait (frozen);
                for (int t = 0; t < 20000 && sccb.regs[8'h13] != 8'hE0; t++) @(posedge clk);
                check(sccb.regs[8'h13] == 8'hE0, "exposure frozen for the scan");
            end
        join
        check(held.size() == 4 && held[0] == 0 && held[1] == 15 && held[2] == 25 && held[3] == 40,
              "held at stations 0, 15, 25, 40");
        check(taken == 4, "four photos");
        for (int k = 0; k < PHOTOS; k++) begin
            shot = k;
            #1;
            check(shot_ok, "photo marked taken");
            check(shot_pos == (k == 0 ? 0 : k == 1 ? 15 : k == 2 ? 25 : 40), "photo position");
            check_photo(k);
        end
        check(sccb.regs[8'h13] == 8'hE7, "auto exposure back on after the scan");
        retaken = retries;
        check(retaken >= 1, "a bad frame was retaken");
        // Photos off: never held, nothing written, table cleared.
        writes = 0;
        run_scan(0);
        check(held.size() == 0, "no hold with photos off");
        check(writes == 0, "no writes with photos off");
        check(taken == 0, "no photos with photos off");
        check(sccb.errors == 0, "no SCCB protocol errors");
        if (fails == 0) $display("PASS photo: 4 photos at the right stations, bit-exact, %0d bad frames retaken", retaken);
        else $display("FAIL photo: %0d checks failed", fails);
        $finish;
    end
endmodule
