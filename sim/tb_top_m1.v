// Board-level testbench for milestone 1 (rtl/top_m1.v).
//
// Sends the first bytes of vectors/stream.hex as back-to-back 8N1 frames at
// 230400 baud into the selected input (SRC = 0: UART_TXD_IN with SW[15] = 0,
// the PC path; SRC = 1: LIDAR_TX (PMOD JA pin 1) with SW[15] = 1, the LD14P path; the other input
// is held low so a wrong input select breaks the run), then one frame with a
// low stop bit. Checks against vectors/top_m1.txt (written by gen_vectors.py):
//   - every 0 deg reading, in order: front_dist each time a revolution's
//     reading is taken (rising edge of dut.captured); front_dist must not
//     change at any other time
//   - error LEDs every clock: LED[1] / LED[2] / LED[3] turn on exactly when the
//     first CRC error / framing error / range error has been reported inside
//     the design, and the CRC and range counts match the model
//   - heartbeat LED[0] every clock: (good packets so far / 32) mod 2, and the
//     good-packet count matches the model
//   - the 7-segment display afterwards, decoded from AN / CA..CG / DP over one
//     full scan: digits 4..0 = last reading in mm, digits 7..5 = error count,
//     decimal point only after digit 5
//   - LED[4] (packets alive) on, LED[15] = SW[15]
`timescale 1ns / 1ps
module tb_top_m1;
    parameter SRC = 0;
    localparam MAXB = 1 << 18, MAXF = 4096;
    localparam real BIT_NS = 4340.278;        // 1 / 230400 s

    reg clk = 0;
    always #5 clk = ~clk;
    reg resetn = 1'b0;
    reg line = 1'b1;

    wire [15:0] LED;
    wire [7:0]  AN;
    wire        CA, CB, CC, CD, CE, CF, CG, DP;
    top_m1 dut (
        .CLK100MHZ(clk), .CPU_RESETN(resetn), .SW({SRC[0], 15'd0}),
        .UART_TXD_IN(SRC ? 1'b0 : line), .LIDAR_TX(SRC ? line : 1'b0),
        .LED(LED), .AN(AN),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG), .DP(DP)
    );

    reg [7:0]  stream [0:MAXB-1];
    reg [15:0] front [0:MAXF-1];
    integer n_bytes, n_front, n_good, n_crc, n_rng, n_err, fd, r, i, k, v;
    integer got = 0, errors = 0;

    task fail(input [8*80-1:0] msg);
        begin
            if (errors < 10) $display("FAIL: %0s", msg);
            errors = errors + 1;
        end
    endtask

    task need(input integer ok);
        if (!ok) begin
            $display("FAIL: cannot read vectors/top_m1.txt (run gen_vectors.py)");
            $finish;
        end
    endtask

    task send_frame(input [7:0] b, input stop);
        integer j;
        begin
            line = 1'b0; #(BIT_NS);
            for (j = 0; j < 8; j = j + 1) begin
                line = b[j]; #(BIT_NS);
            end
            line = stop; #(BIT_NS);
            line = 1'b1;
        end
    endtask

    // 7-segment pattern {g,f,e,d,c,b,a}, active low -> digit, 15 = blank, -1 = unknown
    function integer seg_digit(input [6:0] s);
        case (s)
        7'b1000000: seg_digit = 0;  7'b1111001: seg_digit = 1;
        7'b0100100: seg_digit = 2;  7'b0110000: seg_digit = 3;
        7'b0011001: seg_digit = 4;  7'b0010010: seg_digit = 5;
        7'b0000010: seg_digit = 6;  7'b1111000: seg_digit = 7;
        7'b0000000: seg_digit = 8;  7'b0010000: seg_digit = 9;
        7'b1111111: seg_digit = 15;
        default:    seg_digit = -1;
        endcase
    endfunction

    // per-clock checks, from 1 us after reset is released
    reg        checking = 1'b0;
    reg        cap_prev = 1'b0, led0_prev = 1'b0;
    reg [15:0] front_prev = 16'd0;
    reg        crc_f = 1'b0, fer_f = 1'b0, rng_f = 1'b0;
    integer    crc_n = 0, rng_n = 0, ok_n = 0, toggles = 0;
    always @(posedge clk) if (checking) begin
        // LEDs show the error flags gathered up to the previous clock
        if (LED[1] !== crc_f || LED[2] !== fer_f || LED[3] !== rng_f) begin
            if (errors < 10)
                $display("FAIL: at %0t LED[3:1] = %b, expected %b%b%b", $time, LED[3:1],
                         rng_f, fer_f, crc_f);
            errors = errors + 1;
        end
        if (LED[0] !== (ok_n / 32) % 2) begin
            if (errors < 10)
                $display("FAIL: at %0t LED[0] = %b after %0d good packets", $time, LED[0], ok_n);
            errors = errors + 1;
        end
        if (dut.pkt_crc_err)   begin crc_f = 1'b1; crc_n = crc_n + 1; end
        if (dut.pkt_range_err) begin rng_f = 1'b1; rng_n = rng_n + 1; end
        if (dut.rx_ferr)       fer_f = 1'b1;
        if (dut.pkt_ok)        ok_n = ok_n + 1;
        if (LED[0] !== led0_prev) toggles = toggles + 1;
        led0_prev = LED[0];

        if (dut.captured && !cap_prev) begin
            if (got >= n_front) begin
                if (errors < 10) $display("FAIL: extra reading %0d = %0d mm", got, dut.front_dist);
                errors = errors + 1;
            end else if (dut.front_dist !== front[got]) begin
                if (errors < 10)
                    $display("FAIL: reading %0d = %0d mm, expected %0d", got, dut.front_dist,
                             front[got]);
                errors = errors + 1;
            end
            got = got + 1;
        end else if (dut.front_dist !== front_prev) begin
            if (errors < 10)
                $display("FAIL: at %0t the reading changed to %0d mm without a capture",
                         $time, dut.front_dist);
            errors = errors + 1;
        end
        cap_prev   = dut.captured;
        front_prev = dut.front_dist;
    end

    integer seen [0:7];          // decoded digit per position, -2 = not seen
    integer dp_seen [0:7];
    integer pos, nlow, want, last_front;

    initial begin
        $readmemh("vectors/stream.hex", stream);
        fd = $fopen("vectors/top_m1.txt", "r");
        need(fd != 0);
        r = $fscanf(fd, "%d %d %d %d %d", n_bytes, n_front, n_good, n_crc, n_rng);
        need(r == 5 && n_bytes > 0 && n_front > 0);
        $display("tb_top_m1 SRC=%0d: %0d bytes, %0d readings, %0d good packets expected",
                 SRC, n_bytes, n_front, n_good);
        if (n_bytes > MAXB || n_front > MAXF) begin
            $display("FAIL: vectors exceed the testbench arrays");
            $finish;
        end
        for (i = 0; i < n_front; i = i + 1) begin
            r = $fscanf(fd, "%d", v);
            need(r == 1);
            front[i] = v;
        end
        $fclose(fd);
        n_err = (n_crc + n_rng > 999) ? 999 : n_crc + n_rng;

        #200 resetn = 1'b1;
        #1000 checking = 1'b1;
        #1000;
        for (i = 0; i < n_bytes; i = i + 1)
            send_frame(stream[i], 1'b1);
        #20000;
        if (fer_f)
            fail("framing error before the bad frame");
        send_frame(8'hFF, 1'b0);        // low stop bit: framing error, no byte
        #(4 * BIT_NS);
        if (!fer_f)
            fail("the bad stop bit was not reported (dut.rx_ferr)");

        if (got != n_front) begin
            $display("FAIL: %0d readings, expected %0d", got, n_front);
            errors = errors + 1;
        end
        if (crc_n != n_crc || rng_n != n_rng) begin
            $display("FAIL: %0d CRC / %0d range errors, expected %0d / %0d",
                     crc_n, rng_n, n_crc, n_rng);
            errors = errors + 1;
        end
        if (ok_n != n_good || toggles != n_good / 32) begin
            $display("FAIL: %0d good packets, heartbeat LED[0] toggled %0d times; expected %0d, %0d",
                     ok_n, toggles, n_good, n_good / 32);
            errors = errors + 1;
        end

        // one full display scan (8 digits x 2^17 clocks), sampled twice per digit
        for (k = 0; k < 8; k = k + 1) begin
            seen[k] = -2;
            dp_seen[k] = 0;
        end
        for (k = 0; k < 20; k = k + 1) begin
            repeat (65536) @(posedge clk);
            #1;
            nlow = 0;
            for (i = 0; i < 8; i = i + 1)
                if (!AN[i]) begin
                    nlow = nlow + 1;
                    pos = i;
                end
            if (nlow != 1) begin
                $display("FAIL: %0d anodes on at once (AN = %b)", nlow, AN);
                errors = errors + 1;
            end else begin
                seen[pos] = seg_digit({CG, CF, CE, CD, CC, CB, CA});
                dp_seen[pos] = !DP;
            end
        end
        last_front = front[n_front - 1];
        for (i = 0; i < 8; i = i + 1) begin
            if (i < 5) want = (last_front / (10 ** i)) % 10;
            else       want = (n_err / (10 ** (i - 5))) % 10;
            if (seen[i] !== want) begin
                $display("FAIL: digit %0d shows %0d, expected %0d", i, seen[i], want);
                errors = errors + 1;
            end
            if (dp_seen[i] != (i == 5)) begin
                $display("FAIL: decimal point of digit %0d is %0d", i, dp_seen[i]);
                errors = errors + 1;
            end
        end
        if (LED[4] !== 1'b1 || LED[15] !== SRC[0]) begin
            $display("FAIL: LED[4] alive = %b, LED[15] = %b", LED[4], LED[15]);
            errors = errors + 1;
        end

        if (errors == 0)
            $display("PASS: %0d readings (last %0d mm), display %0d%0d%0d.%0d%0d%0d%0d%0d, %0d CRC / %0d range errors, %0d heartbeat toggles",
                     got, last_front, seen[7], seen[6], seen[5], seen[4], seen[3], seen[2],
                     seen[1], seen[0], crc_n, rng_n, toggles);
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
