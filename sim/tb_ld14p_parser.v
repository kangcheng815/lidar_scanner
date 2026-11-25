// Byte-level testbench: feeds sim/vectors/stream.hex straight into the parser
// and compares every output point with sim/vectors/expected.hex.
// GAP = idle clocks between input bytes (parser needs >= 6).
`timescale 1ns / 1ps
module tb_ld14p_parser;
    parameter GAP = 40;
    localparam MAXB = 1 << 18, MAXP = 1 << 17;   // gen_vectors.py checks these too

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg  [7:0]  in_byte = 0;
    reg         in_valid = 0;
    wire        pt_valid, pt_last, pkt_ok, pkt_crc_err, pkt_range_err;
    wire [15:0] pt_angle, pt_dist, speed, timestamp;
    wire [7:0]  pt_int;

    ld14p_parser dut (
        .clk(clk), .rst(rst), .in_byte(in_byte), .in_valid(in_valid),
        .pt_valid(pt_valid), .pt_angle(pt_angle), .pt_dist(pt_dist),
        .pt_intensity(pt_int), .pt_last(pt_last),
        .pkt_ok(pkt_ok), .pkt_crc_err(pkt_crc_err), .pkt_range_err(pkt_range_err),
        .speed(speed), .timestamp(timestamp)
    );

    reg [7:0]  stream [0:MAXB-1];
    reg [15:0] e_ang [0:MAXP-1];
    reg [15:0] e_dst [0:MAXP-1];
    reg [7:0]  e_int [0:MAXP-1];
    reg        e_lst [0:MAXP-1];
    integer n_bytes, n_exp, exp_good, exp_crc, exp_rng;
    integer fd, r, i, k;
    integer got = 0, errors = 0, n_ok = 0, n_crc = 0, n_rng = 0;
    reg [15:0] a, d; reg [7:0] it; reg l;

    task need(input integer ok, input [8*24-1:0] what);
        if (!ok) begin
            $display("FAIL: cannot read vectors/%0s (run gen_vectors.py)", what);
            $finish;
        end
    endtask

    initial begin
        $readmemh("vectors/stream.hex", stream);
        fd = $fopen("vectors/stream_len.txt", "r");   need(fd != 0, "stream_len.txt");
        r = $fscanf(fd, "%d", n_bytes); $fclose(fd);  need(r == 1 && n_bytes > 0, "stream_len.txt");
        fd = $fopen("vectors/summary.txt", "r");      need(fd != 0, "summary.txt");
        r = $fscanf(fd, "%d %d %d", exp_good, exp_crc, exp_rng); $fclose(fd);
        need(r == 3, "summary.txt");
        fd = $fopen("vectors/expected.hex", "r");     need(fd != 0, "expected.hex");
        n_exp = 0;
        while (!$feof(fd)) begin
            r = $fscanf(fd, "%h %h %h %h\n", a, d, it, l);
            if (r == 4) begin
                e_ang[n_exp] = a; e_dst[n_exp] = d; e_int[n_exp] = it; e_lst[n_exp] = l;
                n_exp = n_exp + 1;
            end
        end
        $fclose(fd);
        $display("tb_ld14p_parser GAP=%0d: %0d bytes, %0d expected points", GAP, n_bytes, n_exp);
        need(n_exp > 0, "expected.hex");
        if (n_bytes > MAXB || n_exp > MAXP) begin
            $display("FAIL: vectors exceed the testbench arrays (%0d bytes, %0d points)",
                     n_bytes, n_exp);
            $finish;
        end

        repeat (5) @(posedge clk);
        rst <= 0;
        repeat (5) @(posedge clk);
        for (i = 0; i < n_bytes; i = i + 1) begin
            in_byte  <= stream[i];
            in_valid <= 1'b1;
            @(posedge clk);
            in_valid <= 1'b0;
            repeat (GAP) @(posedge clk);
        end
        repeat (100) @(posedge clk);

        if (got != n_exp) begin
            $display("FAIL: got %0d points, expected %0d", got, n_exp);
            errors = errors + 1;
        end
        if (n_ok != exp_good || n_crc != exp_crc || n_rng != exp_rng) begin
            $display("FAIL: packets ok/crc/range = %0d/%0d/%0d, expected %0d/%0d/%0d",
                     n_ok, n_crc, n_rng, exp_good, exp_crc, exp_rng);
            errors = errors + 1;
        end
        if (errors == 0)
            $display("PASS: %0d points, %0d good / %0d crc / %0d range packets",
                     got, n_ok, n_crc, n_rng);
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end

    always @(posedge clk) begin
        if (pkt_ok)        n_ok  = n_ok + 1;
        if (pkt_crc_err)   n_crc = n_crc + 1;
        if (pkt_range_err) n_rng = n_rng + 1;
        if (pt_valid) begin
            if (got >= n_exp) begin
                if (errors < 10) $display("FAIL: extra point %0d", got);
                errors = errors + 1;
            end else if (pt_angle !== e_ang[got] || pt_dist !== e_dst[got] ||
                         pt_int !== e_int[got] || pt_last !== e_lst[got]) begin
                if (errors < 10)
                    $display("FAIL: point %0d got %h %h %h %b expected %h %h %h %b", got,
                             pt_angle, pt_dist, pt_int, pt_last,
                             e_ang[got], e_dst[got], e_int[got], e_lst[got]);
                errors = errors + 1;
            end
            got = got + 1;
        end
    end
endmodule
