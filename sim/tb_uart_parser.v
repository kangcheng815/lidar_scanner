// Bit-level testbench: serializes the first bytes of stream.hex as 8N1 UART
// frames (back to back, one stop bit) into uart_rx + ld14p_parser at 100 MHz,
// with the PC's bit period scaled by BAUD_PPM (e.g. +20000 = 2 % slow).
// GLITCH_NS > 0 adds two inverted pulses of that width to every bit (start,
// data and stop): one 60 ns after the bit's edge (edge bounce) and one at a
// random place later in the bit (fixed seed), which often lands on the
// receiver's sampling point. This mimics the 110-210 ns glitches measured on
// the real LD14P link; with the glitch filter off (FILT_CLKS = 0) these runs
// fail.
`timescale 1ns / 1ps
module tb_uart_parser;
    parameter integer BAUD_PPM = 0;
    parameter integer GLITCH_NS = 0;
    localparam MAXB = 1 << 18, MAXP = 1 << 17;   // gen_vectors.py checks these too
    // 1 / 230400 s = 4340.28 ns
    localparam real BIT_NS = 4340.278 * (1.0 + BAUD_PPM / 1.0e6);

    reg clk = 0, rst = 1, rx = 1;
    always #5 clk = ~clk;

    wire [7:0]  rx_byte;
    wire        rx_valid, rx_ferr;
    wire        pt_valid, pt_last, pkt_ok, pkt_crc_err, pkt_range_err;
    wire [15:0] pt_angle, pt_dist, speed, timestamp;
    wire [7:0]  pt_int;

    uart_rx #(.CLK_HZ(100_000_000), .BAUD(230_400)) u_rx (
        .clk(clk), .rst(rst), .rx(rx), .data(rx_byte), .valid(rx_valid), .frame_err(rx_ferr));
    ld14p_parser dut (
        .clk(clk), .rst(rst), .in_byte(rx_byte), .in_valid(rx_valid),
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
    integer n_bytes, n_exp, fd, r, i, b;
    integer got = 0, errors = 0, n_ferr = 0, n_rxb = 0;
    reg [15:0] a, d; reg [7:0] it; reg l;

    // one bit period at level v, with the glitches described above
    integer seed = 12345;
    real    t_spike;  // start of the random glitch, ns after the bit's edge
    task send_bit(input v);
        begin
            rx = v;
            if (GLITCH_NS > 0) begin
                // keep the random glitch at least 600 ns clear of the edge
                // bounce and 100 ns clear of the bit's end
                t_spike = 60 + GLITCH_NS + 600 +
                          ($unsigned($random(seed)) % 1000) / 1000.0 *
                          (BIT_NS - 2 * GLITCH_NS - 760);
                #60;                               rx = ~v;
                #(GLITCH_NS);                      rx = v;
                #(t_spike - 60 - GLITCH_NS);       rx = ~v;
                #(GLITCH_NS);                      rx = v;
                #(BIT_NS - t_spike - GLITCH_NS);
            end else
                #(BIT_NS);
        end
    endtask

    task send_byte(input [7:0] v);
        integer j;
        begin
            send_bit(1'b0);
            for (j = 0; j < 8; j = j + 1)
                send_bit(v[j]);
            send_bit(1'b1);
        end
    endtask

    task need(input integer ok, input [8*24-1:0] what);
        if (!ok) begin
            $display("FAIL: cannot read vectors/%0s (run gen_vectors.py)", what);
            $finish;
        end
    endtask

    initial begin
        $readmemh("vectors/stream.hex", stream);
        fd = $fopen("vectors/uart_prefix.txt", "r");  need(fd != 0, "uart_prefix.txt");
        r = $fscanf(fd, "%d %d", n_bytes, n_exp); $fclose(fd);
        need(r == 2 && n_bytes > 0 && n_exp > 0, "uart_prefix.txt");
        $display("tb_uart_parser BAUD_PPM=%0d GLITCH_NS=%0d: %0d bytes, %0d expected points",
                 BAUD_PPM, GLITCH_NS, n_bytes, n_exp);
        if (n_bytes > MAXB || n_exp > MAXP) begin
            $display("FAIL: vectors exceed the testbench arrays (%0d bytes, %0d points)",
                     n_bytes, n_exp);
            $finish;
        end
        fd = $fopen("vectors/expected.hex", "r");     need(fd != 0, "expected.hex");
        for (i = 0; i < n_exp; i = i + 1) begin
            r = $fscanf(fd, "%h %h %h %h\n", a, d, it, l);
            need(r == 4, "expected.hex");
            e_ang[i] = a; e_dst[i] = d; e_int[i] = it; e_lst[i] = l;
        end
        $fclose(fd);

        #100 rst = 0;
        #1000;
        for (i = 0; i < n_bytes; i = i + 1)
            send_byte(stream[i]);
        #20000;

        if (n_rxb != n_bytes) begin
            $display("FAIL: uart received %0d bytes, sent %0d", n_rxb, n_bytes);
            errors = errors + 1;
        end
        if (n_ferr != 0) begin
            $display("FAIL: %0d framing errors", n_ferr);
            errors = errors + 1;
        end
        if (got != n_exp) begin
            $display("FAIL: got %0d points, expected %0d", got, n_exp);
            errors = errors + 1;
        end
        if (errors == 0)
            $display("PASS: %0d bytes, %0d points", n_rxb, got);
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end

    always @(posedge clk) begin
        if (rx_valid) begin
            if (rx_byte !== stream[n_rxb]) begin
                if (errors < 10)
                    $display("FAIL: byte %0d got %h expected %h", n_rxb, rx_byte, stream[n_rxb]);
                errors = errors + 1;
            end
            n_rxb = n_rxb + 1;
        end
        if (rx_ferr) n_ferr = n_ferr + 1;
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
