// Board-level testbench for the LD14P USB bridge (rtl/top_usb.v).
//
// LD14P -> PC: sends the bytes of vectors/top_m1.txt's prefix of stream.hex as
// 8N1 frames into LIDAR_TX (SW[15] = 1), decodes UART_RXD_OUT at the nominal
// 230400 baud and checks the bytes the PC would receive:
//   BAUD_PPM   LD14P bit period scaled by this (-25000 = 2.5 % fast)
//   GLITCH_NS  > 0: two inverted pulses of that width in every bit, as in
//              tb_uart_parser (edge bounce + one at a random place)
//   GAP_BITS   idle bit times after every 47 bytes (the LD14P packet length;
//              the real sensor leaves about 32 % of the line idle)
//   OVF        0: every byte arrives in order, LED[7] (overflow) stays off
//              1: the run is meant to overflow the FIFO: LED[7] must turn on,
//                 some bytes are lost, and the rest arrive in order
// The milestone 1 display inside must still work: same 0 deg readings and good
// packet count as vectors/top_m1.txt, LED[4] (packets alive) on at the end.
//
// PC -> LD14P Rx, while the stream runs and afterwards:
//   SW[14] = 0, SW[15] = 1   PC sends a command: LIDAR_RX stays low
//   SW[14] = 1, SW[15] = 1   PC sends a command: LIDAR_RX carries it, byte exact
//   SW[14] = 1, SW[15] = 0   PC sends a command: LIDAR_RX stays low
// LED[14] must show the open path, LED[6] PC activity, LED[5] traffic to the PC.
`timescale 1ns / 1ps
module tb_top_usb;
    parameter integer BAUD_PPM  = 0;
    parameter integer GLITCH_NS = 0;
    parameter integer GAP_BITS  = 0;
    parameter integer OVF       = 0;
    localparam MAXB = 1 << 18, MAXF = 4096;
    localparam real BIT_NS = 4340.278;                         // 1 / 230400 s
    localparam real L_BIT  = BIT_NS * (1.0 + BAUD_PPM / 1.0e6);

    reg clk = 0;
    always #5 clk = ~clk;
    reg resetn = 1'b0;
    reg lidar_line = 1'b1, pc_line = 1'b1;
    reg [15:0] sw = 16'h8000;

    wire [15:0] LED;
    wire [7:0]  AN;
    wire        CA, CB, CC, CD, CE, CF, CG, DP;
    wire        to_pc, to_lidar;
    top_usb dut (
        .CLK100MHZ(clk), .CPU_RESETN(resetn), .SW(sw),
        .UART_TXD_IN(pc_line), .UART_RXD_OUT(to_pc),
        .LIDAR_TX(lidar_line), .LIDAR_RX(to_lidar),
        .LED(LED), .AN(AN),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG), .DP(DP)
    );

    reg [7:0]  stream [0:MAXB-1];
    reg [15:0] front [0:MAXF-1];
    integer n_bytes, n_front, n_good, n_crc, n_rng, fd, r, i, v;
    integer errors = 0;

    task fail(input [8*96-1:0] msg);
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

    // ---------------- LD14P side: sender with optional glitches ----------------
    integer seed = 12345;
    real    t_spike;
    task lidar_bit(input b);
        begin
            lidar_line = b;
            if (GLITCH_NS > 0) begin
                t_spike = 60 + GLITCH_NS + 600 +
                          ($unsigned($random(seed)) % 1000) / 1000.0 *
                          (L_BIT - 2 * GLITCH_NS - 760);
                #60;                          lidar_line = ~b;
                #(GLITCH_NS);                 lidar_line = b;
                #(t_spike - 60 - GLITCH_NS);  lidar_line = ~b;
                #(GLITCH_NS);                 lidar_line = b;
                #(L_BIT - t_spike - GLITCH_NS);
            end else
                #(L_BIT);
        end
    endtask

    task lidar_byte(input [7:0] b);
        integer j;
        begin
            lidar_bit(1'b0);
            for (j = 0; j < 8; j = j + 1) lidar_bit(b[j]);
            lidar_bit(1'b1);
        end
    endtask

    // ---------------- PC side: clean sender at nominal baud ----------------
    task pc_byte(input [7:0] b);
        integer j;
        begin
            pc_line = 1'b0; #(BIT_NS);
            for (j = 0; j < 8; j = j + 1) begin
                pc_line = b[j]; #(BIT_NS);
            end
            pc_line = 1'b1; #(BIT_NS);
        end
    endtask

    // LD14P set-speed command for 6 Hz, as `ld14p_capture.py --speed 6` sends it
    // (command(0xA2, 2160))
    reg [7:0] cmd [0:7];
    initial begin
        cmd[0] = 8'h54; cmd[1] = 8'hA2; cmd[2] = 8'h04; cmd[3] = 8'h70;
        cmd[4] = 8'h08; cmd[5] = 8'h00; cmd[6] = 8'h00; cmd[7] = 8'hA1;
    end
    task pc_cmd;
        integer j;
        for (j = 0; j < 8; j = j + 1) pc_byte(cmd[j]);
    endtask

    // ---------------- receivers: ideal UART decoders ----------------
    // to_pc: every byte, checked against the stream (exactly, or as an ordered
    // subsequence in the OVF run)
    integer n_pc = 0, n_skip = 0, sp = 0, pc_ferr = 0;
    reg [7:0] pc_b;
    integer   k1;
    initial begin
        @(posedge resetn);
        forever begin
            @(negedge to_pc);
            #(BIT_NS / 2);
            if (to_pc !== 1'b0) fail("to_pc: start bit not low at mid-bit");
            for (k1 = 0; k1 < 8; k1 = k1 + 1) begin
                #(BIT_NS);
                pc_b[k1] = to_pc;
            end
            #(BIT_NS);
            if (to_pc !== 1'b1) pc_ferr = pc_ferr + 1;
            if (OVF == 0) begin
                if (n_pc >= n_bytes)
                    fail("to_pc: more bytes than were sent");
                else if (pc_b !== stream[n_pc]) begin
                    if (errors < 10)
                        $display("FAIL: to_pc byte %0d = %h, expected %h", n_pc, pc_b,
                                 stream[n_pc]);
                    errors = errors + 1;
                end
            end else begin
                while (sp < n_bytes && stream[sp] !== pc_b) begin
                    sp = sp + 1;
                    n_skip = n_skip + 1;
                end
                if (sp >= n_bytes) fail("to_pc: byte out of order (not a subsequence)");
                sp = sp + 1;
            end
            n_pc = n_pc + 1;
        end
    end

    // to_lidar: decoded while the path is open; must stay low otherwise
    integer   n_lid = 0;
    reg [7:0] lid_b;
    integer   k2;
    reg       expect_open = 1'b0, check_low = 1'b0;
    initial begin
        @(posedge resetn);
        forever begin
            @(negedge to_lidar);
            if (expect_open) begin
                #(BIT_NS / 2);
                for (k2 = 0; k2 < 8; k2 = k2 + 1) begin
                    #(BIT_NS);
                    lid_b[k2] = to_lidar;
                end
                #(BIT_NS);
                if (to_lidar !== 1'b1) fail("to_lidar: stop bit low");
                if (lid_b !== cmd[n_lid % 8]) begin
                    if (errors < 10)
                        $display("FAIL: to_lidar byte %0d = %h, expected %h", n_lid, lid_b,
                                 cmd[n_lid % 8]);
                    errors = errors + 1;
                end
                n_lid = n_lid + 1;
            end
        end
    end
    always @(posedge clk)
        if (check_low && to_lidar !== 1'b0) begin
            if (errors < 10) $display("FAIL: at %0t LIDAR_RX high while the path is closed", $time);
            errors = errors + 1;
        end

    // ---------------- monitors on the milestone 1 part and the LEDs ----------------
    integer got = 0, ok_n = 0;
    reg     cap_prev = 1'b0, led5_seen = 1'b0, led6_seen = 1'b0;
    always @(posedge clk) if (resetn) begin
        if (dut.u_m1.pkt_ok) ok_n = ok_n + 1;
        if (dut.u_m1.captured && !cap_prev) begin
            if (got < n_front && dut.u_m1.front_dist !== front[got]) begin
                if (errors < 10)
                    $display("FAIL: reading %0d = %0d mm, expected %0d", got,
                             dut.u_m1.front_dist, front[got]);
                errors = errors + 1;
            end
            got = got + 1;
        end
        cap_prev = dut.u_m1.captured;
        if (LED[5]) led5_seen = 1'b1;
        if (LED[6]) led6_seen = 1'b1;
        if (OVF == 0 && LED[7] !== 1'b0) begin
            if (errors < 10) $display("FAIL: at %0t LED[7] overflow on", $time);
            errors = errors + 1;
        end
    end

    // ---------------- stimulus ----------------
    integer n_lid_before;
    initial begin
        $readmemh("vectors/stream.hex", stream);
        fd = $fopen("vectors/top_m1.txt", "r");
        need(fd != 0);
        r = $fscanf(fd, "%d %d %d %d %d", n_bytes, n_front, n_good, n_crc, n_rng);
        need(r == 5 && n_bytes > 0 && n_front > 0);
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
        $display("tb_top_usb BAUD_PPM=%0d GLITCH_NS=%0d GAP_BITS=%0d OVF=%0d: %0d bytes",
                 BAUD_PPM, GLITCH_NS, GAP_BITS, OVF, n_bytes);

        #200 resetn = 1'b1;
        #2000;
        if (to_pc !== 1'b1)    fail("UART_RXD_OUT not idle high after reset");
        if (to_lidar !== 1'b0) fail("LIDAR_RX not low after reset");
        check_low = 1'b1;

        fork
            // LD14P stream
            begin
                for (i = 0; i < n_bytes; i = i + 1) begin
                    lidar_byte(stream[i]);
                    if (GAP_BITS > 0 && i % 47 == 46) #(GAP_BITS * L_BIT);
                end
            end
            // PC commands during the stream
            begin
                #(200 * BIT_NS);
                pc_cmd;                                  // path closed: LIDAR_RX stays low
                #(20 * BIT_NS);
                check_low = 1'b0;
                sw[14] = 1'b1;
                #100;
                if (LED[14] !== 1'b1) fail("LED[14] off with SW[15] and SW[14] on");
                if (to_lidar !== 1'b1) fail("LIDAR_RX not idle high once the path is open");
                expect_open = 1'b1;
                pc_cmd;                                  // path open: carried byte exact
                #(4 * BIT_NS);
                if (n_lid != 8) begin
                    if (errors < 10) $display("FAIL: LIDAR_RX carried %0d bytes, expected 8", n_lid);
                    errors = errors + 1;
                end
                expect_open = 1'b0;
                sw[14] = 1'b0;
                #100;
                if (LED[14] !== 1'b0) fail("LED[14] on with SW[14] off");
                check_low = 1'b1;
            end
        join
        #(200 * BIT_NS);                                 // drain the FIFO (17 bytes)

        if (OVF == 0) begin
            if (n_pc != n_bytes) begin
                $display("FAIL: the PC received %0d bytes, sent %0d", n_pc, n_bytes);
                errors = errors + 1;
            end
        end else begin
            if (LED[7] !== 1'b1) fail("LED[7] overflow did not turn on");
            if (n_skip == 0 || n_pc + n_skip > n_bytes)
                fail("overflow run: expected some bytes lost");
        end
        if (pc_ferr != 0) fail("to_pc: stop bit low");
        if (!led5_seen) fail("LED[5] never showed traffic to the PC");
        if (!led6_seen) fail("LED[6] never showed traffic from the PC");
        if (LED[4] !== 1'b1) fail("LED[4] packets alive is off");
        if (got != n_front || ok_n != n_good) begin
            $display("FAIL: milestone 1 part: %0d readings / %0d good packets, expected %0d / %0d",
                     got, ok_n, n_front, n_good);
            errors = errors + 1;
        end

        // SW[15] = 0 (parser on the PC input): the LD14P Rx path stays closed
        sw[15] = 1'b0;
        sw[14] = 1'b1;
        #100;
        if (LED[14] !== 1'b0) fail("LED[14] on with SW[15] off");
        n_lid_before = n_lid;
        pc_cmd;
        if (n_lid != n_lid_before) fail("LIDAR_RX carried bytes with SW[15] off");

        if (errors == 0)
            $display("PASS: %0d bytes to the PC (%0d lost), 8 command bytes to the LD14P, %0d readings, %0d good packets",
                     n_pc, n_skip, got, ok_n);
        else
            $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
