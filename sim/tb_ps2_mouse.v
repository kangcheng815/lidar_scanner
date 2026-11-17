// ps2_mouse against a behavioural PS/2 mouse: start-up handshake, movement
// packets with both signs and buttons, a stray byte, and a truncated packet.
// Timeouts are shortened so the whole run is about 60 ms of simulated time.
`timescale 1ns / 1ps
module tb_ps2_mouse;
    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    wire ps2_clk, ps2_data;
    pullup (ps2_clk);
    pullup (ps2_data);
    reg dev_clk_low = 0, dev_data_low = 0;
    assign ps2_clk  = dev_clk_low  ? 1'b0 : 1'bz;
    assign ps2_data = dev_data_low ? 1'b0 : 1'bz;

    wire signed [8:0] dx, dy;
    wire btn_l, btn_r, valid, ready;
    ps2_mouse #(
        .T_POWERUP(2_000), .T_RESPONSE(3_000_000), .T_WATCHDOG(400_000)
    ) dut (
        .clk(clk), .rst(rst), .ps2_clk(ps2_clk), .ps2_data(ps2_data),
        .dx(dx), .dy(dy), .btn_l(btn_l), .btn_r(btn_r), .valid(valid), .ready(ready)
    );

    integer errors = 0;
    task check(input cond, input [8*40-1:0] what);
        if (!cond) begin
            errors = errors + 1;
            $display("CHECK FAILED: %0s  (t=%0t)", what, $time);
        end
    endtask

    // ---- device model: 12.5 kHz clock ----
    task dev_clock;  // one clock pulse
        begin
            #20_000 dev_clk_low = 1;
            #40_000 dev_clk_low = 0;
            #20_000;
        end
    endtask

    task dev_send(input [7:0] b);
        reg [10:0] frame;
        integer i;
        begin
            frame = {1'b1, ~^b, b, 1'b0};  // stop, odd parity, data, start
            for (i = 0; i < 11; i = i + 1) begin
                dev_data_low = ~frame[i];
                dev_clock;
            end
            dev_data_low = 0;
        end
    endtask

    // wait for the host's request-to-send, clock the byte in, acknowledge
    task dev_receive(output [7:0] b);
        reg [9:0] got;
        integer i;
        begin
            wait (ps2_clk === 1'b0);              // host inhibits
            wait (ps2_clk === 1'b1);              // host releases, data held low
            check(ps2_data === 1'b0, "host start bit");
            for (i = 0; i < 10; i = i + 1) begin
                #20_000 dev_clk_low = 1;
                #40_000 dev_clk_low = 0;          // rising edge: sample
                #1 got[i] = ps2_data;
                #19_999;
            end
            check(^got[8:0] == 1'b1, "host odd parity");
            check(got[9] == 1'b1, "host stop bit");
            b = got[7:0];
            dev_data_low = 1;                     // acknowledge
            dev_clock;
            dev_data_low = 0;
        end
    endtask

    task packet(input l, input r, input integer mx, input integer my);
        reg [8:0] x, y;
        begin
            x = mx; y = my;
            dev_send({2'b00, y[8], x[8], 1'b1, 1'b0, r, l});
            dev_send(x[7:0]);
            dev_send(y[7:0]);
        end
    endtask

    integer n_valid = 0;
    always @(posedge clk) if (valid) n_valid = n_valid + 1;

    reg [7:0] cmd;
    initial begin
        repeat (10) @(posedge clk);
        rst <= 0;

        dev_receive(cmd);
        check(cmd == 8'hFF, "first command is reset");
        dev_send(8'hFA);
        #1_000_000;
        dev_send(8'hAA);
        dev_send(8'h00);
        dev_receive(cmd);
        check(cmd == 8'hF4, "second command is enable reporting");
        check(!ready, "not ready before the ack");
        dev_send(8'hFA);
        #100_000;
        check(ready, "ready after the ack");

        packet(1, 0, 5, -3);
        #100_000;
        check(n_valid == 1 && dx == 5 && dy == -3 && btn_l && !btn_r, "packet +5,-3 left");
        packet(0, 1, -200, 255);
        #100_000;
        check(n_valid == 2 && dx == -200 && dy == 255 && !btn_l && btn_r, "packet -200,+255 right");

        dev_send(8'h00);              // stray byte without bit 3: must be skipped
        packet(0, 0, 17, 1);
        #100_000;
        check(n_valid == 3 && dx == 17 && dy == 1, "resync after a stray byte");

        dev_send(8'h08);              // packet cut off after two bytes
        dev_send(8'h40);
        #6_000_000;                   // longer than the watchdog
        packet(1, 1, -1, -256);
        #100_000;
        check(n_valid == 4 && dx == -1 && dy == -256 && btn_l && btn_r, "resync after a cut packet");

        dev_send(8'hAA);              // mouse re-plugged: announces itself, then waits
        dev_send(8'h00);
        dev_receive(cmd);
        check(cmd == 8'hF4 && !ready, "re-plug: reporting enabled again");
        dev_send(8'hFA);
        packet(0, 0, 9, 9);
        #100_000;
        check(ready && n_valid == 5 && dx == 9, "packets resume after a re-plug");

        if (errors == 0) $display("PASS: %0d packets decoded", n_valid);
        else             $display("FAIL: %0d check(s) failed", errors);
        $finish;
    end

    initial begin
        #200_000_000;
        $display("FAIL: timeout");
        $finish;
    end
endmodule
