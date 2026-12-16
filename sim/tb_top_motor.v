// top_motor at a 100 kHz "clock" so a full turn simulates quickly: buttons,
// target arithmetic, shorter-way moves, full turn, jog, coils off, reset.
// Every coil change is checked against the half-step table and the
// direction pos moved; during the full turn every shaft angle shown on the
// display is compared with round(pos * 3600 / 4096).
`timescale 1ns / 1ps
module tb_top_motor;
    localparam CLK_HZ = 100_000, SPR = 4096;
    reg clk = 0;
    always #5 clk = ~clk;

    reg        resetn = 1;
    reg [15:0] sw = 0;
    reg  [4:0] btns = 0;  // {C, U, D, L, R}
    wire       bc = btns[4], bu = btns[3], bd = btns[2], bl = btns[1], br = btns[0];
    localparam C = 4, U = 3, D = 2, L = 1, R = 0;
    wire [15:0] led;
    wire [7:0]  an;
    wire        ca, cb, cc, cd, ce, cf, cg, dp;
    wire [3:0]  jc;

    top_motor #(.CLK_HZ(CLK_HZ), .SPR(SPR)) dut (
        .CLK100MHZ(clk), .CPU_RESETN(resetn), .SW(sw),
        .BTNC(bc), .BTNU(bu), .BTND(bd), .BTNL(bl), .BTNR(br),
        .LED(led), .AN(an), .CA(ca), .CB(cb), .CC(cc), .CD(cd), .CE(ce),
        .CF(cf), .CG(cg), .DP(dp), .JC(jc)
    );

    wire [15:0] pos = dut.pos;
    integer errors = 0;
    integer fwd_steps = 0, back_steps = 0;

    // half-step table, as in the motor's data sheet order
    function [2:0] idx_of(input [3:0] c);
        case (c)
            4'b0001: idx_of = 0; 4'b0011: idx_of = 1; 4'b0010: idx_of = 2;
            4'b0110: idx_of = 3; 4'b0100: idx_of = 4; 4'b1100: idx_of = 5;
            4'b1000: idx_of = 6; 4'b1001: idx_of = 7; default: idx_of = 3'bxxx;
        endcase
    endfunction

    // coil and position checker
    reg [3:0]  last_coil = 0;
    reg [15:0] last_pos = 0;
    reg        pos_moved = 0, pos_fwd = 0;
    always @(posedge clk) begin
        if (pos !== last_pos) begin
            pos_moved <= 1;
            if (pos == (last_pos + 1) % SPR) begin pos_fwd <= 1; fwd_steps = fwd_steps + 1; end
            else if (pos == (last_pos + SPR - 1) % SPR) begin pos_fwd <= 0; back_steps = back_steps + 1; end
            else if (pos != 0) begin  // a jump to 0 is the reset
                $display("FAIL: pos jumped %0d -> %0d", last_pos, pos); errors = errors + 1;
            end
            last_pos <= pos;
        end
        if (jc !== last_coil) begin
            if (jc != 0 && last_coil != 0) begin
                if (!pos_moved) begin
                    $display("FAIL: coil changed without a step at pos %0d", pos); errors = errors + 1;
                end else if (idx_of(jc) != (pos_fwd ? idx_of(last_coil) + 3'd1 : idx_of(last_coil) - 3'd1)) begin
                    $display("FAIL: coil %b -> %b, fwd=%0d", last_coil, jc, pos_fwd); errors = errors + 1;
                end
            end
            if (jc != 0 && idx_of(jc) === 3'bxxx) begin
                $display("FAIL: bad coil pattern %b", jc); errors = errors + 1;
            end
            pos_moved <= 0;
            last_coil <= jc;
        end
    end

    // full turn: every displayed angle must be exact
    reg check_deg = 0;
    reg [15:0] pos_d1 = 0, pos_d2 = 0;  // pos_deg10 is two clocks behind pos
    always @(posedge clk) begin
        pos_d1 <= pos; pos_d2 <= pos_d1;
        if (check_deg && dut.pos_deg10 != (pos_d2 * 3600 + SPR / 2) / SPR) begin
            $display("FAIL: pos %0d shows %0d", pos_d2, dut.pos_deg10); errors = errors + 1;
        end
    end

    task press(input integer b);
        begin
            btns[b] = 1; repeat (1000) @(posedge clk);  // 10 ms of 1 ms debounce ticks
            btns[b] = 0; repeat (1000) @(posedge clk);
        end
    endtask

    task wait_idle;
        begin
            repeat (10) @(posedge clk);
            while (led[15]) @(posedge clk);
            repeat (300) @(posedge clk);  // a little more than one step time
        end
    endtask

    task expect_pos(input integer want, input [127:0] what);
        if (pos != want) begin
            $display("FAIL: %0s: pos %0d, want %0d", what, pos, want); errors = errors + 1;
        end
    endtask

    integer k, p0;
    initial begin
        resetn = 0; repeat (20) @(posedge clk); resetn = 1;
        sw = 16'b0000_0000_0001_1111;  // on, 800 Hz, 90 deg increments
        repeat (20) @(posedge clk);

        // 0 -> 90 deg: 1024 half-steps forward
        press(U);
        if (dut.tgt_deg != 90) begin $display("FAIL: target %0d, want 90", dut.tgt_deg); errors = errors + 1; end
        fwd_steps = 0; back_steps = 0;
        press(C); wait_idle;
        expect_pos(1024, "go 90");
        if (fwd_steps != 1024 || back_steps != 0) begin
            $display("FAIL: go 90 took %0d fwd %0d back", fwd_steps, back_steps); errors = errors + 1;
        end
        if (dut.u_seg.digits != 32'hF900_FF90) begin
            $display("FAIL: display %h, want f900ff90", dut.u_seg.digits); errors = errors + 1;
        end

        // 15 deg steps down to 345 (wraps), then the shorter way is backward
        sw[4:3] = 2'd2;
        for (k = 0; k < 7; k = k + 1) press(D);
        if (dut.tgt_deg != 345) begin $display("FAIL: target %0d, want 345", dut.tgt_deg); errors = errors + 1; end
        fwd_steps = 0; back_steps = 0;
        press(C); wait_idle;
        expect_pos(3925, "go 345");   // round(345 * 4096 / 360) = 3925
        if (back_steps != 1195 || fwd_steps != 0) begin
            $display("FAIL: go 345 took %0d fwd %0d back", fwd_steps, back_steps); errors = errors + 1;
        end

        // go to where we already are: nothing moves
        fwd_steps = 0; back_steps = 0;
        press(C); wait_idle;
        if (fwd_steps + back_steps != 0) begin $display("FAIL: go to same angle moved"); errors = errors + 1; end

        // one full turn forward, checking every displayed angle
        sw[13] = 1; check_deg = 1;
        fwd_steps = 0; back_steps = 0;
        press(C); wait_idle;
        check_deg = 0; sw[13] = 0;
        expect_pos(3925, "full turn");
        if (fwd_steps != SPR) begin $display("FAIL: full turn took %0d steps", fwd_steps); errors = errors + 1; end

        // jog forward while held, then backward
        p0 = pos;
        btns[R] = 1; repeat (30000) @(posedge clk); btns[R] = 0; wait_idle;
        if (pos == p0) begin $display("FAIL: jog forward did not move"); errors = errors + 1; end
        p0 = back_steps;
        btns[L] = 1; repeat (30000) @(posedge clk); btns[L] = 0; wait_idle;
        if (back_steps == p0) begin $display("FAIL: jog backward did not move"); errors = errors + 1; end

        // coils off: outputs low, go does nothing
        sw[0] = 0; repeat (10) @(posedge clk);
        if (jc != 0) begin $display("FAIL: coils %b with SW0 off", jc); errors = errors + 1; end
        p0 = pos;
        press(C); wait_idle;
        expect_pos(p0, "go while off");

        // reset: position becomes 0
        resetn = 0; repeat (20) @(posedge clk); resetn = 1; repeat (20) @(posedge clk);
        expect_pos(0, "reset");
        if (dut.tgt_deg != 0) begin $display("FAIL: target not cleared by reset"); errors = errors + 1; end

        if (errors == 0) $display("PASS: moves, wrap, full turn (%0d angles), jog, off, reset", SPR);
        else $display("FAIL: %0d errors", errors);
        $finish;
    end
endmodule
