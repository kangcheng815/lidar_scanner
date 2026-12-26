`timescale 1ns/1ps
// Exercise the production schedule and stepper with accelerated packet events.
// The serial replay and renderer are covered independently by tb_live.
module tb_travel;
`ifdef FINE_SCAN
    localparam integer PLANES=801;
    localparam TABLE="live_fine.mem";
`else
    localparam integer PLANES=401;
    localparam TABLE="live.mem";
`endif
    bit clk, start;
    bit rst=1;
    always #5 clk=!clk;
    wire go, zero, moving, active, rollback, prepare, failed;
    wire [15:0] plane, target, pos, retries;
    wire [21:0] checkpoint;
    logic [21:0] count=0;
    logic [15:0] prev_pos=0;
    int steps=0, accepted=0;
    wire bad = active && plane==155 && retries==0;
    scan_ctrl #(.CLK_HZ(1000), .PLANES(PLANES), .SETTLE(1), .GUARD(1),
                .TABLE_FILE(TABLE)) ctrl (
        .clk, .rst, .start, .restart(1'b0), .pos, .moving, .packet_end(1'b1), .bad,
        .complete(active), .drained(1'b1), .fatal(1'b0), .count,
        .go, .zero, .target, .plane, .active, .rollback, .prepare,
        .failed, .checkpoint, .retries, .sa(), .ca());
    bit manual=0, issue=0;
    logic [15:0] destination;
    stepper_ctrl #(.CLK_HZ(1000), .SPR(4096), .MAX_POS(2275), .FORWARD_ONLY(1)) motor (
        .clk, .rst, .en(1'b1), .speed(2'd2), .zero, .go(go || issue),
        .target(manual ? destination : target), .jog_fwd(1'b0), .jog_rev(1'b0),
        .rev(1'b0), .rewind(1'b0), .away(), .coil(), .moving, .pos);
    always @(posedge clk) if (!rst) begin
        if (failed || pos>2275) $fatal(1,"travel limit or controller fault");
        if (pos!=prev_pos) begin
            if (pos!=prev_pos+1)
                $fatal(1,"unexpected step at plane %d: %d -> %d",plane,prev_pos,pos);
            steps++;
        end
        prev_pos <= pos;
        if (active) begin
            if (moving || pos!==target || plane!=accepted) $fatal(1,"capture at wrong position");
            if (pos != (plane == PLANES-1 ? 2275 : (plane*4096*200+180*(PLANES-1))/(360*(PLANES-1)))) $fatal(1,"wrong target");
            if (!bad) accepted++;
            count <= count+1;
        end
        if (rollback) count <= checkpoint;
    end
    task automatic command(input logic [15:0] value);
        @(negedge clk);
        destination=value;
        issue=1;
        @(negedge clk);
        issue=0;
        while (moving) @(negedge clk);
    endtask
    initial begin
        repeat(4) @(negedge clk);
        rst=0;
        start=1;
        @(negedge clk);
        start=0;
        wait(prepare);
        if (pos!=2275 || steps!=2275 || retries!=1 || accepted!=PLANES || count!=PLANES)
            $fatal(1,"incorrect travel, retry or final position");
        manual=1;
        command(2276);
        command(0);
        command(2274);
        repeat(10) @(negedge clk);
        if (moving || pos!=2275 || steps!=2275) $fatal(1,"unsafe command accepted");
        $display("PASS travel: %0d captures, 2275 forward steps, retry, reverse and overflow rejected",PLANES);
        $finish;
    end
    initial #1000000 $fatal(1,"travel timeout");
endmodule
