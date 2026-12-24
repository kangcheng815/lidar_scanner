`timescale 1ns/1ps
// Manual oracles for spikes, boundaries, bypasses, history isolation and stalls.
module tb_filter;
    bit clk, rst=1, go, active, ready;
    logic [15:0] plane;
    logic [39:0] src [0:15], expected [0:15];
    integer i, j, n, m, cycles=0;
    wire empty=i>=n;
    wire [39:0] head=src[i];
    wire [39:0] sample;
    wire pop, drained, valid;
    always #5 clk=!clk;
    range_filter dut (.*);
    logic stalled=0;
    logic [39:0] held;
    always @(posedge clk) begin
        cycles <= cycles+1;
        ready <= cycles%11 == 0;
        if (stalled && (!valid || sample!==held)) $fatal(1,"unstable output");
        stalled <= valid && !ready;
        held <= sample;
        if (pop) i <= i+1;
        if (valid && ready) begin
            if (j>=m || sample!==expected[j])
                $fatal(1,"plane %d point %d got %h expected %h",plane,j,sample,expected[j]);
            j <= j+1;
        end
    end
    task automatic add(input int angle, r, strength, value);
        src[n]={angle[15:0],r[15:0],strength[7:0]};
        n++;
        if (value>=0) begin
            expected[m]={angle[15:0],value[15:0],strength[7:0]};
            m++;
        end
    endtask
    task automatic run(input int index);
        plane=index;
        go=1;
        @(negedge clk);
        go=0; active=1; i=0; j=0;
        wait(empty);
        repeat(10) @(negedge clk);
        active=0;
        wait(drained);
        @(negedge clk);
        if (j!=m) $fatal(1,"missing tail %d/%d",j,m);
        m=0; n=0;
    endtask
    initial begin
        n=0; m=0; i=16; j=0;
        repeat(5) @(negedge clk);
        rst=0;
        // Wrap at zero. Raw centre 1020 is retained for the next plane.
        add(35946,1000,150,1000);
        add(0,1020,150,1010);
        add(64,1000,150,1005);
        add(128,1000,150,1000);
        add(192,1000,150,1000);
        run(0);
        add(35946,1000,150,1000);
        add(0,1004,150,1007);
        add(64,1000,150,1000);
        add(128,2000,150,-1);
        add(192,1000,150,1000);
        run(1);
        // Same background evidence, but preserve a foreground at the threshold.
        add(64,1000,150,1000);
        add(128,500,96,500);
        add(192,1000,150,1000);
        run(1);
        // Simulated retry. The rejected attempt must leave no stale history.
        add(64,1000,150,1000);
        add(128,500,60,-1);
        add(192,1000,150,1000);
        run(1);
        add(35946,1000,150,1000);
        add(0,2000,150,2000);
        add(64,1000,150,1000);
        add(128,500,150,500);
        add(192,1000,150,1000);
        run(2);
        // Sharp step, missing beam, and a strong narrow foreground object.
        add(0,2000,150,2000);
        add(64,500,170,500);
        add(128,2000,150,2000);
        add(256,2020,150,2020);
        add(320,2000,150,2000);
        run(3);
        add(42,200,99,200);
        run(4);
        $display("PASS filter: smoothing, spikes, gap, wrap, retry, singleton, backpressure");
        $finish;
    end
    initial #300000 $fatal(1,"timeout");
endmodule
