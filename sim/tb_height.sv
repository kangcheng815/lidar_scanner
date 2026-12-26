`timescale 1ns/1ps
// height_align alone against tools/height_model.py: limits, refusals, saturation.
module tb_height;
    bit clk, start, second, restart, restart_first, rst=1;
    always #5 clk=!clk;
    logic [21:0] first, count;
    logic [63:0] ram [0:8191], want [0:8191];
    wire req, we, done, bad;
    wire [21:0] addr;
    wire [63:0] wdata;
    wire [15:0] ceiling_a, ceiling_b;
    logic [15:0] lfsr=16'hace1;
    wire ack = req && lfsr[2];
    bit finished;
    height_align #(.MIN_POINTS(40)) dut (
        .clk, .rst, .restart, .restart_first, .start, .second, .first, .count, .req, .we, .addr, .wdata, .ack,
        .rdata(ack ? ram[addr] : 64'hx), .done, .bad, .ceiling_a, .ceiling_b);
    always @(posedge clk) begin
        lfsr <= {lfsr[14:0],lfsr[15]^lfsr[13]^lfsr[12]^lfsr[10]};
        if (done) finished=1;
        if (!rst && req) begin
            if (addr<first || addr>=count) $fatal(1,"access outside the scan: %d",addr);
            if (we && ack) ram[addr] <= wdata;
        end
    end
    integer file, cases=0, a, b, refuse, is_second, lo, hi;
    initial begin
        file=$fopen("height_cases.txt","r");
        if (!file) $fatal(1,"no cases");
        repeat(4) @(negedge clk);
        rst=0;
        while ($fscanf(file,"%d %d %d %d %d %d",is_second,lo,hi,a,b,refuse)==6) begin
            second=is_second; first=lo; count=hi;
            for (int i=lo;i<hi;i++)
                if ($fscanf(file,"%h %h",ram[i],want[i])!=2) $fatal(1,"short case file");
            if (second) begin
                restart=1;
                @(negedge clk);
                restart=0;
                if (ceiling_b!=0 || bad!=(ceiling_a==0)) $fatal(1,"old verdict kept");
            end else begin
                restart_first=1;
                @(negedge clk);
                restart_first=0;
                if (ceiling_a!=0 || ceiling_b!=0 || bad) $fatal(1,"old first ceiling kept");
            end
            finished=0;
            start=1;
            @(negedge clk);
            start=0;
            wait(finished);
            @(negedge clk);
            if (ceiling_a!=a || (second && ceiling_b!=b) || bad!=refuse)
                $fatal(1,"case %0d: got %0d %0d %b, expected %0d %0d %0d",cases,ceiling_a,ceiling_b,bad,a,b,refuse);
            for (int i=0;i<hi;i++)
                if (ram[i]!==want[i]) $fatal(1,"case %0d word %0d: %h expected %h",cases,i,ram[i],want[i]);
            cases++;
        end
        $display("PASS height: %0d scans against the integer model",cases);
        $finish;
    end
    initial #1000000000 $fatal(1,"height timeout");
endmodule
