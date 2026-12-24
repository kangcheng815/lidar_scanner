`timescale 1ns/1ps
// Feed all 401 sweeps with a continuously nonempty FIFO and downstream stalls.
module tb_filter_full;
    localparam N=401*667;
    bit clk, rst=1, go, active;
    always #5 clk=!clk;
    logic [15:0] plane;
    logic [55:0] vectors [0:N-1];
    integer rd=0, finish_at=0, cycles=0, accepted=0;
    wire empty=rd>=finish_at;
    wire [39:0] head=vectors[rd][55:16];
    wire ready=cycles%13<6;
    wire pop, valid, drained;
    wire [39:0] sample;
    range_filter dut (.*);
    always @(posedge clk) begin
        cycles <= cycles+1;
        if (pop) rd <= rd+1;
        if (rd>0 && valid && ready) begin
            if (vectors[rd-1][15:0]==0 ||
                sample !== {vectors[rd-1][55:40], vectors[rd-1][15:0], vectors[rd-1][23:16]})
                $fatal(1,"incorrect output on plane %d at %d",plane,rd-1);
            accepted <= accepted+1;
        end
    end
    integer expected=0;
    initial begin
        $readmemh("filter.hex",vectors);
        repeat(4) @(negedge clk);
        rst=0;
        for (int p=0;p<401;p++) begin
            plane=p;
            go=1;
            @(negedge clk);
            go=0;
            active=1;
            finish_at=(p+1)*667;
            for (int k=p*667;k<finish_at;k++)
                if (vectors[k][15:0]!=0) expected++;
            wait(empty);
            @(negedge clk);
            active=0;
            wait(drained);
            @(negedge clk);
            if (accepted!=expected) $fatal(1,"missing output on plane %d",plane);
        end
        $display("PASS filter_full: %d in, %d accepted, %d dropped",rd,accepted,rd-accepted);
        $finish;
    end
    initial #60000000 $fatal(1,"timeout");
endmodule
