`timescale 1ns/1ps
// pose_search alone against tools/pose_model.py: every hit count that matters decides the
// pose, and every moved point is compared. FULL runs the level sizes of the board.
module tb_pose;
`ifdef FULL
    localparam integer HALF=32, CELLS_A=10, CELLS_B=10;
    localparam string CASES="pose_full.txt";
`else
    localparam integer HALF=4, CELLS_A=40, CELLS_B=20;
    localparam string CASES="pose_cases.txt";
`endif
    bit clk, rst=1;
    bit [1:0] start;
    always #5 clk=!clk;
    logic [21:0] first, count;
    logic [63:0] ram [0:16383], want [0:16383];
    wire req [0:1], we [0:1], done [0:1], bad [0:1];
    wire [21:0] addr [0:1];
    wire [63:0] wdata [0:1];
    wire [12:0] heading [0:1];
    wire signed [15:0] shift_x [0:1], shift_y [0:1];
    logic [15:0] lfsr=16'hace1;
    wire grant = lfsr[2] | lfsr[5];
    bit finished;
    int which;
    for (genvar g=0;g<2;g++) begin : dut
        wire ack = req[g] && grant;
        pose_search #(.COARSE_TURNS(256), .COARSE_TURN(32), .COARSE_HALF(HALF),
                      .MIN_CELLS(g ? CELLS_B : CELLS_A)) search (
            .clk, .rst, .start(start[g]), .first, .count, .ceiling(16'd2000),
            .req(req[g]), .we(we[g]), .addr(addr[g]), .wdata(wdata[g]), .ack,
            .rdata(ack ? ram[addr[g]] : 64'hx), .done(done[g]), .bad(bad[g]),
            .heading(heading[g]), .shift_x(shift_x[g]), .shift_y(shift_y[g]));
        always @(posedge clk) begin
            if (done[g]) finished=1;
            if (!rst && req[g]) begin
                if (addr[g]>=count || (we[g] && addr[g]<first)) $fatal(1,"access outside the scan: %0d",addr[g]);
                if (we[g] && ack) ram[addr[g]] <= wdata[g];
            end
        end
    end
    always @(posedge clk) lfsr <= {lfsr[14:0],lfsr[15]^lfsr[13]^lfsr[12]^lfsr[10]};
    integer file, cases=0, refusals=0, turns, step, half, cells, lo, hi, h, x, y, refuse;
    initial begin
        file=$fopen(CASES,"r");
        if (!file) $fatal(1,"no cases");
        repeat(4) @(negedge clk);
        rst=0;
        while ($fscanf(file,"%d %d %d %d %d %d %d %d %d %d",turns,step,half,cells,lo,hi,h,x,y,refuse)==10) begin
            if (turns!=256 || step!=32 || half!=HALF || (cells!=CELLS_A && cells!=CELLS_B))
                $fatal(1,"case for another level size");
            which = cells!=CELLS_A;
            first=lo;
            count=hi;
            for (int i=0;i<lo;i++) begin
                if ($fscanf(file,"%h",ram[i])!=1) $fatal(1,"short case file");
                want[i]=ram[i];
            end
            for (int i=lo;i<hi;i++)
                if ($fscanf(file,"%h %h",ram[i],want[i])!=2) $fatal(1,"short case file");
            finished=0;
            start[which]=1;
            @(negedge clk);
            start=0;
            wait(finished);
            repeat(2) @(negedge clk);
            if (bad[which]!=refuse || (!refuse && (heading[which]!=h || shift_x[which]!=x || shift_y[which]!=y)))
                $fatal(1,"case %0d: got %0d %0d %0d bad %b, expected %0d %0d %0d %0d",cases,
                       heading[which],shift_x[which],shift_y[which],bad[which],h,x,y,refuse);
            for (int i=0;i<hi;i++)
                if (ram[i]!==want[i]) $fatal(1,"case %0d word %0d: %h expected %h",cases,i,ram[i],want[i]);
            cases++;
            refusals+=refuse;
        end
        $display("PASS pose: %0d scans against the integer model, %0d of them refused, %0d clocks",
                 cases,refusals,$time/10);
        $finish;
    end
endmodule
