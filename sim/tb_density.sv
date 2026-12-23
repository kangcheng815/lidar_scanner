`timescale 1ns/1ps
// Full live display buffer. Check that neither the 16-bit boundary nor
// the last DDR word truncates the decimator or the subsequent stream.
module tb_density;
    localparam integer LIMIT=131071, BASE=4000000;
    bit clk, start, frame_start, rst=1;
    always #5 clk=!clk;
    logic [21:0] count;
    wire [21:0] addr;
    wire [16:0] display_count;
    wire [63:0] wdata, data;
    wire req, we, scene_valid, rejected, valid, last;
    integer writes, reads;
    scene_prepare #(.LIMIT(LIMIT), .REQUIRE_SPAWN(0)) dut (
        .clk, .rst, .start, .count, .req, .we, .addr, .wdata,
        .ack(req), .rdata({42'd0,addr}), .grid_addr(14'd0), .occupied(),
        .scene_valid, .rejected, .display_count, .frame_start,
        .ready(1'b1), .valid, .last, .data);
    always @(posedge clk) if (!rst) begin
        if (rejected) $fatal(1,"unexpected scene rejection");
        if (req && we) begin
            if (addr != BASE+writes || writes >= LIMIT) $fatal(1,"display write wrapped");
            if (wdata !== ((64'd1+writes)*count+display_count-1)/display_count-1)
                $fatal(1,"wrong sample %d",writes);
            writes++;
        end
        if (valid) begin
            if (data != BASE+reads || last !== (reads==display_count-1))
                $fatal(1,"wrong frame cursor or last");
            reads++;
        end
    end
    task automatic run(input integer n);
        rst=1;
        repeat(3) @(negedge clk);
        writes=0; reads=0; count=n;
        rst=0; start=1;
        @(negedge clk);
        start=0;
        wait(scene_valid);
        if (display_count != (n<LIMIT ? n : LIMIT) || writes!=display_count)
            $fatal(1,"wrong display count");
        @(negedge clk);
        frame_start=1;
        @(negedge clk);
        frame_start=0;
        wait(reads==writes);
        @(negedge clk);
    endtask
    initial begin
        run(65536);
        run(131071);
        run(240787);
        $display("PASS density: full 17-bit display buffer, selection and readback");
        $finish;
    end
    initial #60000000 $fatal(1,"timeout");
endmodule
