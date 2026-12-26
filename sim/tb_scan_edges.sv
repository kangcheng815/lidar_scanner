`timescale 1ns/1ps
// Unit-level boundary checks complement the serial room replay.
module tb_scan_edges;
    logic clk=0, rst=1;
    always #5 clk=!clk;
    logic active=0, sample_valid=0;
    logic [15:0] theta, distance;
    wire take, complete, gap;
    sweep_capture sweep (.clk, .active, .valid(sample_valid), .theta, .distance,
                         .take, .complete, .gap);

    // Geometry: nonzero offsets and reversed lid; second vector exceeds int16.
    logic launch=0;
    wire idle, projected, clipped;
    wire [63:0] point;
    polar_xyz #(.COVER_RIGHT(0), .RADIAL(30), .LATERAL(40)) geom (
        .clk, .rst, .start(launch), .consume(1'b1), .theta, .distance,
        .intensity(8'had), .ca(18'sd0), .sa(-18'sd65536),
        .idle, .valid(projected), .clipped, .point);

    logic tx_valid=0;
    wire tx_ready, tx, byte_valid, framing;
    wire [7:0] byte_out;
    point_tx #(.DIV(16)) serializer (.clk, .rst, .valid(tx_valid),
        .ready(tx_ready), .data(64'h0123456789abcdef), .tx);
    uart_rx #(.CLK_HZ(3686400)) decoder (.clk, .rst, .rx(tx),
        .valid(byte_valid), .frame_err(framing), .data(byte_out));

    logic start=0, frame_start=0, blocked=0;
    logic [21:0] count=0;
    wire req, we, occupied, scene_valid, rejected, valid, last;
    wire [21:0] addr;
    wire [63:0] wdata, data;
    wire [21:0] display_count;
    wire [63:0] rdata = blocked ? {16'd50,16'd50,16'd500,16'd0} :
                                {16'd2000,16'd0,16'd500,addr[15:0]};
    logic [63:0] stored;
    always @(posedge clk) if (req && we) stored <= wdata;
    scene_prepare scene (.clk, .rst, .start, .withdraw(1'b0), .count, .req, .we, .addr, .wdata,
        .ack(req), .rdata(addr>=4000000 ? stored : rdata),
        .grid_addr(14'd0), .occupied, .scene_valid, .rejected, .display_count,
        .frame_start, .ready(1'b1), .valid, .last, .data);

    task automatic run_scene(input integer n, input bit obstacle);
        rst=1;
        repeat(3) @(negedge clk);
        rst=0;
        count=n;
        blocked=obstacle;
        start=1;
        @(negedge clk);
        start=0;
        wait(scene_valid || rejected);
        if (rejected !== (obstacle || n==0)) $fatal(1,"scene rejection");
        if (!rejected && display_count !== (n>32768 ? 32768 : n))
            $fatal(1,"display count %d",display_count);
    endtask

    initial begin
        repeat(5) @(negedge clk);
        rst=0;
        theta=35950;
        distance=0;
        active=1;
        sample_valid=1;
        #1;
        if (take) $fatal(1,"zero return");
        @(negedge clk);
        theta=0;
        distance=1000;
        #1;
        if (!take || gap || complete) $fatal(1,"premature wrap");
        @(negedge clk);
        theta=500;
        #1;
        if (!gap || take) $fatal(1,"missed gap");
        active=0;
        theta=9000;
        launch=1;
        @(negedge clk);
        launch=0;
        wait(projected);
        if (clipped || point!=={16'd40,-16'sd30,16'd2300,16'haaa0})
            $fatal(1,"mount offsets %h",point);
        wait(idle);
        @(negedge clk);
        theta=0;
        distance=65535;
        launch=1;
        @(negedge clk);
        launch=0;
        wait(projected);
        if (!clipped) $fatal(1,"coordinate overflow");

        @(negedge clk);
        tx_valid=1;
        @(negedge clk);
        tx_valid=0;
        for (int i=0;i<8;i++) begin
            wait(byte_valid);
            if (framing || byte_out !== 8'(64'h0123456789abcdef >> (8*i)))
                $fatal(1,"export byte %d",i);
            wait(!byte_valid);
        end
        run_scene(0,0);
        run_scene(1,1);
        run_scene(1,0);
        @(negedge clk);
        frame_start=1;
        @(negedge clk);
        frame_start=0;
        wait(valid);
        if (!last || data!==stored) $fatal(1,"singleton frame");
        run_scene(32768,0);
        run_scene(32769,0);
        $display("PASS edges: gap, zero, offsets, overflow, UART export, spawn, 0/1/32768/32769");
        $finish;
    end
    initial begin
        repeat(600000) @(posedge clk);
        $fatal(1,"timeout");
    end
endmodule
