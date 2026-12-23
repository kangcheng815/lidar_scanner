`timescale 1ns/1ps
module tb_live;
    `include "count.svh"
    localparam DIV=8;
    bit clk, pixel_clk, start, ps2_clk=1, ps2_data=1;
    bit rx=1, rst=1;
    wire [5:0] yaw, pitch, displayed_yaw;
    always #5 clk=!clk;
    always #16.25 pixel_clk=!pixel_clk;
    logic [7:0] capture [0:2819];
    logic [63:0] expected [0:N-1], ram [0:2*N-1];
    wire [3:0] fault;
    wire [15:0] pos, plane, retries;
    wire [16:0] display_count;
    wire [21:0] count, addr;
    wire [63:0] wdata, data;
    wire req, we, moving, active, scene_valid, frame_start, valid, ready, last, rendered;
    wire [21:0] slot = addr>=4000000 ? addr-4000000+N : addr;
    wire [63:0] rdata = ram[slot];
    // Intermittent memory stalls during writes and reads.
    logic [2:0] tick=0;
    wire ack = req && tick==0;
    integer views=0;
    always @(posedge clk) begin
        tick <= tick+1'b1;
        if (ack && we) ram[slot] <= wdata;
        if (frame_start) views++;
        if (!rst && fault!=0) $fatal(1,"scan fault %d at %d",fault,plane);
        if (!rst && pos>36) $fatal(1,"motor outside test envelope");
        if (scene_valid && (moving || pos!=36)) $fatal(1,"motor moved after scan");
    end
    scan_core #(.CLK_HZ(230400*DIV), .SPR(72), .LIVE(1), .LIMIT(131071), .MAX_POS(36), .PLANES(10),
                .MIN_MM(200), .REQUIRE_SPAWN(0), .SETTLE(500), .GUARD(100),
                .TABLE_FILE("poses.mem")) scan (
        .clk, .rst, .start, .rx, .flip_vertical(1'b0), .clockwise(1'b1),
        .coil(), .plane, .pos, .retries, .moving, .active, .scene_valid,
        .fault, .count, .display_count, .req, .we, .addr, .wdata, .ack,
        .mem_error(1'b0), .rdata, .grid_addr(14'd0), .occupied(),
        .frame_start, .ready, .valid, .last, .data);
    look_keys keys (.clk, .rst(!scene_valid || rst), .ps2_clk, .ps2_data, .displayed_yaw, .yaw, .pitch);
    scene_vga #(.LIVE(1)) video (
        .clk, .pixel_clk, .rst, .scene_valid, .grayscale(1'b0), .pitch, .yaw, .displayed_yaw,
        .frame_start, .ready, .valid, .last, .data, .rendered,
        .red(), .green(), .blue(), .hs(), .vs());
    task automatic packet(input integer index);
        logic [9:0] bits;
        for (int j=0;j<47;j++) begin
            bits = {1'b1,capture[47*index+j],1'b0};
            for (int b=0;b<10;b++) begin
                rx=bits[b];
                repeat(DIV) @(negedge clk);
            end
        end
        repeat(80) @(negedge clk);
    endtask
    task automatic dump(input string path);
        integer fd;
        fd=$fopen(path,"w");
        if (!fd) $fatal(1,"cannot open frame dump");
        for (int i=0;i<76800;i++) $fdisplay(fd,"%03h",video.front[i]);
        $fclose(fd);
    endtask
    task automatic send_key(input logic [7:0] code);
        logic [10:0] frame;
        frame={1'b1,~^code,code,1'b0};
        for (int i=0;i<11;i++) begin
            ps2_data=frame[i];
            repeat(12) @(negedge clk);
            ps2_clk=0;
            repeat(15) @(negedge clk);
            ps2_clk=1;
            repeat(15) @(negedge clk);
        end
    endtask
    always @(posedge clk) if (!rst && video.writing && video.y < 480)
        $fatal(1,"frame changed during active video");
    initial begin
        $readmemh("capture.hex",capture);
        $readmemh("expected.hex",expected);
        repeat(10) @(negedge clk);
        rst=0;
        packet(0);
        start=1;
        @(negedge clk);
        start=0;
        for (int i=0;i<10;i++) begin
            while (!active) packet(0);
            if (plane!==i || moving) $fatal(1,"wrong plane");
            for (int p=0;p<60 && active;p++) packet(p);
        end
        wait(scene_valid);
        if (count!==N || display_count!==N || retries!=0) $fatal(1,"count %d",count);
        for (int i=0;i<N;i++)
            if (ram[i]!==expected[i] || ram[N+i]!==expected[i])
                $fatal(1,"point %d got %h expected %h",i,ram[i],expected[i]);
        wait(rendered && video.show);
        dump("front.hex");
        send_key(8'he0);
        send_key(8'h6b);
        wait(displayed_yaw==1 && !video.writing);
        dump("turn.hex");
        send_key(8'h32);
        wait(displayed_yaw==32 && !video.writing);
        dump("rear.hex");
        send_key(8'he0);
        send_key(8'h72);
        wait(views==4 && video.writing);
        wait(!video.writing);
        dump("down.hex");
        if (views!=4 || !video.show) $fatal(1,"unexpected redraw count or blank display");
        $display("PASS live: %d recorded returns, one way, four VGA views",count);
        $finish;
    end
    initial begin
        repeat(16000000) @(posedge clk);
        $fatal(1,"live timeout plane %d",plane);
    end
endmodule
