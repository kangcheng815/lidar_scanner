`timescale 1ns/1ps
module tb_scan;
    wire flip_vertical=0, clockwise=0;
    `include "room_config.svh"
    localparam integer N=719*PLANES, DIV=8, DISPLAY_BASE=(N+1)/2;
    logic clk=0, rst=1, start=0;
`ifdef MOCK_REPLAY
    wire rx, frame_start, ready;
`else
    logic rx=1, frame_start=0, ready=0;
`endif
    always #5 clk = !clk;
    wire [3:0] coil, fault;
    wire [15:0] plane, pos, retries;
    wire [21:0] display_count;
    wire moving, active, scene_valid, valid, last, occupied;
    wire no_room, align_bad, pose_bad;       // live only, must stay 0 here
    wire [1:0] number;
    wire redo=0, rewind=0;
    wire [15:0] ceiling_a, ceiling_b;
    wire [21:0] count, addr;
    logic [13:0] grid_addr=0;
    wire [63:0] data, wdata, rdata;
    wire req, we, ack, mem_error;
    wire [26:0] awaddr, araddr;
    wire [127:0] wd;
    logic [127:0] rd;
    wire [15:0] strb;
    wire awvalid, wvalid, arvalid, bready, rready;
    logic bvalid=0, rvalid=0;
    wire [1:0] bresp=0, rresp=0;
    logic [15:0] lfsr=16'hace1;
    wire awready=lfsr[1], wready=lfsr[6], arready=lfsr[8];
    logic [127:0] ram [0:DISPLAY_BASE+(K+1)/2-1];
    logic [7:0] packets [0:PLANES*61*47-1];
    logic [63:0] archive [0:N-1], display_pts [0:K-1];
    logic grid [0:16383];
    logic [51:0] schedule [0:PLANES-1];

    wire away;
    // COLOR only, tied off
    wire scanning, station, aux_ack;
    wire hold=0, aux_busy=0, aux_req=0, aux_we=0, color_on=0, rotate_ccw=0, shot_ok=0;
    wire [21:0] aux_addr=0;
    wire [21:0] colored;
    wire [63:0] aux_wdata=0;
    wire [15:0] yaw0=0, shot_pos=0;
    wire [3:0] shot;
    scan_core #(.CLK_HZ(230400*DIV), .SPR(SPR), .PLANES(PLANES),
                .SETTLE(500), .GUARD(100), .LIMIT(K),
                .TABLE_FILE("test_scan.mem")) dut (.*);
    point_axi bridge (.*);

    // Map the two disjoint DDR regions into a small simulation RAM.
    function automatic integer slot(input logic [26:0] a);
        if (a[3:0]!=0) $fatal(1,"unaligned AXI address");
        if (a < N*8) slot = a/16;
        else if (a >= 32000000 && a < 32000000+K*8)
            slot = DISPLAY_BASE+(a-32000000)/16;
        else $fatal(1,"unexpected address %d",a);
    endfunction

    logic have_aw=0, have_w=0;
    logic [26:0] saved_addr;
    logic [127:0] saved_data;
    logic [15:0] mask;
    always @(posedge clk) begin
        lfsr <= {lfsr[14:0],lfsr[15]^lfsr[13]^lfsr[12]^lfsr[10]};
        if (awvalid && awready) begin
            saved_addr <= awaddr;
            have_aw <= 1;
        end
        if (wvalid && wready) begin
            saved_data <= wd;
            mask <= strb;
            have_w <= 1;
        end
        if (have_aw && have_w && lfsr[3]) begin
            for (int i=0;i<16;i++)
                if (mask[i]) ram[slot(saved_addr)][8*i +: 8] <= saved_data[8*i +: 8];
            have_aw <= 0;
            have_w <= 0;
            bvalid <= 1;
        end
        if (bvalid && bready) bvalid <= 0;
        if (arvalid && arready) begin
            rd <= ram[slot(araddr)];
            rvalid <= 1;
        end
        if (rvalid && rready) rvalid <= 0;
        if (!rst && fault) $fatal(1,"fault %d plane=%d count=%d",fault,plane,count);
        if (!rst && (number!=0 || no_room || align_bad || pose_bad || ceiling_a!=0 || ceiling_b!=0)) $fatal(1,"live status outside live mode");
    end

`ifdef MOCK_REPLAY
    logic pixel_clk=0;
    always #16.25 pixel_clk = !pixel_clk;
    wire rendered, hs, vs, live;
    wire [3:0] red, green, blue;
    mock_lidar #(.DIV(DIV)) source (
        .clk, .rst, .start, .active, .plane, .stop(scene_valid), .tx(rx));
    lidar_monitor #(.CLK_HZ(230400*DIV)) monitor (
        .clk, .rst, .rx, .live);
    scene_vga video (
        .yaw(6'd0), .pitch(6'd0), .displayed_yaw(),
        .clk, .rst, .pixel_clk, .scene_valid, .frame_start, .grayscale(1'b0), .small_dots(1'b0), .valid, .ready,
        .last, .data, .rendered, .current(), .red, .green, .blue, .hs, .vs);
    integer transfers=0;
    always @(posedge clk) if (valid && ready) begin
        if (data !== display_pts[transfers] || last !== (transfers == K-1))
            $fatal(1,"bad renderer input %d",transfers);
        transfers <= transfers+1;
    end
`else
    // Byte order and bit timing are independent of the DUT's receiver.
    task automatic send_packet(input integer p, input bit corrupt);
        logic [9:0] bits;
        for (int j=0;j<47;j++) begin
            bits = {1'b1,packets[47*p+j],1'b0};
            if (corrupt && j==46) bits[1] = !bits[1];
            for (int b=0;b<10;b++) begin
                rx = bits[b];
                repeat (DIV) @(negedge clk);
            end
        end
        // 60 packets/revolution at 6 Hz.
        repeat ((640-47*10)*DIV) @(negedge clk);
    endtask
`endif

    // The sensor keeps transmitting stale packets throughout motor moves.
    integer dump;
    initial begin
        $readmemh("packets.hex",packets);
        $readmemh("test_scan.mem",schedule);
        $readmemh("archive.hex",archive);
        $readmemh("display.hex",display_pts);
        $readmemh("grid.hex",grid);
        repeat (8) @(negedge clk);
        rst=0;
        start=1;
        @(negedge clk);
        start=0;
`ifdef MOCK_REPLAY
        wait(scene_valid);
        if (!live || count!==N || display_count!==K || retries!==0)
            $fatal(1,"bad replay count %d retries %d",count,retries);
`else
        for (int k=0;k<PLANES;k++) begin
            while (!active) send_packet(0,0);
            if (k==1) begin
                // Wrong plane before bad CRC: ensure rollback erases it.
                send_packet(0,0);
                send_packet(1,1);
                while (!active) send_packet(0,0);
            end
            if (moving || plane!==k || pos!==schedule[k][51:36])
                $fatal(1,"motor mismatch at plane %d",k);
            for (int p=0;p<61;p++) send_packet(k*61+p,0);
        end
        wait(scene_valid);
        if (count!==N || display_count!==K || retries!==1)
            $fatal(1,"counts %d %d retries %d",count,display_count,retries);
`endif
        dump = $fopen("rtl_room.hex","w");
        if (!dump) $fatal(1,"cannot open RTL dump");
        for (int i=0;i<N;i++) begin
            if (ram[i/2][64*(i%2) +: 64] !== archive[i])
                $fatal(1,"point %d got %h expected %h",i,ram[i/2][64*(i%2) +: 64],archive[i]);
            $fdisplay(dump,"%016h",ram[i/2][64*(i%2) +: 64]);
        end
        $fclose(dump);
        for (int i=0;i<16384;i++) begin
            @(negedge clk);
            grid_addr=i;
            @(posedge clk); #1;
            if (occupied !== grid[i]) $fatal(1,"grid mismatch %d",i);
        end
`ifdef MOCK_REPLAY
        wait(video.show);
        if (!rendered || transfers!=K) $fatal(1,"render incomplete");
        dump = $fopen("vga.hex","w");
        if (!dump) $fatal(1,"cannot open VGA dump");
        for (int line=0;line<525;line++) begin
            for (int col=0;col<800;col++) begin
                @(posedge pixel_clk); #1;
                if (hs !== !(col>=656 && col<752) || vs !== !(line>=490 && line<492))
                    $fatal(1,"bad sync %d %d",line,col);
                if (col<640 && line<480) $fdisplay(dump,"%03h",{red,green,blue});
                else if ({red,green,blue}!==12'd0) $fatal(1,"nonblack blanking");
            end
        end
        $fclose(dump);
        if (live) $fatal(1,"LiDAR watchdog failed to expire");
        $display("PASS mock: %d points, %d rendered, 640x480 VGA timing",N,K);
`else
        repeat (2) begin
            @(negedge clk);
            frame_start=1;
            @(negedge clk);
            frame_start=0;
            for (int i=0;i<K;i++) begin
                ready=0;
                wait(valid);
                repeat (3) begin
                    @(negedge clk);
                    if (!valid || data!==display_pts[i] || last!==(i==K-1))
                        $fatal(1,"display mismatch %d",i);
                end
                ready=1;
                @(negedge clk);
            end
        end
        $display("PASS scan: %d points, 16384 cells, two %d-point frames, CRC retry",N,K);
`endif
        $finish;
    end
    initial begin
        repeat (5000000+PLANES*500000) @(posedge clk);
        $fatal(1,"timeout plane=%d count=%d",plane,count);
    end
endmodule
