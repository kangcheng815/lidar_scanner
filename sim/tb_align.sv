`timescale 1ns/1ps
// Several places in one power cycle, from serial packets to the VGA buffer. Runs:
//   0 first scan               1 no ceiling: dropped, code 5   2 same place again: kept
//   3 another room: dropped, code 6   4 third place: kept, memory full
//   5 with SW3 up: replaces run 4
// With REDO defined: the runs of the vectors in the current folder one after the other,
// SW3 as they say (REDOS in check_align.py). BTND rewinds after each run, and after a
// memory fault at the end. The shaft is followed from the coil currents.
module tb_align;
    `include "align.svh"
    localparam DIV=8, NA=TOTAL[0], PLANES=10;
    bit clk, pixel_clk, rx=1, rst=1, button, rewound, small_dots, live=1;
    always #5 clk=!clk;
    always #16.25 pixel_clk=!pixel_clk;
    logic [7:0] bytes [0:RUNS*PLANES*PACKETS*47-1];
    logic [63:0] expected [0:MOST-1], ram [0:2*MOST-1];
    logic [11:0] first_view [0:76799];
    wire [3:0] fault;
    wire [15:0] pos, plane, retries, ceiling_a, ceiling_b;
    wire [21:0] count, display_count, addr;
    wire [63:0] wdata, data;
    wire req, we, moving, active, scene_valid, frame_start, valid, ready, last;
    wire rendered, current, no_room, align_bad, pose_bad, trigger;
    wire [1:0] number;
    bit redo, back_button, broken;
    wire rewind, away, interrupted;
    wire [3:0] coil;
    localparam TAKE_UP=4;
    integer shaft=0, lowest=0, phase=0, now, delta;
    always @(negedge clk) if (coil!=0) begin
        case (coil)
            4'b0001: now=0; 4'b0011: now=1; 4'b0010: now=2; 4'b0110: now=3;
            4'b0100: now=4; 4'b1100: now=5; 4'b1000: now=6; default: now=7;
        endcase
        delta=(now-phase+12)%8-4;
        if (delta<-1 || delta>1) $fatal(1,"motor skipped a step");
        phase=now;
        shaft+=delta;
        if (shaft<lowest) lowest=shaft;
    end
    integer kept=0;                          // points that no run may touch
    wire [63:0] rdata = ram[addr];
    logic [2:0] tick=0;
    wire ack = req && tick==0;
    integer views=0, streamed=0, triggers=0;
    always @(posedge clk) begin
        tick <= tick+1'b1;
        if (ack && we) ram[addr] <= wdata;
        if (ack && we && addr<kept) $fatal(1,"earlier scan overwritten at %0d",addr);
        if (frame_start) begin
            views++;
            streamed=0;
        end
        if (valid && ready) begin
            streamed++;
            if (last && streamed!=display_count) $fatal(1,"truncated stream");
        end
        if (trigger) triggers++;
        if (!rst && fault!=0 && !broken) $fatal(1,"scan fault %0d at %0d",fault,plane);
        if (!rst && pos>36) $fatal(1,"motor outside travel");
        if (scene_valid && moving && !rewind) $fatal(1,"motor moved while a room is shown");
        if (current && !scene_valid && $past(!scene_valid)) $fatal(1,"old picture marked as current");
    end
    start_gate #(.HOLD(10)) gate (.clk, .rst, .button, .live, .rewound,
        .scene_valid, .blocked(scene_valid && !redo && (ceiling_a==0 || no_room)), .rewinding(rewind || interrupted), .direction(1'(CLOCKWISE)), .trigger, .clockwise());
    rewind_gate #(.HOLD(1000), .QUIET(10)) back (.clk, .rst, .button(back_button), .stop(button), .live,
        .start(trigger), .scene_valid, .failed(fault!=0), .active, .away, .pos, .rewind, .interrupted, .showing(), .remaining());
    scan_core #(.TAKE_UP(TAKE_UP), .CLK_HZ(230400*DIV), .SPR(72), .LIVE(1), .MAX_POS(36), .PLANES(PLANES),
                .MIN_MM(200), .REQUIRE_SPAWN(0), .SETTLE(500), .GUARD(100), .ROLL(ROLL),
                .RADIAL(RADIAL), .LATERAL(LATERAL), .LEAN(LEAN), .CONE(CONE), .MAX_SCANS(MAX_SCANS),
                .COARSE_TURNS(TURNS), .COARSE_TURN(TURN_STEP), .COARSE_HALF(HALF), .MIN_CELLS(MIN_CELLS), .MIN_SHARE(MIN_SHARE),
                .ALIGN_POINTS(MIN_POINTS), .TABLE_FILE("align_poses.mem")) scan (
        .clk, .rst, .start(trigger), .rx, .flip_vertical(1'b0), .clockwise(1'(CLOCKWISE)), .redo,
        .rewind, .away, .coil, .plane, .pos, .retries, .moving, .active, .scene_valid,
        .fault, .count, .display_count, .number, .no_room, .align_bad, .pose_bad, .ceiling_a, .ceiling_b,
        .req, .we, .addr, .wdata, .ack, .mem_error(broken), .rdata, .grid_addr(14'd0), .occupied(),
        .frame_start, .ready, .valid, .last, .data);
    scene_vga #(.LIVE(1)) video (
        .clk, .pixel_clk, .rst, .scene_valid, .grayscale(1'b0), .small_dots, .pitch(6'd0), .yaw(6'd0),
        .displayed_yaw(), .frame_start, .ready, .valid, .last, .data, .rendered, .current,
        .red(), .green(), .blue(), .hs(), .vs());
    wire usb, usb_valid;
    wire [3:0] problem = fault!=0 ? fault : align_bad ? 4'd5 : pose_bad ? 4'd6 : 4'd0;
    wire [7:0] usb_byte;
    integer log;
    usb_tap #(.CLK_HZ(230400*DIV)) tap (.clk, .rst, .rx, .clockwise(1'(CLOCKWISE)), .active,
        .scene_valid, .fault(problem), .plane({number[0],number[1],plane[11:0]}), .tx(usb));
    uart_rx #(.CLK_HZ(230400*DIV)) pc (.clk, .rst, .rx(usb), .data(usb_byte), .valid(usb_valid), .frame_err());
    always @(posedge clk) if (usb_valid) $fdisplay(log,"%02h",usb_byte);

    task automatic packet(input int index, input bit corrupt);
        logic [9:0] bits;
        for (int j=0;j<47;j++) begin
            bits = {1'b1,bytes[47*index+j],1'b0};
            if (corrupt && j==46) bits[1]=!bits[1];
            for (int b=0;b<10;b++) begin
                rx=bits[b];
                repeat(DIV) @(negedge clk);
            end
        end
        repeat(640) @(negedge clk);
    endtask
    // Feed one scan. Optionally spoil a packet of one station, which repeats it.
    task automatic feed(input int run, spoil);
        int base;
        for (int i=0;i<PLANES;i++) begin
            base=(run*PLANES+i)*PACKETS;
            while (!active) packet(base,0);
            if (i==spoil) begin
                packet(base,0);
                packet(base+1,1);
                while (!active) packet(base,0);
            end
            if (plane!==i || moving) $fatal(1,"wrong plane");
            if (run!=0 && (!video.rendered || current)) $fatal(1,"display state during a later scan");
            for (int p=0;p<PACKETS && active;p++) packet(base+p,0);
        end
    endtask
    task automatic press;
        @(negedge clk);
        button=1;
        repeat(20) @(negedge clk);
        button=0;
        repeat(20) @(negedge clk);
    endtask
    // The memory after a run, the verdict, and what the display shows.
    task automatic compare(input int run);
        int n;
        string path;
        n=TOTAL[run];
        path=$sformatf("align_expected_%0d.hex",run);
        $readmemh(path,expected);
        if (count!==n || display_count!==n) $fatal(1,"count %0d, expected %0d",count,n);
        if (problem!=CODE[run] || ceiling_a!=CEIL_A[run] || ceiling_b!=CEIL_B[run] || number!=NUMBER[run])
            $fatal(1,"run %0d: code %0d ceilings %0d %0d number %0d",run,problem,ceiling_a,ceiling_b,number);
        for (int i=0;i<n;i++)
            if (ram[i]!==expected[i]) $fatal(1,"point %0d got %h expected %h",i,ram[i],expected[i]);
    endtask
    task automatic dump(input string path);
        integer fd;
        fd=$fopen(path,"w");
        for (int i=0;i<76800;i++) $fdisplay(fd,"%03h",video.front[i]);
        $fclose(fd);
    endtask
    task automatic same_view(input string when_);
        for (int i=0;i<76800;i++)
            if (video.front[i]!==first_view[i]) $fatal(1,"picture changed %s",when_);
    endtask
    task automatic run_again(input int run);
        if (redo!=REDO[run]) $fatal(1,"SW3 does not match the vectors");
        rewound=0;
        repeat(20) @(negedge clk);
        rewound=1;
        press();
        wait(!scene_valid);
        repeat(5) @(negedge clk);
        if (problem!=0) $fatal(1,"old verdict kept");
        feed(run,-1);
        wait(scene_valid);
        compare(run);
        if (!redo && CODE[run]==0) kept=TOTAL[run-1];
        wait(current && !video.writing);
    endtask
    task automatic redraw_until_streaming;
        small_dots=!small_dots;
        wait(frame_start);
        wait(streamed==NA/3);
    endtask

`ifdef REDO
    integer ends [0:MAX_SCANS-1];            // points up to and including every kept scan
    task automatic rewind_all(input int from);
        if (shaft!=from || pos!=from) $fatal(1,"rewinding from %0d instead of %0d",shaft,from);
        lowest=0;
        repeat(20) @(negedge clk);
        back_button=1;
        repeat(1100) @(negedge clk);
        back_button=0;
        if (!rewind) $fatal(1,"BTND did nothing");
        wait(!away);
        repeat(5) @(negedge clk);
        if (shaft!=0 || pos!=0 || lowest!=-TAKE_UP || moving || rewind) $fatal(1,"rewound to %0d",shaft);
    endtask
    initial begin
        log=$fopen("align_usb.hex","w");
        $readmemh("align_bytes.hex",bytes);
        repeat(10) @(negedge clk);
        rst=0;
        repeat(20) @(negedge clk);
        for (int run=0;run<RUNS;run++) begin
            redo=REDO[run];
            kept=NUMBER[run]==0 ? 0 : ends[NUMBER[run]-1];
            rewound=0;
            repeat(20) @(negedge clk);
            rewound=1;
            press();
            if (triggers!=run+1) $fatal(1,"run %0d did not start",run);
            wait(!scene_valid);
            repeat(5) @(negedge clk);
            if (problem!=0) $fatal(1,"old verdict kept");
            feed(run,-1);
            wait(scene_valid);
            compare(run);
            if (CODE[run]==0 || NUMBER[run]==0) ends[NUMBER[run]]=TOTAL[run];
            wait(current && !video.writing);
            rewind_all(36);
            if (!scene_valid || !current || count!==TOTAL[run]) $fatal(1,"rewinding touched the scene");
            // Without SW3 nothing may start on top of a first scan without a ceiling or a full memory.
            if (CODE[run]==5 && NUMBER[run]==0 || CODE[run]==0 && NUMBER[run]==MAX_SCANS-1) begin
                redo=0;
                rewound=0;
                repeat(20) @(negedge clk);
                rewound=1;
                press();
                repeat(2000) @(negedge clk);
                if (triggers!=run+1 || !scene_valid) $fatal(1,"run %0d: started without room",run);
            end
        end
        // A memory fault in the middle of a scan. The way back is still known.
        redo=1;
        rewound=0;
        repeat(20) @(negedge clk);
        rewound=1;
        press();
        fork feed(0,-1); join_none
        wait(active && plane==5);
        broken=1;
        repeat(1000) @(negedge clk);
        if (fault!=3 || moving || scene_valid) $fatal(1,"no fault");
        rewind_all(20);
        $fclose(log);
        $display("PASS align: %0d runs with SW3, %0d points",RUNS,count);
        $finish;
    end
`else
    initial begin
        log=$fopen("align_usb.hex","w");
        $readmemh("align_bytes.hex",bytes);
        // A button held across reset, or pressed without LiDAR traffic, starts nothing.
        button=1;
        repeat(10) @(negedge clk);
        rst=0;
        repeat(10) @(negedge clk);
        button=0;
        repeat(20) @(negedge clk);
        rewound=1;
        live=0;
        press();
        live=1;
        if (triggers!=0) $fatal(1,"unsafe first start");
        press();
        if (triggers!=1) $fatal(1,"no first start");
        feed(0,-1);
        wait(scene_valid);
        compare(0);
        kept=NA;
        wait(current && !video.writing);
        if (views!=1) $fatal(1,"unexpected redraw");
        dump("align_0.hex");
        for (int i=0;i<76800;i++) first_view[i]=video.front[i];

        // SW1 still up from the first start: refused. Lowered: refused too, also if
        // it is raised while the button is still held.
        press();
        rewound=0;
        button=1;
        repeat(20) @(negedge clk);
        rewound=1;
        repeat(20) @(negedge clk);
        button=0;
        rewound=0;
        repeat(200) @(negedge clk);
        if (triggers!=1 || !scene_valid || number!=0) $fatal(1,"started without a rewound turntable");

        // Start in the middle of a frame. Two redraws bring the first view back.
        redraw_until_streaming();
        wait(current && video.state==5);
        redraw_until_streaming();
        rewound=1;
        button=1;               // stays down through the whole scan
        repeat(20) @(negedge clk);
        if (triggers!=2 || !scene_valid) $fatal(1,"stream was cut");
        wait(!scene_valid);
        if (streamed!=NA) $fatal(1,"scene withdrawn after %0d points",streamed);
        // LiDAR traffic and the drawing of that last frame overlap here.
        feed(1,-1);
        same_view("during the second scan");
        wait(scene_valid);
        compare(1);
        wait(current && !video.writing);
        if (views!=4) $fatal(1,"%0d views, no redraw of the unchanged view",views);
        same_view("after a dropped second scan");
        repeat(200) @(negedge clk);
        if (triggers!=2 || !scene_valid) $fatal(1,"held button started again");
        button=0;
        rewound=0;
        repeat(20) @(negedge clk);

        rewound=1;
        press();
        wait(!scene_valid);
        repeat(5) @(negedge clk);
        if (align_bad) $fatal(1,"old verdict kept");
        fork
            feed(2,4);
            begin
                wait(active && plane==2);
                rewound=0;
                repeat(20) @(negedge clk);
                rewound=1;
                press();        // ignored while scanning
            end
        join
        wait(scene_valid);
        compare(2);
        kept=TOTAL[2];
        if (retries!=1) $fatal(1,"%0d retries",retries);
        wait(current && !video.writing);
        if (views!=5) $fatal(1,"unexpected redraw count %0d",views);
        dump("align_2.hex");
        press();                // SW1 was moved during that scan, not after it
        if (triggers!=3) $fatal(1,"%0d starts, SW1 moved during the scan counted",triggers);
        repeat(20000) @(negedge clk);
        if (!scene_valid || number!=1) $fatal(1,"press during the scan was remembered");

        run_again(3);
        if (no_room) $fatal(1,"dropped scan counted");
        run_again(4);
        dump("align_4.hex");
        // Three scans fill this memory. A fourth is refused, replacing the third is not.
        if (!no_room) $fatal(1,"memory not full");
        rewound=0;
        repeat(20) @(negedge clk);
        rewound=1;
        press();
        repeat(20000) @(negedge clk);
        if (triggers!=5 || !scene_valid) $fatal(1,"started without room");
        redo=1;
        run_again(5);
        dump("align_5.hex");
        $fclose(log);
        $display("PASS align: %0d runs, %0d points of three places, two scans dropped, one replaced",RUNS,count);
        $finish;
    end
`endif
    initial begin
        repeat(80000000) @(posedge clk);
        $fatal(1,"align timeout plane %0d count %0d",plane,count);
    end
endmodule
