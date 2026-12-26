`timescale 1ns/1ps
// Rewinding with BTND: both gates and the stepper with the board's travel. The shaft
// is followed from the coil currents alone, not from the stepper's own counter.
module tb_rewind;
    localparam HOLD=200, QUIET=10, TRAVEL=2275, TAKE_UP=64;
    bit active;
    bit clk, rst=1, button, back_button, live=1, rewound, failed, scene_valid, zero, go, scanning;
    logic [15:0] target;
    wire trigger, clockwise, rewind, interrupted, away, moving, showing;
    wire [6:0] remaining;
    wire [3:0] coil;
    wire [15:0] pos;
    integer starts=0, shaft=0, lowest=0, highest=0, steps=0, phase=0, now, delta;
    always #5 clk=!clk;
    start_gate #(.HOLD(QUIET)) gate (.clk, .rst, .button, .live, .rewound, .scene_valid,
        .blocked(1'b0), .rewinding(rewind || interrupted), .direction(1'b1), .trigger, .clockwise);
    rewind_gate #(.HOLD(HOLD), .QUIET(QUIET)) back (.clk, .rst, .button(back_button), .stop(button), .live,
        .start(trigger), .scene_valid, .failed, .active, .away, .pos, .rewind, .interrupted, .showing, .remaining);
    stepper_ctrl #(.CLK_HZ(1000), .SPR(4096), .MAX_POS(TRAVEL), .FORWARD_ONLY(1), .TAKE_UP(TAKE_UP)) motor (
        .clk, .rst, .en(!rst && (rewind || scanning)), .speed(rewind ? 2'd1 : 2'd2), .jog_fwd(1'b0), .jog_rev(1'b0),
        .go, .target, .rev(1'b0), .zero, .rewind, .coil, .pos, .moving, .away);
    always @(negedge clk) if (coil!=0) begin
        case (coil)
            4'b0001: now=0; 4'b0011: now=1; 4'b0010: now=2; 4'b0110: now=3;
            4'b0100: now=4; 4'b1100: now=5; 4'b1000: now=6; 4'b1001: now=7;
            default: $fatal(1,"coil pattern %b",coil);
        endcase
        delta=(now-phase+12)%8-4;
        if (delta<-1 || delta>1) $fatal(1,"jump of %0d steps",delta);
        phase=now;
        shaft+=delta;
        steps+=delta!=0;
        if (shaft<lowest) lowest=shaft;
        if (shaft>highest) highest=shaft;
        if (shaft<-TAKE_UP || shaft>TRAVEL) $fatal(1,"shaft at %0d",shaft);
    end
    always @(posedge clk) if (!rst) begin
        if (trigger) starts++;
        if (rewind && scanning) $fatal(1,"rewound during a scan");
        if (rewind && trigger) $fatal(1,"started while rewinding");
    end
    task automatic idle(input int n);
        repeat(n) @(negedge clk);
    endtask
    task automatic hold(input int n);
        idle(QUIET+5);
        back_button=1; idle(n);
        back_button=0; idle(QUIET+5);
    endtask
    task automatic confirm;
        rewound=0; idle(5);
        rewound=1; idle(5);
    endtask
    task automatic press(input int want, input string what);
        idle(QUIET+5);
        button=1; idle(5);
        button=0; idle(QUIET+5);
        if (starts!=want) $fatal(1,"%s: %0d starts, expected %0d",what,starts,want);
    endtask
    // The part of scan_core that matters here. The shaft counts from the new start.
    task automatic scan(input int distance);
        idle(20);                            // the last frame of the old scene
        scene_valid=0; scanning=1;
        // A stop can fall on a step whose coil pattern shows only when power returns.
        idle(3);
        zero=1; idle(1);
        zero=0; shaft=0; lowest=0; highest=0;
        target=distance/2; go=1; idle(1); go=0; idle(1);
        while (moving) idle(1);
        target=distance; go=1; idle(1); go=0; idle(1);
        while (moving) idle(1);
        idle(5);
        if (shaft!=distance || pos!=distance) $fatal(1,"scan ended at %0d",shaft);
        active=1; idle(5); active=0;
        idle(3);
        if (showing) $fatal(1,"countdown shown after a scan");
        scanning=0;
        idle(300);                           // calculating
    endtask
    task automatic still(input string what);
        integer was;
        was=steps;
        idle(2000);
        if (steps!=was || rewind || moving) $fatal(1,"%s: motor moved",what);
    endtask
    task automatic finish(input string what);
        for (int i=0;i<20000 && away;i++) idle(1);
        idle(5);
        if (!showing || remaining!=0) $fatal(1,"%s: %0d still to go",what,remaining);
        if (away || rewind || interrupted || moving || shaft!=0 || pos!=0 || lowest!=-TAKE_UP || coil!=0)
            $fatal(1,"%s: ended at %0d, lowest %0d",what,shaft,lowest);
    endtask
    initial begin
        int wanted, at;
        idle(5); rst=0;
        hold(HOLD+50);
        still("nothing to rewind after reset");
        confirm();
        press(1,"first scan");
        back_button=1;                       // held from the scan into the finished picture
        scan(TRAVEL);
        scene_valid=1;
        still("held since the scan");
        back_button=0;
        hold(HOLD-20);
        still("short press");
        idle(QUIET+5);
        for (int i=0;i<5;i++) begin          // bouncing contact, never HOLD in a row
            back_button=1; idle(HOLD/2);
            back_button=0; idle(1);
        end
        still("bounce");
        confirm();                           // too early, before the rewind
        hold(HOLD+50);
        if (!rewind) $fatal(1,"no rewind");
        finish("whole way");
        press(1,"SW1 moved before the rewind");
        hold(HOLD+50);
        still("already rewound");
        confirm();
        press(2,"scan after a rewind");
        scan(TRAVEL);
        scene_valid=1;
        // Stopped half way with BTND: no scan may start. Resumed.
        hold(HOLD+50);
        idle(3000);
        hold(5);
        at=shaft;
        if (at<500 || at>2000 || !interrupted) $fatal(1,"not stopped half way: %0d",at);
        still("stopped with BTND");
        if (!showing || remaining!=(at*45+1023)/1024) $fatal(1,"%0d to go shown at %0d",remaining,at);
        confirm();
        press(2,"start from half way");
        // Stopped with BTNC, which must not start a scan either.
        hold(HOLD+50);
        idle(1000);
        confirm();
        press(2,"BTNC while rewinding");
        if (shaft>=at || shaft<=0 || !interrupted) $fatal(1,"BTNC did not stop the rewind");
        still("stopped with BTNC");
        // Stopped while the gears are taken up.
        hold(HOLD+50);
        wait(shaft==-TAKE_UP); wait(shaft==-20);
        hold(5);
        still("stopped behind the start");
        if (remaining!=1) $fatal(1,"looks finished behind the start");
        hold(HOLD+50);
        finish("resumed");
        confirm();
        press(3,"scan after an interrupted rewind");
        scan(TRAVEL);
        scene_valid=1;
        // 5 V cut half way: the count is worthless from then on. Rewound by hand.
        hold(HOLD+50);
        idle(1000);
        hold(5);
        confirm();                           // while stopped half way
        press(3,"half way");
        live=0; idle(3);
        still("no LiDAR");
        live=1;
        if (!showing || remaining==0) $fatal(1,"broken off, but looks finished");
        press(3,"SW1 moved while stopped half way, then a dropout");
        hold(HOLD+50);
        still("after a power cut");
        confirm();
        press(4,"scan after rewinding by hand");
        scan(TRAVEL);
        scene_valid=1;
        live=0; idle(1); live=1;
        hold(HOLD+50);
        still("power cut before the rewind");
        confirm();
        press(5,"next scan");
        scan(TRAVEL);
        idle(QUIET+5);                       // pressed just before the scene is ready
        back_button=1; idle(HOLD/2);
        scene_valid=1; idle(HOLD+50);
        still("pressed too early");
        back_button=0;
        hold(HOLD+50);
        wait(shaft==-20 && lowest==-TAKE_UP); // broken off while the gears are taken up
        live=0; idle(3); live=1;
        confirm();
        press(6,"scan after breaking off behind the start");
        scan(TRAVEL);
        scene_valid=1;
        hold(HOLD+50);
        finish("nothing left over from the broken-off rewind");
        confirm();
        press(7,"one more");
        scan(TRAVEL);
        scene_valid=1;
        // 5 V cut, rewound by hand, new scan. A fault before the motor is zeroed must
        // not bring the old count back. The last frame takes longer than the hold.
        live=0; idle(3); live=1;
        confirm();
        press(8,"scan before a fault");
        hold(HOLD+50);
        still("between the trigger and the last frame");
        scene_valid=0; failed=1;
        hold(HOLD+50);
        still("fault before the motor was zeroed");
        rst=1; failed=0; idle(5); rst=0;
        starts=8;
        // The same with a turntable that was never touched: still no motion before the fault.
        confirm();
        press(9,"after the reset");
        scan(TRAVEL);
        scene_valid=1;
        confirm();
        press(10,"without rewinding");
        hold(HOLD+50);
        still("between the trigger and the last frame, count valid");
        // A fault leaves no scene, but the way back is known.
        scan(777);
        scene_valid=0;
        hold(HOLD+50);
        still("no scene yet");
        failed=1;
        hold(HOLD+50);
        if (!rewind) $fatal(1,"no rewind after a fault");
        finish("after a fault");
        rst=1; failed=0; idle(5); rst=0;
        // Anything at random: the checks above must hold, and the shaft never goes further back.
        starts=0;
        for (int k=0;k<60;k++) begin
            confirm();
            wanted=starts+1;
            idle(QUIET+5); button=1; idle(5); button=0;
            if (starts!=wanted && !(interrupted && starts==wanted-1)) $fatal(1,"random start");
            if (starts==wanted) begin
                scan($urandom_range(1,400));
                scene_valid=1;
            end
            repeat($urandom_range(0,4)) begin
                hold($urandom_range(1,2*HOLD));
                idle($urandom_range(0,1500));
                if ($urandom_range(0,5)==0) begin live=0; idle(3); live=1; end
            end
            // As a person would: by hand if the board refuses.
            if (interrupted) begin
                if (!rewind) hold(HOLD+50);          // pressing during a rewind would stop it
                if (rewind) for (int i=0;i<20000 && away;i++) idle(1);
                idle(3);
                if (interrupted || shaft!=0) $fatal(1,"random rewind ended at %0d",shaft);
            end
        end
        $display("PASS rewind: %0d random scans, shaft followed from the coils",starts);
        $finish;
    end
    initial begin
        repeat(3000000) @(posedge clk);
        $fatal(1,"rewind timeout");
    end
endmodule
