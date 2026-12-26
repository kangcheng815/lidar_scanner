`timescale 1ns/1ps
// Turntable interlock: which presses may start the motor.
module tb_gate;
    localparam HOLD=10;
    bit clk, rst=1, button, live=1, rewound, scene_valid, blocked, rewinding, direction=1;
    wire trigger, clockwise;
    integer starts=0;
    always #5 clk=!clk;
    always @(posedge clk) if (trigger) starts++;
    start_gate #(.HOLD(HOLD)) dut (.*);
    task automatic idle(input int n);
        repeat(n) @(negedge clk);
    endtask
    task automatic press(input int want, input string what);
        idle(HOLD+5);
        button=1; idle(5);
        button=0; idle(3);
        // Contact bounce on release.
        button=1; idle(2);
        button=0; idle(HOLD+5);
        if (starts!=want) $fatal(1,"%s: %0d starts, expected %0d",what,starts,want);
    endtask
    task automatic confirm;
        rewound=0; idle(5);
        rewound=1; idle(5);
    endtask
    task automatic reset;
        rst=1; scene_valid=0; idle(5);
        rst=0;
    endtask
    initial begin
        rewound=1;
        idle(5);
        reset();
        press(0,"SW1 left up across reset");
        rewound=0;
        press(0,"SW1 down");
        rewound=1;
        live=0;
        press(0,"no LiDAR");
        live=1;
        press(1,"first scan");
        if (!clockwise) $fatal(1,"direction lost");
        confirm();
        press(1,"SW1 moved during the scan");
        scene_valid=1;
        press(1,"SW1 moved during the scan, pressed after it");
        direction=0;
        idle(5);
        if (!clockwise) $fatal(1,"direction changed between scans");
        press(1,"SW1 left up after a scan");
        blocked=1;
        confirm();
        press(1,"first scan without ceiling");
        blocked=0;
        press(2,"second scan");
        confirm();              // last frame still on its way out
        scene_valid=0;
        idle(5);
        scene_valid=1;
        press(2,"SW1 moved before the scene was withdrawn");
        confirm();
        rewinding=1;
        press(2,"start while rewinding");
        rewinding=0;
        press(2,"SW1 moved before the rewind");
        // Button down first, SW1 raised afterwards.
        rewound=0;
        idle(HOLD+5);
        button=1; idle(5);
        rewound=1; idle(5);
        button=0; idle(HOLD+5);
        if (starts!=2) $fatal(1,"SW1 acted as a start button");
        press(3,"second scan again");
        confirm();
        reset();
        press(3,"reset does not count as rewound");
        idle(5);
        if (clockwise) $fatal(1,"direction not read again after reset");
        // Held across reset.
        rewound=0;
        button=1;
        reset();
        idle(5);
        rewound=1;
        idle(HOLD+5);
        if (starts!=3) $fatal(1,"held button started a scan");
        button=0;
        press(4,"start after reset");
        $display("PASS gate: every start needs a fresh SW1 confirmation");
        $finish;
    end
endmodule
