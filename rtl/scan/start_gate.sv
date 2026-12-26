`timescale 1ns/1ps
// Every run drives the turntable another 200 degrees forward, and the board cannot
// sense where it stands. Each start therefore needs a fresh confirmation that
// turntable and cables are back at the start mark: SW1 (`rewound`) must go from
// 0 to 1 after reset, and again after every finished scan. A switch left up, or
// moved while a scan is running (started, no scene yet), confirms nothing.
//
// One pulse per press. A button held across reset, or pressed without valid LiDAR
// traffic, does nothing until released for HOLD clocks, which also hides bounce.
// `blocked`: the first scan has no ceiling height, or the memory holds enough scans.
// `rewinding`: the motor runs back or was stopped on the way. Nothing starts, and a
// confirmation given before or meanwhile is void.
// `clockwise` follows the direction switch until the first start, then stays:
// both scans must be taken with the same direction.
module start_gate #(parameter integer HOLD=812500) (
    input logic clk, rst, button, live, rewound, scene_valid, blocked, rewinding, direction,
    output logic trigger, clockwise
);
    logic [$clog2(HOLD+1)-1:0] low;
    logic lowered, started;
    wire released = low == HOLD;
    assign trigger = released && button && live && lowered && rewound && !blocked && !rewinding;
    always_ff @(posedge clk) begin
        if (rst) begin
            low <= 0;
            lowered <= 0;
            started <= 0;
        end else begin
            if (button) low <= 0;
            else if (!released) low <= low + 1'b1;
            if (trigger || rewinding || (started && !scene_valid)) lowered <= 0;
            else if (!rewound) lowered <= 1;
            if (trigger) started <= 1;
        end
        if (rst || (!started && !trigger)) clockwise <= direction;
    end
endmodule
