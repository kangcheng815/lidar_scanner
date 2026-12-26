`timescale 1ns/1ps
// Hold BTND for HOLD clocks to drive the turntable back to where the latest scan
// started. Pressing BTND again, or BTNC, stops it; holding BTND again resumes.
//
// The board only counts its own steps, so it refuses whenever the count may no
// longer describe the turntable: `known` is lost when the LiDAR falls silent,
// because LiDAR and motor share the external 5 V. Whoever cut it may have turned
// the shaft by hand, and rewinding once more would wind the cables the other way.
//
// Works after a finished scan and after a fault, never during a scan or while the
// board still calculates. `interrupted`: stopped half way, no scan may start.
//
// `showing`: from the first rewind until the next scan, `remaining` is the way still to
// go in steps of two degrees. It is 0 only when the turntable is back, so that a rewind
// that broke off can be told from a finished one.
module rewind_gate #(parameter integer HOLD=81250000, QUIET=812500) (
    input logic clk, rst, button, stop, live,
    input logic start,                       // a scan was triggered
    input logic scene_valid, failed,
    input logic active,                      // a scan is capturing
    input logic away,                        // the motor is not back at its start
    input logic [15:0] pos,                  // half-steps from there, 0..2275
    output logic rewind, interrupted, showing,
    output logic [6:0] remaining
);
    logic [$clog2(HOLD+1)-1:0] held;
    logic [$clog2(QUIET+1)-1:0] low;
    logic known, fresh, starting, armed;
    logic [21:0] scaled;
    wire released = low == QUIET;
    wire idle = failed || (scene_valid && !starting);
    wire allowed = idle && live && known && away && !stop;
    always_ff @(posedge clk) begin
        if (rst) begin
            held <= 0;
            low <= 0;
            known <= 0;
            fresh <= 0;
            showing <= 0;
            starting <= 0;
            armed <= 0;
            rewind <= 0;
            interrupted <= 0;
        end else begin
            if (button) low <= 0;
            else if (!released) low <= low + 1'b1;

            // A new scan counts from its own start, that is once the old count is cleared.
            if (!live || start) known <= 0;
            else if (fresh && !away) known <= 1;
            if (!live || (fresh && !away && !start)) fresh <= 0;
            else if (start) fresh <= 1;
            // The old scene stays valid until its last frame is drawn.
            if (start) starting <= 1;
            else if (!scene_valid) starting <= 0;

            // A press counts only if it began while the board was idle.
            if (!idle) armed <= 0;
            else if (released && !button) armed <= 1;
            else if (button && (rewind || held == HOLD)) armed <= 0;

            if (!button || !armed || rewind) held <= 0;
            else if (held != HOLD) held <= held + 1'b1;

            if (rewind) rewind <= allowed && !(button && armed);
            else rewind <= allowed && armed && button && held == HOLD;

            if (!away || !known || start) interrupted <= 0;
            else if (rewind) interrupted <= 1;

            if (rewind) showing <= 1;
            else if (active) showing <= 0;
        end
        scaled <= pos*6'd45 + 22'd1023;      // 2275 half-steps are 100 units
        remaining <= !away ? 7'd0 : pos == 0 ? 7'd1 : scaled[16:10];
    end
endmodule
