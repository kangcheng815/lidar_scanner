// Half-step driver for a 28BYJ-48 through a ULN2003 board.
//
// pos is the shaft position in half-steps, 0..SPR-1, counted from wherever the
// shaft was at reset (or at the last zero). There is no limit switch yet, so
// the position is only as good as "no step was missed".
//
//   go        move to target by the shorter way round
//   rev       one full turn forward (SPR half-steps), to calibrate SPR
//   jog_fwd / jog_rev   step while held; cancels a move in progress
//   zero      take the current shaft position as 0
//   rewind    level, only with MAX_POS: step back to 0 while held. Then TAKE_UP steps
//             further and forward again, so that the gears have no slack left for the
//             next forward run. Dropping it pauses, raising it again resumes. `away`
//             stays 1 from the first step after zero until this is complete
//   en = 0    all coils off (no holding torque, no heat) and any move dropped
//
// speed selects the half-step rate: 100, 250, 500, 800 Hz. The 28BYJ-48 does
// about 4076 half-steps per output turn (gear 63.68:1), so 800 Hz is ~12 rpm.
`timescale 1ns / 1ps
module stepper_ctrl #(
    parameter CLK_HZ = 100_000_000,
    parameter SPR    = 4096,         // half-steps per output turn
    parameter FORWARD_ONLY = 0,
    parameter MAX_POS = 0,           // nonzero: linear travel [0,MAX_POS], no wrap
    parameter TAKE_UP = 64           // half-steps beyond 0 at the end of a rewind
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    input  wire [1:0]  speed,
    input  wire        jog_fwd,
    input  wire        jog_rev,
    input  wire        go,
    input  wire [15:0] target,       // 0..SPR-1
    input  wire        rev,
    input  wire        zero,
    input  wire        rewind,
    output reg  [3:0]  coil,         // {IN4, IN3, IN2, IN1}
    output reg  [15:0] pos,
    output wire        moving,
    output reg         away
);
    reg [31:0] period;
    always @* case (speed)
        2'd0: period = CLK_HZ / 100;
        2'd1: period = CLK_HZ / 250;
        2'd2: period = CLK_HZ / 500;
        default: period = CLK_HZ / 800;
    endcase

    reg [15:0] left = 0;   // half-steps still to go for go / rev
    reg        dir  = 1'b1; // 1 = forward (pos counts up)
    reg [2:0]  phase = 0;
    reg [31:0] div  = 0;

    wire jog      = (MAX_POS == 0) && (jog_fwd ^ jog_rev);
    wire in_bounds = MAX_POS == 0 || (dir ? pos < MAX_POS : pos != 0);
    wire want     = en && in_bounds && (jog || left != 0);
    wire step_dir = jog ? jog_fwd : dir;
    // Steps behind 0, and whether they are being made good. pos stays 0 meanwhile.
    reg [15:0] behind = 0;
    reg        returning = 0;
    wire back = MAX_POS != 0 && rewind;
    assign moving = back ? en && away : want;

    // distance forward from pos to target, 0..SPR-1
    wire [16:0] fwd_dist = (target >= pos) ? target - pos : target + SPR - pos;

    always @(posedge clk) begin
        if (rst) begin
            pos  <= 0;
            left <= 0;
            dir  <= 1'b1;
            div  <= 0;
            away <= 0;
            behind <= 0;
            returning <= 0;
        end else if (zero) begin
            pos  <= 0;
            left <= 0;
            away <= 0;
            behind <= 0;
            returning <= 0;
        end else if (!en) begin
            left <= 0;
            div  <= 0;
        end else if (back) begin
            left <= 0;
            if (!away) div <= 0;
            else if (div < period - 1) div <= div + 1'b1;
            else begin
                div <= 0;
                if (!returning) begin
                    if (pos == 0 && behind == TAKE_UP) returning <= 1;
                    else begin
                        phase <= phase - 1'b1;
                        if (pos != 0) pos <= pos - 1'b1;
                        else behind <= behind + 1'b1;
                    end
                end else if (behind != 0) begin
                    phase  <= phase + 1'b1;
                    behind <= behind - 1'b1;
                end else begin
                    returning <= 0;
                    away <= 0;
                end
            end
        end else if (go && !jog) begin
            if (MAX_POS != 0) begin
                // Absolute bounded positions. Never take a shortcut through 360.
                dir <= target >= pos;
                if (target > MAX_POS || (FORWARD_ONLY && target < pos)) left <= 0;
                else left <= target >= pos ? target - pos : pos - target;
            end else if (fwd_dist > SPR / 2) begin
                dir  <= 1'b0;
                left <= SPR - fwd_dist;
            end else begin
                dir  <= 1'b1;
                left <= fwd_dist;
            end
        end else if (MAX_POS == 0 && rev && !jog) begin
            dir  <= 1'b1;
            left <= SPR;
        end else if (want) begin
            if (jog) left <= 16'd0;
            if (div >= period - 1) begin
                div <= 0;
                away <= 1;
                if (step_dir) begin
                    phase <= phase + 1'b1;
                    pos   <= (pos == SPR - 1) ? 16'd0 : pos + 1'b1;
                end else begin
                    phase <= phase - 1'b1;
                    pos   <= (pos == 0) ? SPR - 1 : pos - 1'b1;
                end
                if (!jog) left <= left - 1'b1;
            end else
                div <= div + 1'b1;
        end else
            div <= 0;
    end

    // half-step table, IN1 first: A, AB, B, BC, C, CD, D, DA
    always @(posedge clk) begin
        if (!en) coil <= 4'b0000;
        else case (phase)
            3'd0: coil <= 4'b0001;
            3'd1: coil <= 4'b0011;
            3'd2: coil <= 4'b0010;
            3'd3: coil <= 4'b0110;
            3'd4: coil <= 4'b0100;
            3'd5: coil <= 4'b1100;
            3'd6: coil <= 4'b1000;
            default: coil <= 4'b1001;
        endcase
    end
endmodule
