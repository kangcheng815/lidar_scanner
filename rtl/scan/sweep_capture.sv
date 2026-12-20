// Accept [first angle, first angle + 360 degrees), including zero returns
// in the angle accumulator but excluding them from the range FIFO.
`timescale 1ns/1ps
module sweep_capture #(parameter integer MAX_GAP = 200) (
    input logic clk, active, valid,
    input logic [15:0] theta, distance,
    output logic take, complete, gap
);
    logic started;
    logic [15:0] prev_angle, swept;
    wire [16:0] delta = theta >= prev_angle ? theta - prev_angle :
                        17'd36000 + theta - prev_angle;
    wire [16:0] total = swept + delta;

    assign gap = active && valid && started && delta > MAX_GAP;
    assign complete = active && valid && started && !gap && total >= 36000;
    assign take = active && valid && !gap && !complete && distance != 0;

    always_ff @(posedge clk) begin
        if (!active) begin
            started <= 0;
            swept <= 0;
            prev_angle <= 0;
        end else if (valid) begin
            started <= 1;
            prev_angle <= theta;
            if (started) swept <= total[15:0];
        end
    end
endmodule
