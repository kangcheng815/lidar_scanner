`timescale 1ns/1ps
// At the start, +X points out of the circular turret, +Y left, +Z up.
// Double tabs (LD14P zero) point up, the single tab points down. Viewed from the turret, angle increases clockwise.
// The initial scan plane is YZ. Rotate the plane basis 90 degrees from
// the motor's heading, then use polar_xyz's positive-down angle convention.
module live_mount (
    input wire [15:0] theta,
    input wire signed [17:0] ca, sa,
    input wire clockwise,
    output wire [15:0] beam,
    output wire signed [17:0] plane_cos, plane_sin
);
    assign beam = theta >= 16'd9000 ? theta - 16'd9000 : theta + 16'd27000;
    assign plane_cos = clockwise ? sa : -sa;
    assign plane_sin = ca;
endmodule
