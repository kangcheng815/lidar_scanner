`timescale 1ns/1ps
// At the start, +X points out of the circular turret, +Y left, +Z up.
// Double tabs (LD14P zero) point up, the single tab points down. Viewed from the turret, angle increases clockwise.
// The initial scan plane is YZ. Rotate the plane basis 90 degrees from
// the motor's heading, then use polar_xyz's positive-down angle convention.
// Two corrections are subtracted from the sensor's angle:
//   ROLL    the sensor sits rolled in its bracket (centidegrees, either sign)
//   table   the LD14P triangulates, so its angle is off by an amount that depends
//           on range: 4.6 degrees at 0.5 m, 6.8 far away (tools/gen_shift_table.py)
// `beam` belongs to theta and distance once `settled` rises; hold them until then.
module live_mount #(parameter integer ROLL=0, parameter SHIFT_FILE="ld14p_shift.mem") (
    input wire clk, waiting,             // waiting: a sample is offered and may be taken
    input wire [15:0] theta, distance,
    input wire signed [17:0] ca, sa,
    input wire clockwise,
    output wire settled,
    output logic [15:0] beam,
    output wire signed [17:0] plane_cos, plane_sin
);
    localparam integer TURN = ((27000 - ROLL) % 36000 + 36000) % 36000;
    (* rom_style="block" *) logic [9:0] shifts [0:4095];
    initial $readmemh(SHIFT_FILE, shifts);
    // Below 2048 mm by the millimetre, above by 16 mm.
    wire [11:0] entry = |distance[15:11] ? {1'b1, distance[15] ? 11'h7ff : distance[14:4]}
                                         : {1'b0, distance[10:0]};
    logic [9:0] shift;
    logic [16:0] sum;
    logic [1:0] age;
    assign settled = waiting && age == 3;
    always_ff @(posedge clk) begin
        shift <= shifts[entry];
        sum <= 17'(theta) + 17'(TURN + 36000) - 17'(shift);
        beam <= sum >= 17'd72000 ? 16'(sum - 17'd72000) :
                sum >= 17'd36000 ? 16'(sum - 17'd36000) : sum[15:0];
        if (!waiting || settled) age <= 0;
        else age <= age + 1'b1;
    end
    assign plane_cos = clockwise ? sa : -sa;
    assign plane_sin = ca;
endmodule
