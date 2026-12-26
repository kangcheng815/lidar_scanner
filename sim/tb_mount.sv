`timescale 1ns/1ps
// The mechanical mounting convention, checked by hand-made directions, and the
// corrections of angle and beam against tools/board_model.py.
module tb_mount;
    `include "mount.svh"
    bit clk, waiting, clockwise;
    bit rst=1;
    always #5 clk=!clk;
    logic [15:0] theta, distance;
    logic signed [17:0] ca, sa;
    // 0: nothing but the range-dependent angle, 1: the board's values, 2: other values
    wire [15:0] beam [0:2];
    wire [63:0] point [0:2];
    wire idle [0:2], valid [0:2], clipped [0:2], settled [0:2];
    localparam integer ROLLS [0:2] = '{0,ROLL_A,ROLL_B}, RADIALS [0:2] = '{0,RADIAL_A,RADIAL_B};
    localparam integer LATERALS [0:2] = '{0,LATERAL_A,LATERAL_B}, LEANS [0:2] = '{0,LEAN_A,LEAN_B};
    localparam integer CONES [0:2] = '{0,CONE_A,CONE_B};
    for (genvar g=0;g<3;g++) begin : mount
        wire signed [17:0] plane_cos, plane_sin;
        live_mount #(.ROLL(ROLLS[g])) orient (.clk, .waiting(waiting && idle[g]), .theta, .distance, .ca, .sa,
            .clockwise, .settled(settled[g]), .beam(beam[g]), .plane_cos, .plane_sin);
        polar_xyz #(.RADIAL(RADIALS[g]), .LATERAL(LATERALS[g]), .LEAN(LEANS[g]), .CONE(CONES[g])) xyz (
            .clk, .rst, .start(waiting && settled[g]), .consume(!waiting), .theta(beam[g]),
            .distance, .intensity(8'd128), .ca(plane_cos), .sa(plane_sin),
            .idle(idle[g]), .valid(valid[g]), .clipped(clipped[g]), .point(point[g]));
    end

    task automatic measure(input int angle, range);
        wait(idle[0] && idle[1] && idle[2]);
        @(negedge clk);
        theta=angle;
        distance=range;
        waiting=1;
        wait(valid[0] && valid[1] && valid[2]);
        @(negedge clk);
        waiting=0;
        @(negedge clk);
    endtask
    // The sensor reports the direction plus its triangulation error: 5.69 degrees at 1 m.
    task automatic direction(input int angle, x, y, z);
        logic signed [15:0] px, py, pz;
        measure((angle + 569) % 36000,1000);
        {px,py,pz} = point[0][63:16];
        if (clipped[0] || (px-x)*(px-x)>1 || (py-y)*(py-y)>1 || (pz-z)*(pz-z)>1)
            $fatal(1,"wrong XYZ for clockwise=%b theta=%0d: %0d %0d %0d",clockwise,angle,px,py,pz);
    endtask

    integer file, which, side, angle, range, c, s, outside, cases=0;
    logic [47:0] want;
    initial begin
        repeat(3) @(negedge clk);
        rst=0;
        for (int side=0;side<2;side++) begin
            clockwise=side;
            ca=65536;
            sa=0;
            direction(18000,0,0,300);        // floor direction
            direction(0,0,0,2300);           // ceiling direction
            direction(27000,0,-1000,1300);   // right
            direction(9000,0,1000,1300);     // left
            ca=0;
            sa=65536;                        // turntable has moved 90 degrees
            direction(side ? 9000 : 27000,1000,0,1300);
            direction(side ? 27000 : 9000,-1000,0,1300);
        end
        file=$fopen("mount_cases.txt","r");
        if (!file) $fatal(1,"no cases");
        while ($fscanf(file,"%d %d %d %d %d %d %d %h",which,side,angle,range,c,s,outside,want)==8) begin
            clockwise=side;
            ca=c;
            sa=s;
            measure(angle,range);
            if (clipped[which+1]!=outside || (!outside && point[which+1][63:16]!==want))
                $fatal(1,"case %0d: theta %0d range %0d got %h expected %h",cases,angle,range,point[which+1][63:16],want);
            cases++;
        end
        if (cases<10000) $fatal(1,"only %0d cases",cases);
        $display("PASS mount: both motor directions, all six directions, %0d samples against the model",cases);
        $finish;
    end
    initial #100000000 $fatal(1,"mount timeout");
endmodule
