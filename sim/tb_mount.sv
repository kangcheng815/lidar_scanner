`timescale 1ns/1ps
// Check the mechanical mounting convention independently of the replay model.
module tb_mount;
    bit clk, start, clockwise;
    bit rst=1;
    always #5 clk=!clk;
    logic [15:0] theta;
    logic signed [17:0] ca, sa;
    wire [15:0] beam;
    wire [63:0] point;
    wire idle, valid, clipped;
    wire signed [17:0] plane_cos, plane_sin;
    live_mount orient (.theta, .ca, .sa, .clockwise, .beam, .plane_cos, .plane_sin);
    polar_xyz xyz (
        .clk, .rst, .start, .consume(1'b1), .theta(beam),
        .distance(16'd1000), .intensity(8'd128), .ca(plane_cos), .sa(plane_sin),
        .idle, .valid, .clipped, .point);

    task automatic check_point(input int angle, x, y, z);
        wait(idle);
        @(negedge clk);
        theta=angle;
        start=1;
        @(negedge clk);
        start=0;
        wait(valid);
        if (clipped || point[63:16] !== {x[15:0],y[15:0],z[15:0]})
            $fatal(1,"wrong XYZ for clockwise=%b theta=%d: %h",clockwise,theta,point);
    endtask

    initial begin
        for (int side=0;side<2;side++) begin
            clockwise=side;
            for (int t=0;t<36000;t++) begin
                theta=t;
                #1;
                if (beam !== (27000 + t) % 36000)
                    $fatal(1,"bad rotation at %d",t);
            end
            rst=0;
            ca=65536;
            sa=0;
            check_point(18000,0,0,300);          // floor direction
            check_point(0,0,0,2300);     // ceiling direction
            check_point(27000,0,-1000,1300);   // right
            check_point(9000,0,1000,1300);   // left
            ca=0;
            sa=65536;                          // turntable has moved 90 degrees
            check_point(side ? 9000 : 27000,1000,0,1300);
            check_point(side ? 27000 : 9000,-1000,0,1300);
        end
        $display("PASS mount: both motor directions, 72000 angles, all six directions");
        $finish;
    end
    initial #100000 $fatal(1,"mount timeout");
endmodule
