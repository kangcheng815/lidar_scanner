`timescale 1ns/1ps
// Full-size synthetic point stream, including the second half of the DDR buffer.
// 16 clocks per modelled read, not a timing model of the physical DDR controller.
module tb_detail;
    localparam integer N=267467;
    bit clk, pixel_clk, rst=1;
    always #5 clk=!clk;
    always #16.25 pixel_clk=!pixel_clk;
    logic [63:0] points [0:N-1];
    logic [11:0] expected [0:76799];
    wire ready, frame_start, rendered;
    bit sending;
    integer i=0, gap=0, cycles=0;
    wire valid = sending && gap==0;
    scene_vga #(.LIVE(1)) video (
        .clk, .pixel_clk, .rst, .scene_valid(!rst), .grayscale(1'b0), .small_dots(1'b0),
        .yaw(6'd0), .pitch(6'd61), .displayed_yaw(),
        .frame_start, .ready, .valid, .last(i==N-1), .data(points[i]),
        .rendered, .current(), .red(), .green(), .blue(), .hs(), .vs());
    always @(posedge clk) begin
        cycles <= cycles + 1;
        if (frame_start) begin
            sending <= 1;
            gap <= 16;
        end else if (gap!=0) gap <= gap-1;
        else if (valid && ready) begin
            i <= i+1;
            gap <= 16;
            if (i==N-1) sending <= 0;
        end
    end
    initial begin
        $readmemh("points.hex",points);
        $readmemh("reference.hex",expected);
        repeat(10) @(negedge clk);
        rst=0;
        wait(rendered && video.show);
        if (i != N) $fatal(1,"stream ended early");
        for (int k=0;k<76800;k++)
            if (video.front[k] !== expected[k])
                $fatal(1,"pixel %d got %h expected %h",k,video.front[k],expected[k]);
        $display("PASS detail: %d points, 76800 pixels, %d UI cycles",i,cycles);
        $finish;
    end
    initial #300000000 $fatal(1,"timeout");
endmodule
