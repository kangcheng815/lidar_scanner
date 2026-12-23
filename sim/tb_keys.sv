`timescale 1ns/1ps
module tb_keys;
    bit clk, rst=1, ps2_clk=1, ps2_data=1;
    logic [5:0] displayed_yaw=0;
    wire [5:0] yaw, pitch;
    always #5 clk=!clk;
    look_keys #(.CLK_HZ(100000)) dut (.*);

    task automatic send(input logic [7:0] code, input bit corrupt=0);
        logic [10:0] frame;
        frame={1'b1,(~^code)^corrupt,code,1'b0};
        for (int i=0;i<11;i++) begin
            ps2_data=frame[i];
            repeat(12) @(negedge clk);
            ps2_clk=0;
            repeat(15) @(negedge clk);
            ps2_clk=1;
            repeat(15) @(negedge clk);
        end
    endtask
    task automatic arrow(input logic [7:0] code);
        send(8'he0);
        send(code);
    endtask
    task automatic check(input int heading, tilt);
        if (yaw !== heading[5:0] || pitch !== tilt[5:0])
            $fatal(1,"view %d,%d expected %d,%d",yaw,pitch,heading,tilt);
    endtask
    initial begin
        repeat(10) @(negedge clk);
        rst=0;
        arrow(8'h74);
        check(63,0);
        send(8'he0); send(8'hf0); send(8'h74);
        check(63,0);
        repeat(3) arrow(8'h6b);
        check(2,0);
        repeat(15) arrow(8'h75);
        check(2,12);
        repeat(26) arrow(8'h72);
        check(2,-12);
        displayed_yaw=1;
        send(8'h2b);
        send(8'h32);
        check(33,0);
        send(8'h29);
        check(1,0);
        send(8'h32,1);
        send(8'he0);
        repeat(2100) @(negedge clk);
        send(8'h74);
        check(1,0);
        $display("PASS keys: arrows, wrap, pitch limits, release, F, B, space, parity, timeout");
        $finish;
    end
endmodule
