`timescale 1ns/1ps
// Emit one little-endian 64-bit record as eight consecutive 8N1 bytes.
module point_tx #(parameter integer DIV=353) (
    input logic clk, rst, valid,
    input logic [63:0] data,
    output logic ready, tx
);
    logic [79:0] bits;
    logic [6:0] left;
    logic [15:0] timer;
    assign ready = left == 0;
    assign tx = ready || bits[0];
    always_ff @(posedge clk) begin
        if (rst) left <= 0;
        else if (ready) begin
            if (valid) begin
                for (int i=0; i<8; i++)
                    bits[10*i +: 10] <= {1'b1,data[8*i +: 8],1'b0};
                left <= 80;
                timer <= DIV-1;
            end
        end else if (timer == 0) begin
            bits <= {1'b1,bits[79:1]};
            left <= left-1'b1;
            timer <= DIV-1;
        end else timer <= timer-1'b1;
    end
endmodule
