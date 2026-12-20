// One clock domain. A plane's pose stays locked until this FIFO drains.
`timescale 1ns/1ps
module sample_fifo (
    input logic clk, rst, push, pop,
    input logic [39:0] din,
    output logic [39:0] dout,
    output logic empty, full
);
    logic [39:0] ram [0:63];
    logic [6:0] rd, wr;
    assign empty = rd == wr;
    assign full = (rd ^ wr) == 7'h40;
    assign dout = ram[rd[5:0]];
    always_ff @(posedge clk) begin
        if (rst) begin
            rd <= 0;
            wr <= 0;
        end else begin
            if (push && !full) begin
                ram[wr[5:0]] <= din;
                wr <= wr + 1'b1;
            end
            if (pop && !empty) rd <= rd + 1'b1;
        end
    end
endmodule
