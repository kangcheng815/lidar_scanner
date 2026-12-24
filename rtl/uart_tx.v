// 8N1 UART transmitter.
// Load a byte with start = 1 while busy = 0; tx then sends the start bit, eight
// data bits LSB first and one stop bit, and busy stays high until the stop bit
// has been on the line for a full bit time. tx idles high.
`timescale 1ns / 1ps
module uart_tx #(
    parameter CLK_HZ = 100_000_000,
    parameter BAUD   = 230_400
) (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] data,
    input  wire       start,
    output wire       busy,
    output reg        tx = 1'b1
);
    localparam integer DIV = (CLK_HZ + BAUD / 2) / BAUD;  // clocks per bit
    localparam integer CW  = $clog2(DIV + 1);

    reg [8:0]    shreg;   // {data, start bit}; shifted out LSB first
    reg [3:0]    left;    // bits still to send after the current one, 0 = idle
    reg [CW-1:0] cnt;
    reg          active = 1'b0;

    assign busy = active;

    always @(posedge clk) begin
        if (rst) begin
            active <= 1'b0;
            tx     <= 1'b1;
            cnt    <= 0;
            left   <= 0;
        end else if (!active) begin
            tx <= 1'b1;
            if (start) begin
                active <= 1'b1;
                shreg  <= {data, 1'b0};
                tx     <= 1'b0;            // start bit
                left   <= 4'd9;            // 8 data bits + stop bit
                cnt    <= DIV - 1;
            end
        end else if (cnt != 0)
            cnt <= cnt - 1'b1;
        else if (left != 0) begin
            shreg <= {1'b1, shreg[8:1]};   // ones shift in: the last bit out is the stop bit
            tx    <= shreg[1];
            left  <= left - 1'b1;
            cnt   <= DIV - 1;
        end else
            active <= 1'b0;                // stop bit has lasted one bit time
    end
endmodule
