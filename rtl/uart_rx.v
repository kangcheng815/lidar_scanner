// 8N1 UART receiver.
// Samples the middle of each bit; a 2-FF synchronizer protects against
// metastability on the asynchronous rx pin.
// valid pulses for one clock with the received byte; frame_err pulses instead
// when the stop bit is low.
`timescale 1ns / 1ps
module uart_rx #(
    parameter CLK_HZ = 100_000_000,
    parameter BAUD   = 230_400
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       rx,
    output reg  [7:0] data,
    output reg        valid,
    output reg        frame_err
);
    localparam integer DIV  = (CLK_HZ + BAUD / 2) / BAUD;  // clocks per bit
    localparam integer HALF = DIV / 2;
    localparam integer CW   = $clog2(DIV + 1);

    reg rx_s1 = 1'b1, rx_s2 = 1'b1;
    always @(posedge clk) begin
        rx_s1 <= rx;
        rx_s2 <= rx_s1;
    end

    localparam S_IDLE = 2'd0, S_START = 2'd1, S_DATA = 2'd2, S_STOP = 2'd3;
    reg [1:0]    state;
    reg [CW-1:0] cnt;
    reg [2:0]    bitn;
    reg [7:0]    shreg;

    always @(posedge clk) begin
        valid     <= 1'b0;
        frame_err <= 1'b0;
        if (rst) begin
            state <= S_IDLE;
            cnt   <= 0;
            bitn  <= 0;
        end else begin
            case (state)
            S_IDLE:
                if (!rx_s2) begin          // falling edge: start bit begins
                    state <= S_START;
                    cnt   <= HALF - 1;
                end
            S_START:
                if (cnt == 0) begin
                    if (!rx_s2) begin      // still low at mid-bit: real start bit
                        state <= S_DATA;
                        cnt   <= DIV - 1;
                        bitn  <= 0;
                    end else
                        state <= S_IDLE;   // glitch
                end else
                    cnt <= cnt - 1'b1;
            S_DATA:
                if (cnt == 0) begin
                    shreg <= {rx_s2, shreg[7:1]};  // LSB first
                    cnt   <= DIV - 1;
                    if (bitn == 3'd7)
                        state <= S_STOP;
                    bitn <= bitn + 1'b1;
                end else
                    cnt <= cnt - 1'b1;
            S_STOP:
                if (cnt == 0) begin
                    state <= S_IDLE;
                    if (rx_s2) begin
                        data  <= shreg;
                        valid <= 1'b1;
                    end else
                        frame_err <= 1'b1;
                end else
                    cnt <= cnt - 1'b1;
            endcase
        end
    end
endmodule
