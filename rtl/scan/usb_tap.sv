// Repeat the LiDAR's serial bytes to the PC and insert a five-byte marker
// between packets whenever the scan state changes, so that a recording can be
// split into stations (tools/scan_log.py):
//   A5, {1,clockwise,active,scene_valid,fault}, {1,plane[13:7]}, {1,plane[6:0]},
//   {1, XOR of the three 7-bit fields}
// plane[11:0] is the turntable station, {plane[12],plane[13]} the scan number, 0 to 3.
// No marker byte equals the 0x54 packet header, so LD14P parsers skip markers.
// The scan itself listens to the LiDAR directly and never depends on this path.
`timescale 1ns/1ps
module usb_tap #(parameter integer CLK_HZ=81250000, BAUD=230400) (
    input logic clk, rst, rx,
    input logic clockwise, active, scene_valid,
    input logic [3:0] fault,
    input logic [13:0] plane,
    output logic tx
);
    localparam integer DIV = (CLK_HZ + BAUD/2) / BAUD;
    wire [7:0] byte_in;
    wire byte_valid, framing;
    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) uart (
        .clk, .rst, .rx, .data(byte_in), .valid(byte_valid), .frame_err(framing));

    logic [7:0] fifo [0:63];
    logic [5:0] wr, rd;
    // Bytes of one packet arrive back to back. Two silent byte times mean a gap.
    logic [15:0] silence;
    wire gap = silence == 20*DIV;

    wire [20:0] status = {clockwise,active,scene_valid,fault,plane};
    logic [20:0] sent;
    logic [39:0] marker;
    logic [2:0] marker_left;
    logic [9:0] bits;
    logic [3:0] left;
    logic [15:0] timer;
    assign tx = left == 0 || bits[0];

    always_ff @(posedge clk) begin
        if (byte_valid) fifo[wr] <= byte_in;
        if (rst) begin
            wr <= 0;
            rd <= 0;
            silence <= 0;
            sent <= 0;
            marker_left <= 0;
            left <= 0;
        end else begin
            if (byte_valid) wr <= wr + 1'b1;
            if (byte_valid || framing) silence <= 0;
            else if (!gap) silence <= silence + 1'b1;

            if (left != 0) begin
                if (timer == 0) begin
                    bits <= {1'b1,bits[9:1]};
                    left <= left - 1'b1;
                    timer <= DIV-1;
                end else timer <= timer - 1'b1;
            end else if (marker_left != 0) begin
                bits <= {1'b1,marker[39:32],1'b0};
                marker <= marker << 8;
                marker_left <= marker_left - 1'b1;
                left <= 10;
                timer <= DIV-1;
            end else if (wr != rd) begin
                bits <= {1'b1,fifo[rd],1'b0};
                rd <= rd + 1'b1;
                left <= 10;
                timer <= DIV-1;
            end else if (gap && status != sent) begin
                sent <= status;
                marker <= {8'ha5, 1'b1,status[20:14], 1'b1,status[13:7], 1'b1,status[6:0],
                           1'b1,status[20:14]^status[13:7]^status[6:0]};
                marker_left <= 5;
            end
        end
    end
endmodule
