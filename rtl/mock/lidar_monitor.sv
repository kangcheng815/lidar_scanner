`timescale 1ns/1ps
// Independent presence check. Only verified JD1 measurement packets refresh it.
module lidar_monitor #(parameter integer CLK_HZ=81250000) (
    input wire clk, rst, rx,
    output wire live
);
    wire [7:0] octet;
    wire received, good;
    uart_rx #(.CLK_HZ(CLK_HZ)) uart (
        .clk, .rst, .rx, .data(octet), .valid(received), .frame_err());
    ld14p_parser parser (
        .clk, .rst, .in_byte(octet), .in_valid(received), .pkt_ok(good),
        .pt_valid(), .pt_angle(), .pt_dist(), .pt_intensity(), .pt_last(),
        .pkt_crc_err(), .pkt_range_err(), .speed(), .timestamp());
    logic [31:0] remaining;
    always_ff @(posedge clk)
        if (rst) remaining <= 0;
        else if (good) remaining <= CLK_HZ/4;
        else if (live) remaining <= remaining-1'b1;
    assign live = remaining != 0;
endmodule
