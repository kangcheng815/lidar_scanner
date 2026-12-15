// Milestone 1 top level for the Nexys A7-100T.
//
// Receives LD14P packets at 230400 baud and shows the distance measured near
// 0 deg on the 7-segment display.
//
//   SW[15] = 0  input from the USB-UART (PC running tools/fake_lidar.py)
//   SW[15] = 1  input from PMOD JA pin 1 (real LD14P Tx)
//
//   7-seg digits 4..0  distance near 0 deg, mm (last revolution with a return)
//   7-seg digits 7..5  CRC + range error count (saturates at 999)
//   LED[0]  toggles every 32 good packets (about 10 Hz with a real sensor)
//   LED[1]  sticky: CRC error seen
//   LED[2]  sticky: UART framing error seen
//   LED[3]  sticky: angle range error seen
//   LED[4]  on while good packets keep arriving (within the last 0.25 s)
//   LED[15] echoes SW[15]
//   CPU_RESETN clears everything.
`timescale 1ns / 1ps
module top_m1 (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire [15:0] SW,
    input  wire        UART_TXD_IN,  // from the USB-UART bridge (PC -> FPGA)
    input  wire        LIDAR_TX,     // LD14P Tx, PMOD JA pin 1
    output wire [15:0] LED,
    output wire [7:0]  AN,
    output wire        CA, CB, CC, CD, CE, CF, CG, DP
);
    wire clk = CLK100MHZ;

    // synchronous reset from the active-low button
    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk) rst_sync <= {rst_sync[0], ~CPU_RESETN};
    wire rst = rst_sync[1];

    // switches are slow; one register is enough to avoid using them raw
    reg src_sel = 1'b0;
    always @(posedge clk) src_sel <= SW[15];
    wire rx = src_sel ? LIDAR_TX : UART_TXD_IN;

    wire [7:0] rx_byte;
    wire       rx_valid, rx_ferr;
    uart_rx #(.CLK_HZ(100_000_000), .BAUD(230_400)) u_rx (
        .clk(clk), .rst(rst), .rx(rx),
        .data(rx_byte), .valid(rx_valid), .frame_err(rx_ferr)
    );

    wire        pt_valid, pt_last, pkt_ok, pkt_crc_err, pkt_range_err;
    wire [15:0] pt_angle, pt_dist, speed, timestamp;
    wire [7:0]  pt_int;
    ld14p_parser u_parser (
        .clk(clk), .rst(rst),
        .in_byte(rx_byte), .in_valid(rx_valid),
        .pt_valid(pt_valid), .pt_angle(pt_angle), .pt_dist(pt_dist),
        .pt_intensity(pt_int), .pt_last(pt_last),
        .pkt_ok(pkt_ok), .pkt_crc_err(pkt_crc_err), .pkt_range_err(pkt_range_err),
        .speed(speed), .timestamp(timestamp)
    );

    // first point with a return (distance 0 = none, about 10 % of real points)
    // within +-1 deg of 0 each revolution; re-armed on the far side. A
    // revolution without a return near 0 deg keeps the previous reading.
    reg [15:0] front_dist;
    reg        captured;
    always @(posedge clk) begin
        if (rst) begin
            front_dist <= 0;
            captured   <= 1'b0;
        end else if (pt_valid) begin
            if (pt_angle < 16'd100 || pt_angle >= 16'd35900) begin
                if (!captured && pt_dist != 16'd0) begin
                    front_dist <= pt_dist;
                    captured   <= 1'b1;
                end
            end else if (pt_angle >= 16'd9000 && pt_angle < 16'd27000)
                captured <= 1'b0;
        end
    end

    // counters and status
    reg [15:0] err_cnt;
    reg [4:0]  pkt_div;
    reg        hb, crc_seen, ferr_seen, range_seen;
    reg [24:0] alive_cnt;  // 0.25 s at 100 MHz needs 25 bits
    always @(posedge clk) begin
        if (rst) begin
            err_cnt    <= 0;
            pkt_div    <= 0;
            hb         <= 1'b0;
            crc_seen   <= 1'b0;
            ferr_seen  <= 1'b0;
            range_seen <= 1'b0;
            alive_cnt  <= 0;
        end else begin
            if ((pkt_crc_err || pkt_range_err) && err_cnt < 16'd999)
                err_cnt <= err_cnt + 1'b1;
            if (pkt_crc_err)   crc_seen   <= 1'b1;
            if (pkt_range_err) range_seen <= 1'b1;
            if (rx_ferr)       ferr_seen  <= 1'b1;
            if (pkt_ok) begin
                pkt_div   <= pkt_div + 1'b1;
                if (pkt_div == 5'd31) hb <= ~hb;
                alive_cnt <= 25'd25_000_000;
            end else if (alive_cnt != 0)
                alive_cnt <= alive_cnt - 1'b1;
        end
    end

    assign LED = {src_sel, 10'd0, (alive_cnt != 0), range_seen, ferr_seen, crc_seen, hb};

    wire [19:0] dist_bcd, err_bcd;
    bin2bcd16 u_bcd_d (.bin(front_dist), .bcd(dist_bcd));
    bin2bcd16 u_bcd_e (.bin(err_cnt),    .bcd(err_bcd));

    wire [6:0] seg;
    seg7_driver u_seg (
        .clk(clk),
        .digits({err_bcd[11:0], dist_bcd}),
        .dp_mask(8'b0010_0000),  // dot after the error count
        .an(AN), .seg(seg), .dp(DP)
    );
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
endmodule
