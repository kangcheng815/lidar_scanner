// UART line diagnostic for the LD14P link on the Nexys A7.
// Same ports and pins as top_m1 (constr/nexys_a7_m1.xdc), same source switch:
//   SW[15] = 0  USB-UART (PC running tools/fake_lidar.py)
//   SW[15] = 1  PMOD JA pin 1 (real LD14P Tx)
//
// Every second the counters below are latched and shown; they are rates, not
// totals, so a single glitch at power-up does not stay on screen.
//
//   SW[1:0] = 00  digits 7..5  framing errors per second (saturates at 999)
//                 digits 4..0  good bytes per second (LD14P: about 15,700)
//   SW[1:0] = 01  digits 7..5  good packets per second (LD14P: about 333)
//                 digits 4..0  shortest LOW pulse in clocks (1 bit at 230400 = 434)
//   SW[1:0] = 10  digits 7..5  CRC errors per second
//                 digits 4..0  shortest HIGH pulse in clocks (1 bit = 434)
//   SW[1:0] = 11  digits 4..0  framing errors since reset (saturates at 65535)
//
// A shortest pulse far below 434 means glitches or noise on the line; about
// 434 means clean bits; a clearly different value means a different baud
// rate (clocks = 100e6 / baud). 65535 means no edge of that kind was seen.
//
//   LED[0]  toggles every 32 good packets     LED[4]  good packets in the last 0.25 s
//   LED[1]  CRC error in the last second      LED[5]  live line level (dim = toggling)
//   LED[2]  framing error in the last second  LED[15] echoes SW[15]
//   CPU_RESETN clears everything.
`timescale 1ns / 1ps
module top_diag (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire [15:0] SW,
    input  wire        UART_TXD_IN,
    input  wire        LIDAR_TX,
    output wire [15:0] LED,
    output wire [7:0]  AN,
    output wire        CA, CB, CC, CD, CE, CF, CG, DP
);
    wire clk = CLK100MHZ;

    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk) rst_sync <= {rst_sync[0], ~CPU_RESETN};
    wire rst = rst_sync[1];

    reg       src_sel = 1'b0;
    reg [1:0] mode    = 2'b00;
    always @(posedge clk) begin
        src_sel <= SW[15];
        mode    <= SW[1:0];
    end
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

    // own synchronizer for the pulse-width meter (uart_rx keeps its own)
    reg rx_s1 = 1'b1, rx_s2 = 1'b1, rx_prev = 1'b1;
    always @(posedge clk) begin
        rx_s1   <= rx;
        rx_s2   <= rx_s1;
        rx_prev <= rx_s2;
    end

    // 1-second window
    reg [26:0] sec_cnt = 0;
    wire sec_tick = (sec_cnt == 27'd99_999_999);
    always @(posedge clk)
        sec_cnt <= (rst || sec_tick) ? 27'd0 : sec_cnt + 1'b1;

    // accumulators for the current second and latched values for display
    reg [15:0] width, min_low, min_high;
    reg [15:0] acc_bytes, acc_ferr, acc_pkt, acc_crc;
    reg [15:0] shw_bytes, shw_ferr, shw_pkt, shw_crc, shw_low, shw_high;
    reg [15:0] tot_ferr;
    reg [4:0]  pkt_div;
    reg        hb;
    reg [24:0] alive_cnt;

    always @(posedge clk) begin
        if (rst) begin
            width     <= 0;
            min_low   <= 16'hFFFF;  min_high  <= 16'hFFFF;
            acc_bytes <= 0;  acc_ferr <= 0;  acc_pkt <= 0;  acc_crc <= 0;
            shw_bytes <= 0;  shw_ferr <= 0;  shw_pkt <= 0;  shw_crc <= 0;
            shw_low   <= 16'hFFFF;  shw_high <= 16'hFFFF;
            tot_ferr  <= 0;
            pkt_div   <= 0;
            hb        <= 1'b0;
            alive_cnt <= 0;
        end else begin
            // pulse widths: count clocks at one level, record the shortest
            if (rx_s2 != rx_prev) begin
                if (rx_prev == 1'b0) begin
                    if (width < min_low)  min_low  <= width;
                end else begin
                    if (width < min_high) min_high <= width;
                end
                width <= 16'd1;
            end else if (width != 16'hFFFF)
                width <= width + 1'b1;

            if (rx_valid && acc_bytes != 16'hFFFF) acc_bytes <= acc_bytes + 1'b1;
            if (rx_ferr  && acc_ferr  != 16'hFFFF) acc_ferr  <= acc_ferr  + 1'b1;
            if (pkt_ok   && acc_pkt   != 16'hFFFF) acc_pkt   <= acc_pkt   + 1'b1;
            if (pkt_crc_err && acc_crc != 16'hFFFF) acc_crc  <= acc_crc   + 1'b1;
            if (rx_ferr  && tot_ferr  != 16'hFFFF) tot_ferr  <= tot_ferr  + 1'b1;

            if (sec_tick) begin
                shw_bytes <= acc_bytes;  shw_ferr <= acc_ferr;
                shw_pkt   <= acc_pkt;    shw_crc  <= acc_crc;
                shw_low   <= min_low;    shw_high <= min_high;
                acc_bytes <= 0;  acc_ferr <= 0;  acc_pkt <= 0;  acc_crc <= 0;
                min_low   <= 16'hFFFF;  min_high <= 16'hFFFF;
            end

            if (pkt_ok) begin
                pkt_div   <= pkt_div + 1'b1;
                if (pkt_div == 5'd31) hb <= ~hb;
                alive_cnt <= 25'd25_000_000;
            end else if (alive_cnt != 0)
                alive_cnt <= alive_cnt - 1'b1;
        end
    end

    assign LED = {src_sel, 9'd0, rx_s2, (alive_cnt != 0), 1'b0,
                  (shw_ferr != 0), (shw_crc != 0), hb};

    // display selection
    reg [15:0] left_v, right_v;
    reg        left_on;
    always @* begin
        case (mode)
        2'b00:   begin left_v = shw_ferr; right_v = shw_bytes; left_on = 1'b1; end
        2'b01:   begin left_v = shw_pkt;  right_v = shw_low;   left_on = 1'b1; end
        2'b10:   begin left_v = shw_crc;  right_v = shw_high;  left_on = 1'b1; end
        default: begin left_v = 16'd0;    right_v = tot_ferr;  left_on = 1'b0; end
        endcase
    end
    wire [15:0] left_sat = (left_v > 16'd999) ? 16'd999 : left_v;

    wire [19:0] right_bcd, left_bcd;
    bin2bcd16 u_bcd_r (.bin(right_v),  .bcd(right_bcd));
    bin2bcd16 u_bcd_l (.bin(left_sat), .bcd(left_bcd));

    wire [6:0] seg;
    seg7_driver u_seg (
        .clk(clk),
        .digits({left_on ? left_bcd[11:0] : 12'hFFF, right_bcd}),
        .dp_mask(left_on ? 8'b0010_0000 : 8'b0000_0000),
        .an(AN), .seg(seg), .dp(DP)
    );
    assign {CG, CF, CE, CD, CC, CB, CA} = seg;
endmodule
