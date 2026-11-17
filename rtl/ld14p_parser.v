// LD14P packet parser.
//
// Input: a byte stream (one byte per in_valid pulse), e.g. from uart_rx.
// Output: one point per clock while a verified packet is emitted:
//   pt_angle     0.01 deg, 0..35999
//   pt_dist      mm
//   pt_intensity 0..255
//   pt_last      high on the 12th point of a packet
//
// Packet (47 bytes, little endian):
//   0 0x54 | 1 0x2C | 2-3 speed | 4-5 start angle | 6-41 12 x {dist16, int8}
//   | 42-43 end angle | 44-45 timestamp | 46 CRC8 of bytes 0..45
//
// CRC8: poly 0x4D, init 0, MSB first. Computed bitwise per byte instead of a
// 256-entry ROM; the result is identical to the LDRobot lookup table.
//
// Angle interpolation (bit exact with tools/ld14p_model.py):
//   diff = (end - start) mod 36000
//   angle_i = (start + floor(diff * i / 11)) mod 36000
// diff / 11 is computed once by a 16-cycle serial divider; the 12 angles are
// then produced by accumulating quotient and remainder, so no multiplier or
// wide divider is needed.
//
// A packet with a good CRC but an angle field >= 36000 is dropped (pkt_range_err).
//
// Timing assumption: emitting takes 16 + 12 clocks after the CRC byte. The
// point buffer is next written at byte 6 of the following packet, so the
// parser needs at least 6 clocks between input bytes (at 100 MHz and
// 230400 baud there are about 4340).
`timescale 1ns / 1ps
module ld14p_parser (
    input  wire        clk,
    input  wire        rst,
    input  wire [7:0]  in_byte,
    input  wire        in_valid,

    output reg         pt_valid,
    output reg  [15:0] pt_angle,
    output reg  [15:0] pt_dist,
    output reg  [7:0]  pt_intensity,
    output reg         pt_last,

    output reg         pkt_ok,        // 1-clock pulse per accepted packet
    output reg         pkt_crc_err,   // 1-clock pulse per CRC failure
    output reg         pkt_range_err, // 1-clock pulse per out-of-range angle
    output reg  [15:0] speed,         // deg/s, from the last good packet
    output reg  [15:0] timestamp      // ms, from the last good packet
);
    localparam [7:0] HDR = 8'h54, VERLEN = 8'h2C, POLY = 8'h4D;
    localparam [15:0] FULL = 16'd36000;

    function [7:0] crc8_byte(input [7:0] crc, input [7:0] b);
        integer k;
        reg [7:0] c;
        begin
            c = crc ^ b;
            for (k = 0; k < 8; k = k + 1)
                c = c[7] ? ((c << 1) ^ POLY) : (c << 1);
            crc8_byte = c;
        end
    endfunction

    // ---------------------------------------------------------------- receive
    localparam R_HDR = 2'd0, R_VER = 2'd1, R_BODY = 2'd2;
    reg [1:0]  rstate;
    reg [5:0]  idx;
    reg [7:0]  crc;
    reg [7:0]  pbuf [0:35];
    reg [15:0] start_ang, end_ang, speed_r, ts_r;
    reg        go;  // pulse: verified packet ready to emit

    always @(posedge clk) begin
        go            <= 1'b0;
        pkt_ok        <= 1'b0;
        pkt_crc_err   <= 1'b0;
        pkt_range_err <= 1'b0;
        if (rst) begin
            rstate    <= R_HDR;
            idx       <= 0;
            crc       <= 0;
            speed     <= 0;
            timestamp <= 0;
        end else if (in_valid) begin
            case (rstate)
            R_HDR:
                if (in_byte == HDR) begin
                    crc    <= crc8_byte(8'h00, HDR);
                    rstate <= R_VER;
                end
            R_VER:
                if (in_byte == VERLEN) begin
                    crc    <= crc8_byte(crc, VERLEN);
                    idx    <= 6'd2;
                    rstate <= R_BODY;
                end else if (in_byte == HDR)
                    crc <= crc8_byte(8'h00, HDR);  // 0x54 0x54: restart on the 2nd
                else
                    rstate <= R_HDR;
            R_BODY: begin
                idx <= idx + 1'b1;
                if (idx != 6'd46)
                    crc <= crc8_byte(crc, in_byte);
                case (idx)
                6'd2:  speed_r[7:0]    <= in_byte;
                6'd3:  speed_r[15:8]   <= in_byte;
                6'd4:  start_ang[7:0]  <= in_byte;
                6'd5:  start_ang[15:8] <= in_byte;
                6'd42: end_ang[7:0]    <= in_byte;
                6'd43: end_ang[15:8]   <= in_byte;
                6'd44: ts_r[7:0]       <= in_byte;
                6'd45: ts_r[15:8]      <= in_byte;
                6'd46: begin
                    rstate <= R_HDR;
                    if (in_byte != crc)
                        pkt_crc_err <= 1'b1;
                    else if (start_ang >= FULL || end_ang >= FULL)
                        pkt_range_err <= 1'b1;
                    else begin
                        pkt_ok    <= 1'b1;
                        go        <= 1'b1;
                        speed     <= speed_r;
                        timestamp <= ts_r;
                    end
                end
                default: pbuf[idx - 6'd6] <= in_byte;  // idx 6..41
                endcase
            end
            default: rstate <= R_HDR;
            endcase
        end
    end

    // ------------------------------------------------------- divide and emit
    localparam E_IDLE = 2'd0, E_DIV = 2'd1, E_EMIT = 2'd2;
    reg [1:0]  estate;
    reg [15:0] e_start;
    reg [15:0] div_n, div_q;   // dividend shifts out, quotient shifts in
    reg [3:0]  div_r;          // remainder, < 11
    reg [3:0]  div_cnt;
    reg [15:0] acc_q;          // floor(diff * i / 11)
    reg [3:0]  acc_r;          // (diff * i) mod 11
    reg [3:0]  pi;             // point index 0..11
    reg [5:0]  pb;             // pbuf base = 3 * pi

    // end + 36000 can exceed 16 bits, but the true result is < 36000, so the
    // 16-bit modular arithmetic still gives the exact value.
    wire [15:0] diff = (end_ang >= start_ang) ? (end_ang - start_ang)
                                              : (end_ang + FULL - start_ang);
    wire [4:0]  div_t = {div_r, div_n[15]};          // shift in the next bit
    wire        div_ge = (div_t >= 5'd11);
    wire [16:0] ang_sum = {1'b0, e_start} + {1'b0, acc_q};
    wire [4:0]  r_sum = {1'b0, acc_r} + {1'b0, div_r};

    always @(posedge clk) begin
        pt_valid <= 1'b0;
        pt_last  <= 1'b0;
        if (rst) begin
            estate <= E_IDLE;
        end else begin
            case (estate)
            E_IDLE:
                if (go) begin
                    e_start <= start_ang;
                    div_n   <= diff;
                    div_q   <= 0;
                    div_r   <= 0;
                    div_cnt <= 4'd15;
                    estate  <= E_DIV;
                end
            E_DIV: begin
                div_n <= {div_n[14:0], 1'b0};
                div_q <= {div_q[14:0], div_ge};
                div_r <= div_ge ? (div_t - 5'd11) : div_t[3:0];
                if (div_cnt == 0) begin
                    acc_q  <= 0;
                    acc_r  <= 0;
                    pi     <= 0;
                    pb     <= 0;
                    estate <= E_EMIT;
                end
                div_cnt <= div_cnt - 1'b1;
            end
            E_EMIT: begin
                // div_q / div_r now hold diff / 11 and diff mod 11
                pt_valid     <= 1'b1;
                pt_angle     <= (ang_sum >= FULL) ? (ang_sum - FULL) : ang_sum[15:0];
                pt_dist      <= {pbuf[pb + 6'd1], pbuf[pb]};
                pt_intensity <= pbuf[pb + 6'd2];
                pt_last      <= (pi == 4'd11);
                if (r_sum >= 5'd11) begin
                    acc_r <= r_sum - 5'd11;
                    acc_q <= acc_q + div_q + 1'b1;
                end else begin
                    acc_r <= r_sum[3:0];
                    acc_q <= acc_q + div_q;
                end
                pi <= pi + 1'b1;
                pb <= pb + 6'd3;
                if (pi == 4'd11)
                    estate <= E_IDLE;
            end
            default: estate <= E_IDLE;
            endcase
        end
    end
endmodule
