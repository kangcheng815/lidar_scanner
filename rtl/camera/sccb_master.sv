// SCCB (I2C-like) master for the OV7670: one register per request.
//
//   write  [S] id  addr  data [P]                      (3-phase write)
//   read   [S] id  addr [P]  [S] id|1  data NA [P]     (2-phase write + 2-phase read)
//
// SIOC and SIOD are only ever pulled low or released (open drain), so the
// high level comes from the pull-ups (camera module and/or FPGA PULLUP) and the
// FPGA never drives 3.3 V into the camera's I/O rail.
// The 9th ("don't care") bit of each written byte is sampled anyway: a camera
// that answers pulls it low, so nack = 1 usually means nothing is connected.
//
// One bit = 4 quarters of QDIV clocks: SIOD changes in quarter 0 (SIOC low),
// SIOC is high in quarters 1-2, SIOD is sampled at the end of quarter 2.
`timescale 1ns / 1ps
module sccb_master #(
    parameter int QDIV = 250            // 100 MHz / (4 * 250) = 100 kHz SIOC
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       start,           // accepted when !busy
    input  logic       rd,              // 1 = read register
    input  logic [7:0] id,              // 8-bit write address (0x42 for OV7670)
    input  logic [7:0] addr,
    input  logic [7:0] wdata,
    output logic       busy,
    output logic       done,            // one-clock pulse at the end
    output logic       nack,            // valid with done
    output logic [7:0] rdata,           // valid with done (reads)
    inout  wire        sioc,
    inout  wire        siod
);
    localparam logic [1:0] K_START = 2'd0, K_STOP = 2'd1, K_BYTE = 2'd2, K_READ = 2'd3;

    logic [3:0]  step;
    logic [1:0]  q;
    logic [3:0]  bitn;
    logic [8:0]  sh;                    // byte + ack bit, MSB first; 1 = release
    logic [15:0] cnt;
    logic        op_rd, nack_acc;
    logic [7:0]  r_id, r_addr, r_data;

    // segment program: {last, kind, byte}
    function automatic logic [10:0] seg(input logic [3:0] s, input logic r,
                                        input logic [7:0] i, a, d);
        if (!r)
            case (s)
            4'd0:    seg = {1'b0, K_START, 8'hFF};
            4'd1:    seg = {1'b0, K_BYTE,  i};
            4'd2:    seg = {1'b0, K_BYTE,  a};
            4'd3:    seg = {1'b0, K_BYTE,  d};
            default: seg = {1'b1, K_STOP,  8'hFF};
            endcase
        else
            case (s)
            4'd0:    seg = {1'b0, K_START, 8'hFF};
            4'd1:    seg = {1'b0, K_BYTE,  i};
            4'd2:    seg = {1'b0, K_BYTE,  a};
            4'd3:    seg = {1'b0, K_STOP,  8'hFF};
            4'd4:    seg = {1'b0, K_START, 8'hFF};
            4'd5:    seg = {1'b0, K_BYTE,  i | 8'h01};
            4'd6:    seg = {1'b0, K_READ,  8'hFF};
            default: seg = {1'b1, K_STOP,  8'hFF};
            endcase
    endfunction

    wire [10:0] cur  = seg(step,        op_rd, r_id, r_addr, r_data);
    wire [10:0] nxt  = seg(step + 1'b1, op_rd, r_id, r_addr, r_data);
    wire [1:0]  kind = cur[9:8];
    wire        last = cur[10];
    wire        is_bits = kind == K_BYTE || kind == K_READ;

    // input synchronizer for SIOD
    logic [1:0] sda_s;
    always_ff @(posedge clk) sda_s <= {sda_s[0], siod !== 1'b0};
    wire sda_in = sda_s[1];

    // bus levels for the current quarter (1 = release)
    logic scl_n, sda_n, scl_q, sda_q;
    always_comb begin
        scl_n = 1'b1;
        sda_n = 1'b1;
        if (busy)
            case (kind)
            K_START: begin scl_n = q != 2'd3; sda_n = q == 2'd0; end
            K_STOP:  begin scl_n = q != 2'd0; sda_n = q >= 2'd2; end
            default: begin scl_n = q == 2'd1 || q == 2'd2; sda_n = sh[8]; end
            endcase
    end
    always_ff @(posedge clk) begin
        scl_q <= rst ? 1'b1 : scl_n;
        sda_q <= rst ? 1'b1 : sda_n;
    end
    assign sioc = scl_q ? 1'bz : 1'b0;
    assign siod = sda_q ? 1'bz : 1'b0;

    always_ff @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
            nack <= 1'b0;
        end else if (!busy) begin
            if (start) begin
                busy     <= 1'b1;
                step     <= 4'd0;
                q        <= 2'd0;
                bitn     <= 4'd0;
                cnt      <= 16'd0;
                op_rd    <= rd;
                r_id     <= id;
                r_addr   <= addr;
                r_data   <= wdata;
                nack_acc <= 1'b0;
                sh       <= 9'h1FF;
            end
        end else if (cnt != QDIV - 1) begin
            cnt <= cnt + 1'b1;
        end else begin
            cnt <= 16'd0;
            if (q == 2'd2 && is_bits) begin
                if (kind == K_BYTE && bitn == 4'd8 && sda_in) nack_acc <= 1'b1;
                if (kind == K_READ && bitn < 4'd8) rdata <= {rdata[6:0], sda_in};
            end
            if (q != 2'd3) begin
                q <= q + 1'b1;
            end else begin
                q <= 2'd0;
                if (is_bits && bitn != 4'd8) begin
                    bitn <= bitn + 1'b1;
                    sh   <= {sh[7:0], 1'b1};
                end else if (last) begin
                    busy <= 1'b0;
                    done <= 1'b1;
                    nack <= nack_acc;
                end else begin
                    step <= step + 1'b1;
                    bitn <= 4'd0;
                    sh   <= {nxt[7:0], 1'b1};
                end
            end
        end
    end
endmodule
