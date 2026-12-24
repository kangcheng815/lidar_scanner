// Single station. Memory requests complete on ack; no outstanding reads
// survive the handoff from acquisition to scene preparation.
`timescale 1ns/1ps
module scan_core #(
    parameter integer CLK_HZ=81250000, SPR=4096, PLANES=120,
    parameter integer SETTLE=CLK_HZ/20, GUARD=CLK_HZ/100, TIMEOUT=CLK_HZ,
    parameter integer HEIGHT=1300, RADIAL=0, LATERAL=0, MAX_GAP=200,
    parameter bit COVER_RIGHT=1,
    parameter integer CAPACITY=4000000, LIMIT=32768,
    parameter integer MAX_POS=0, MIN_MM=1,
    parameter integer REVS=1, RETRIES=2,     // LiDAR turns per station, attempts after a bad one
    parameter bit LIVE=0, REQUIRE_SPAWN=1,
    parameter TABLE_FILE="scan.mem"
) (
    input logic clk, rst, start, rx,
    input logic flip_vertical, clockwise,
    output logic [3:0] coil,
    output logic [15:0] plane, pos, retries,
    output logic moving, active, scene_valid,
    output logic [3:0] fault,
    output logic [21:0] count,
    output logic [21:0] display_count,
    output logic req, we,
    output logic [21:0] addr,
    output logic [63:0] wdata,
    input logic ack, mem_error,
    input logic [63:0] rdata,
    input logic [13:0] grid_addr,
    output logic occupied,
    input logic frame_start, ready,
    output logic valid, last,
    output logic [63:0] data
);
    wire [7:0] byte_in, intensity;
    wire [15:0] theta, distance, target;
    wire byte_valid, framing, pt_valid, pt_last, crc_err, range_err;
    wire zero, go, rollback, prepare, failed, rejected, take, complete, gap;
    wire signed [17:0] ca, sa;
    wire [21:0] checkpoint;
    wire empty, full, idle, packed_valid, clipped;
    wire [39:0] head, sample;
    wire [63:0] point;
    wire pop, sample_valid, filter_empty;
    wire bad = framing || crc_err || range_err || gap || (take && full);
    logic preparing, enabled;
    wire fatal = fault != 0;
    wire write_point = packed_valid && !clipped && count < CAPACITY;
    wire scene_req, scene_we;
    wire [21:0] scene_addr;
    wire [63:0] scene_word;
    logic [31:0] wait_cycles;
    wire published;

    uart_rx #(.CLK_HZ(CLK_HZ)) uart (
        .clk, .rst, .rx, .data(byte_in), .valid(byte_valid), .frame_err(framing));
    ld14p_parser parser (
        .clk, .rst, .in_byte(byte_in), .in_valid(byte_valid),
        .pt_valid, .pt_angle(theta), .pt_dist(distance), .pt_intensity(intensity),
        .pt_last, .pkt_crc_err(crc_err), .pkt_range_err(range_err),
        .speed(), .timestamp(), .pkt_ok());

    stepper_ctrl #(.CLK_HZ(CLK_HZ), .SPR(SPR), .MAX_POS(MAX_POS), .FORWARD_ONLY(LIVE)) motor (
        .clk, .rst, .en(enabled && !fatal && !rst), .speed(2'd2),
        .jog_fwd(1'b0), .jog_rev(1'b0), .rev(1'b0), .go, .zero,
        .target, .coil, .pos, .moving);
    scan_ctrl #(.PLANES(PLANES), .CLK_HZ(CLK_HZ), .SETTLE(SETTLE),
                .GUARD(GUARD), .RETRIES(RETRIES), .TIMEOUT(TIMEOUT), .TABLE_FILE(TABLE_FILE)) ctrl (
        .clk, .rst, .start, .moving, .pos, .packet_end(pt_valid && pt_last),
        .bad, .complete, .drained(filter_empty && idle), .fatal, .count,
        .zero, .go, .active, .rollback, .prepare, .failed,
        .target, .plane, .ca, .sa, .checkpoint, .retries);
    sweep_capture #(.MAX_GAP(MAX_GAP), .REVS(REVS)) sweep (
        .clk, .active, .valid(pt_valid), .theta, .distance, .take, .complete, .gap);
    // Orientation is fixed for the entire scan. Always measure the sweep
    // using the original clockwise sensor angles, even with a flipped mount.
    logic invert_theta, invert_axis;
    always_ff @(posedge clk) if (zero) begin
        invert_theta <= flip_vertical;
        invert_axis <= clockwise;
    end
    if (LIVE) begin : denoise
        range_filter filter (.clk, .rst, .go, .active, .plane, .empty, .head,
                             .pop, .drained(filter_empty), .valid(sample_valid),
                             .ready(idle), .sample);
    end else begin : bypass
        assign sample = head;
        assign sample_valid = !empty;
        assign pop = !empty && idle;
        assign filter_empty = empty;
    end
    wire [15:0] beam;
    wire [15:0] raw_angle = sample[39:24];
    wire signed [17:0] plane_cos, plane_sin;
    if (LIVE) begin : vertical_mount
        live_mount orient (.theta(raw_angle), .ca, .sa, .clockwise(invert_axis),
                           .beam, .plane_cos, .plane_sin);
    end else begin : horizontal_zero
        assign beam = invert_theta && raw_angle != 0 ? 16'd36000-raw_angle : raw_angle;
        assign plane_cos = ca;
        assign plane_sin = invert_axis ? -sa : sa;
    end
    sample_fifo samples (
        .clk, .rst, .push(take && distance >= MIN_MM), .pop, .din({theta,distance,intensity}),
        .dout(head), .empty, .full);
    polar_xyz #(.HEIGHT(HEIGHT), .RADIAL(RADIAL), .LATERAL(LATERAL),
                .COVER_RIGHT(COVER_RIGHT), .STORE_RANGE(LIVE)) project (
        .clk, .rst, .start(sample_valid && idle), .consume(clipped || (ack && write_point)),
        .theta(beam), .distance(sample[23:8]), .intensity(sample[7:0]),
        .ca(plane_cos), .sa(plane_sin), .idle, .valid(packed_valid), .clipped, .point);

    assign req = !fatal && (preparing ? scene_req : write_point);
    assign we = preparing ? scene_we : 1'b1;
    assign addr = preparing ? scene_addr : count;
    assign wdata = preparing ? scene_word : point;
    assign scene_valid = published && !fatal;
    always_ff @(posedge clk) begin
        if (rst) begin
            enabled <= 0;
            preparing <= 0;
            count <= 0;
            fault <= 0;
            wait_cycles <= 0;
        end else if (!fatal) begin
            if (zero) enabled <= 1;
            if (prepare) begin
                preparing <= 1;
                enabled <= 0;
            end
            if (rollback) count <= checkpoint;
            else if (!preparing && write_point && ack) count <= count + 1'b1;
            wait_cycles <= req && !ack ? wait_cycles + 1 : 0;
            if (failed) fault <= 1;
            else if (packed_valid && !clipped && count >= CAPACITY) fault <= 2;
            else if (mem_error || wait_cycles >= TIMEOUT) fault <= 3;
            else if (rejected) fault <= 4;
        end
    end
    scene_prepare #(.LIMIT(LIMIT), .REQUIRE_SPAWN(REQUIRE_SPAWN), .DIRECT(LIVE)) scene (
        .clk, .rst, .start(prepare), .count, .req(scene_req), .we(scene_we),
        .addr(scene_addr), .wdata(scene_word), .ack(ack && preparing), .rdata,
        .grid_addr, .occupied, .scene_valid(published), .rejected,
        .display_count, .frame_start, .ready, .valid, .last, .data);
endmodule
