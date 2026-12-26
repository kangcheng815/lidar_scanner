// Memory requests complete on ack; no outstanding reads survive the handoffs
// from acquisition to alignment (live only) to scene preparation.
// Live: scans stay in memory until reset, up to MAX_SCANS. A start, accepted only while
// a scene is published, adds a scan from another place or height behind the earlier
// ones; with `redo` it replaces the latest one. A scan that cannot be aligned is dropped.
`timescale 1ns/1ps
module scan_core #(
    parameter integer CLK_HZ=81250000, SPR=4096, PLANES=120,
    parameter integer SETTLE=CLK_HZ/20, GUARD=CLK_HZ/100, TIMEOUT=CLK_HZ,
    parameter integer HEIGHT=1300, RADIAL=0, LATERAL=0, LEAN=0, CONE=0, MAX_GAP=200,
    parameter bit COVER_RIGHT=1,
    parameter integer CAPACITY=4000000, LIMIT=32768,
    parameter integer MAX_POS=0, MIN_MM=1, TAKE_UP=64, // half-steps past the start mark in a rewind, against slack
    parameter integer REVS=1, RETRIES=2,     // LiDAR turns per station, attempts after a bad one
    parameter bit LIVE=0, REQUIRE_SPAWN=1,
    parameter integer ROLL=0, ALIGN_POINTS=500, // live: mount roll (live_mount), fewest ceiling points
    parameter integer MAX_SCANS=4, COARSE_TURNS=256, COARSE_TURN=32, COARSE_HALF=32, MIN_CELLS=40, MIN_SHARE=6,
    parameter TABLE_FILE="scan.mem"
) (
    input logic clk, rst, start, rx,
    input logic flip_vertical, clockwise,
    input logic redo,                        // live: start replaces the latest scan, if it was kept
    input logic rewind,                      // live: drive the turntable back while high
    output logic away,                       // live: turntable not back at the start of this run
    output logic [3:0] coil,
    output logic [15:0] plane, pos, retries,
    output logic moving, active, scene_valid,
    output logic [3:0] fault,
    output logic [21:0] count,
    output logic [21:0] display_count,
    output logic [1:0] number,               // live: which scan the current or latest run is
    output logic no_room,                     // live: no room for another scan, only for a redo
    output logic align_bad,                  // live: no usable ceiling. A later scan was dropped
    output logic pose_bad,                   // live: does not fit the earlier scans, dropped
    output logic [15:0] ceiling_a, ceiling_b,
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
    wire settled;                            // live_mount's beam belongs to the offered sample
    wire bad = framing || crc_err || range_err || gap || (take && full);
    logic aligning, placing, preparing, enabled, pending, replace;
    wire fatal = fault != 0;
    wire write_point = packed_valid && !clipped && count < CAPACITY;
    wire scene_req, scene_we, align_req, align_we, pose_req, pose_we;
    wire [21:0] scene_addr, align_addr, pose_addr;
    wire [63:0] scene_word, align_word, pose_word;
    logic [21:0] begins [0:MAX_SCANS];       // first point of every scan
    logic [2:0] kept;                        // scans in memory
    wire second = number != 0;
    wire [21:0] base = begins[number];
    logic scene_start;
    wire align_done, pose_done, mismatch, published;
    // The run that begins now: behind the kept scans, or in place of the latest.
    wire [2:0] next = kept - 3'(replace);
    wire restart = LIVE && pending && !published && !fatal;
    logic [31:0] wait_cycles;

    uart_rx #(.CLK_HZ(CLK_HZ)) uart (
        .clk, .rst, .rx, .data(byte_in), .valid(byte_valid), .frame_err(framing));
    ld14p_parser parser (
        .clk, .rst, .in_byte(byte_in), .in_valid(byte_valid),
        .pt_valid, .pt_angle(theta), .pt_dist(distance), .pt_intensity(intensity),
        .pt_last, .pkt_crc_err(crc_err), .pkt_range_err(range_err),
        .speed(), .timestamp(), .pkt_ok());

    // Only between runs, or after a fault. The two never drive the motor together.
    wire rewinding = LIVE && rewind && (fatal || (published && !pending));
    stepper_ctrl #(.CLK_HZ(CLK_HZ), .SPR(SPR), .MAX_POS(MAX_POS), .FORWARD_ONLY(LIVE), .TAKE_UP(TAKE_UP)) motor (
        .clk, .rst, .en(!rst && (rewinding || (enabled && !fatal))), .speed(rewinding ? 2'd1 : 2'd2),
        .jog_fwd(1'b0), .jog_rev(1'b0), .rev(1'b0), .go, .zero, .rewind(rewinding), .away,
        .target, .coil, .pos, .moving);
    scan_ctrl #(.PLANES(PLANES), .CLK_HZ(CLK_HZ), .SETTLE(SETTLE),
                .GUARD(GUARD), .RETRIES(RETRIES), .TIMEOUT(TIMEOUT), .TABLE_FILE(TABLE_FILE)) ctrl (
        .clk, .rst, .start, .restart, .moving, .pos, .packet_end(pt_valid && pt_last),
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
                             .ready(idle && settled), .sample);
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
        live_mount #(.ROLL(ROLL)) orient (.clk, .waiting(sample_valid && idle),
                           .theta(raw_angle), .distance(sample[23:8]), .ca, .sa,
                           .clockwise(invert_axis), .settled, .beam, .plane_cos, .plane_sin);
    end else begin : horizontal_zero
        assign settled = 1'b1;
        assign beam = invert_theta && raw_angle != 0 ? 16'd36000-raw_angle : raw_angle;
        assign plane_cos = ca;
        assign plane_sin = invert_axis ? -sa : sa;
    end
    sample_fifo samples (
        .clk, .rst, .push(take && distance >= MIN_MM), .pop, .din({theta,distance,intensity}),
        .dout(head), .empty, .full);
    polar_xyz #(.HEIGHT(HEIGHT), .RADIAL(RADIAL), .LATERAL(LATERAL), .LEAN(LEAN), .CONE(CONE),
                .COVER_RIGHT(COVER_RIGHT), .STORE_RANGE(LIVE)) project (
        .clk, .rst, .start(sample_valid && idle && settled), .consume(clipped || (ack && write_point)),
        .theta(beam), .distance(sample[23:8]), .intensity(sample[7:0]),
        .ca(plane_cos), .sa(plane_sin), .idle, .valid(packed_valid), .clipped, .point);

    assign req = !fatal && (preparing ? scene_req : aligning ? align_req : placing ? pose_req : write_point);
    assign we = preparing ? scene_we : aligning ? align_we : placing ? pose_we : 1'b1;
    assign addr = preparing ? scene_addr : aligning ? align_addr : placing ? pose_addr : count;
    assign wdata = preparing ? scene_word : aligning ? align_word : placing ? pose_word : point;
    assign scene_valid = published && !fatal;
    assign no_room = kept == MAX_SCANS;
    wire settled_down = LIVE && (align_done && (!second || align_bad) || pose_done);
    wire dropped = second && (align_bad || (pose_done && mismatch));
    always_ff @(posedge clk) begin
        if (rst) begin
            enabled <= 0;
            aligning <= 0;
            preparing <= 0;
            pending <= 0;
            placing <= 0;
            replace <= 0;
            number <= 0;
            kept <= 0;
            begins[0] <= 0;
            count <= 0;
            fault <= 0;
            wait_cycles <= 0;
        end else if (!fatal) begin
            if (zero) enabled <= 1;
            if (prepare) begin
                if (LIVE) aligning <= 1;
                else preparing <= 1;
                enabled <= 0;
            end
            if (align_done) begin
                aligning <= 0;
                if (second && !align_bad) placing <= 1;
            end
            if (pose_done) placing <= 0;
            if (settled_down) preparing <= 1;
            if (settled_down && !dropped) begin
                begins[number+1] <= count;
                kept <= number + 1'b1;
            end
            // The renderer finishes its frame before the scene is withdrawn.
            if (LIVE && start && published && !pending && (redo || (!no_room && ceiling_a != 0))) begin
                pending <= 1;
                replace <= redo && kept != number;       // a dropped scan is already gone
            end
            if (restart) begin
                pending <= 0;
                preparing <= 0;
                number <= 2'(next);
                kept <= next;
            end
            if (restart) count <= begins[next];
            else if (settled_down && dropped) count <= base;
            else if (rollback) count <= checkpoint;
            else if (!preparing && !aligning && !placing && write_point && ack) count <= count + 1'b1;
            wait_cycles <= req && !ack ? wait_cycles + 1 : 0;
            if (failed) fault <= 1;
            else if (packed_valid && !clipped && count >= CAPACITY) fault <= 2;
            else if (mem_error || wait_cycles >= TIMEOUT) fault <= 3;
            else if (rejected) fault <= 4;
        end
    end
    if (LIVE) begin : heights
        height_align #(.HEIGHT(HEIGHT), .MIN_POINTS(ALIGN_POINTS)) align (
            .clk, .rst, .restart, .restart_first(restart && next == 0), .start(prepare),
            .second, .first(base), .count,
            .req(align_req), .we(align_we), .addr(align_addr), .wdata(align_word),
            .ack(ack && aligning), .rdata, .done(align_done), .bad(align_bad),
            .ceiling_a, .ceiling_b);
        pose_search #(.COARSE_TURNS(COARSE_TURNS), .COARSE_TURN(COARSE_TURN),
                      .COARSE_HALF(COARSE_HALF), .MIN_CELLS(MIN_CELLS), .MIN_SHARE(MIN_SHARE)) place (
            .clk, .rst, .start(align_done && second && !align_bad), .first(base), .count,
            .ceiling(ceiling_a), .req(pose_req), .we(pose_we), .addr(pose_addr), .wdata(pose_word),
            .ack(ack && placing), .rdata, .done(pose_done), .bad(mismatch),
            .heading(), .shift_x(), .shift_y());
        // A new run forgets the verdict on the previous one.
        always_ff @(posedge clk) begin
            pose_bad <= !rst && !restart && (pose_done ? mismatch : pose_bad);
            scene_start <= !rst && settled_down;
        end
    end else begin : single
        assign {align_req,align_we,align_done,align_bad} = 4'd0;
        assign align_addr = 22'd0;
        assign align_word = 64'd0;
        assign {ceiling_a,ceiling_b} = 32'd0;
        assign {pose_req,pose_we,pose_done,pose_bad} = 4'd0;
        assign pose_addr = 22'd0;
        assign pose_word = 64'd0;
        assign scene_start = prepare;
    end
    scene_prepare #(.LIMIT(LIMIT), .REQUIRE_SPAWN(REQUIRE_SPAWN), .DIRECT(LIVE)) scene (
        .clk, .rst, .start(scene_start), .withdraw(pending), .count, .req(scene_req), .we(scene_we),
        .addr(scene_addr), .wdata(scene_word), .ack(ack && preparing), .rdata,
        .grid_addr, .occupied, .scene_valid(published), .rejected,
        .display_count, .frame_start, .ready, .valid, .last, .data);
endmodule
