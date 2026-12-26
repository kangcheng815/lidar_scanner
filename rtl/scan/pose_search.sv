// Finds where a later scan stands in the first one's frame and moves it there.
// Runs after height_align, so the scan is level and at the right height, and owns the
// memory while busy. No assumption about where the scanner was put, except that it is
// within 4 m of the first place and sees at least 40 % of the same walls.
//
// Seen from above, walls and tall furniture are lines. Every level
//   1. marks the cells of a 512 x 512 map that points of the earlier scans fall into,
//   2. lists the points of the new scan, one per cell,
//   3. turns and shifts that list over the map, one point per clock, and counts hits.
// The first level tries all headings and shifts, the later ones refine the winner with
// smaller cells. The map wraps around; that does no harm once the pose is roughly known.
// Lengths in mm, headings in 1/8192 turn. The integer reference is tools/pose_model.py.
//   bad   too few walls, too few hits, or other headings fit about as well: nothing is written
`timescale 1ns/1ps
module pose_search #(
    parameter integer COARSE_TURNS=256, COARSE_HALF=32,  // headings, shifts of 128 mm either way
    parameter integer COARSE_TURN=32, MIN_CELLS=40,
    parameter integer MIN_SHARE=6,       // sixteenths of the outline that must be found
    parameter SINE_FILE="sin8192.mem"
) (
    input logic clk, rst, start,
    input logic [21:0] first, count,     // earlier scans: [0,first), the new one: [first,count)
    input logic [15:0] ceiling,          // mm above the first sensor, which is at Z = 1300
    output logic req, we,
    output logic [21:0] addr,
    output logic [63:0] wdata,
    input logic ack,
    input logic [63:0] rdata,
    output logic done, bad,
    output logic [12:0] heading,
    output logic signed [15:0] shift_x, shift_y
);
    localparam integer LOW=1300, HIGH=150, LIST=4096, NEAR=21, LEVELS=6, DEPTH=9;
    typedef enum logic [4:0] {IDLE, LEVEL, CLEAR, READ, TEST, LOOK, KEEP, COUNTED,
        TRIG0, TRIG1, TRIG2, TRIG3, TRIG4, SWEEP, COMPARE, STEP, DECIDE, JUDGE, RUNNER, RUNNER_END,
        REFINED, FETCH, TURN, STORE} state_t;
    state_t state;

    // Cell sizes are powers of two. half and step describe the shifts tried.
    logic [2:0] level;
    logic [2:0] seen_bits, cell_bits;
    logic [8:0] turns;
    logic [5:0] turn_step;
    logic [5:0] half;
    logic [7:0] shift_step;
    always_comb case (level)
        0: {seen_bits,cell_bits,turns,turn_step,half,shift_step} =
               {3'd7,3'd7,9'(COARSE_TURNS),6'(COARSE_TURN),6'(COARSE_HALF),8'd128};
        1: {seen_bits,cell_bits,turns,turn_step,half,shift_step} = {3'd6,3'd6,9'd9,6'd8,6'd4,8'd32};
        2: {seen_bits,cell_bits,turns,turn_step,half,shift_step} = {3'd5,3'd5,9'd9,6'd2,6'd4,8'd8};
        3: {seen_bits,cell_bits,turns,turn_step,half,shift_step} = {3'd5,3'd4,9'd7,6'd1,6'd4,8'd4};
        4: {seen_bits,cell_bits,turns,turn_step,half,shift_step} = {3'd5,3'd3,9'd5,6'd1,6'd4,8'd2};
        default: {seen_bits,cell_bits,turns,turn_step,half,shift_step} = {3'd5,3'd3,9'd3,6'd1,6'd1,8'd1};
    endcase

    // ---- memory side: map and list ----
    (* ram_style="block" *) logic map [0:262143];
    (* ram_style="block" *) logic seen [0:262143];
    (* ram_style="block" *) logic [27:0] list [0:LIST-1];
    logic [17:0] clear_addr;
    logic [21:0] index;
    logic [63:0] word;
    logic mapping;                       // reading the earlier scans, not the new one
    logic usable, seen_q, hit;
    logic [17:0] target;
    logic [12:0] cells;
    logic signed [16:0] top;
    wire signed [15:0] x = word[63:48], y = word[47:32], z = word[31:16];
    wire last_read = index == (mapping ? first : count) - 1'b1;
    function automatic [17:0] cell_of(input logic signed [18:0] cx, cy, input logic [2:0] bits);
        logic signed [18:0] a, b;
        a = cx >>> bits;
        b = cy >>> bits;
        cell_of = {b[8:0],a[8:0]};
    endfunction
    logic [17:0] here;
    wire keep = state == KEEP && usable;
    wire [17:0] mark = state == CLEAR ? clear_addr : here;
    always_ff @(posedge clk) begin
        // One write port each, or they do not fit into block RAM.
        if (state == CLEAR || (keep && mapping)) map[mark] <= state != CLEAR;
        hit <= map[target];
        if (state == CLEAR || (keep && !mapping)) seen[mark] <= state != CLEAR;
        seen_q <= seen[here];
        if (keep && !mapping && !seen_q && cells != LIST) list[cells[11:0]] <= {x[13:0],y[13:0]};
    end

    // ---- sine of a heading from its first quarter ----
    logic [12:0] angle;
    logic [10:0] rom_addr;
    logic [16:0] rom_q, quarter_s, quarter_c;
    (* rom_style="block" *) logic [16:0] rom [0:2047];
    initial $readmemh(SINE_FILE, rom);
    always_ff @(posedge clk) rom_q <= rom[rom_addr];
    logic signed [17:0] sine, cosine;
    wire signed [17:0] qs = {1'b0,quarter_s}, qc = {1'b0,quarter_c};

    // ---- turn, shift, look up: one list entry per clock ----
    logic [12:0] feed;
    logic feeding;
    logic [DEPTH-1:0] flow;
    logic signed [15:0] ax, ay;
    logic signed [15:0] bx, by;
    logic signed [33:0] xc, ys, xs, yc;
    logic signed [18:0] tx, ty, ux, uy;
    logic signed [16:0] at_x, at_y;      // shift being tried, or the final one
    logic [27:0] entry;
    logic hit_q;
    logic [12:0] hits;
    wire applying = state == TURN;
    wire signed [34:0] xsum = xc - ys + 35'sd32768, ysum = xs + yc + 35'sd32768;
    always_ff @(posedge clk) begin
        entry <= list[feed[11:0]];
        ax <= applying ? x : 16'($signed(entry[27:14]));
        ay <= applying ? y : 16'($signed(entry[13:0]));
        bx <= ax;
        by <= ay;
        xc <= bx * cosine;
        ys <= by * sine;
        xs <= bx * sine;
        yc <= by * cosine;
        tx <= 19'(xsum >>> 16);
        ty <= 19'(ysum >>> 16);
        ux <= tx + at_x;
        uy <= ty + at_y;
        target <= cell_of(ux,uy,cell_bits);
        hit_q <= hit;
        // flow[0] marks the clock in which `entry` is valid.
        flow <= {flow[DEPTH-2:0],feeding && state == SWEEP};
        if (state == TRIG4 || state == STEP) hits <= 0;
        else if (flow[DEPTH-1]) hits <= hits + hit_q;
    end

    // ---- bookkeeping of the sweep ----
    logic [8:0] turn;
    logic [6:0] ix, iy;
    logic signed [16:0] from_x, from_y;
    logic fresh, fresh_near, fresh_turn; // nothing compared yet: the first pose always counts
    logic [12:0] best, near_best, turn_best, chosen, runner;
    logic [8:0] best_turn, near_turn, chosen_turn;
    logic [12:0] best_angle, near_angle;
    logic signed [16:0] best_x, best_y, near_x, near_y;
    logic keep_near;
    logic [3:0] wait_turn;
    (* ram_style="distributed" *) logic [12:0] each [0:511];
    wire [8:0] mid = turns >> 1;
    wire is_near = turn + NEAR >= mid && turn <= mid + NEAR;
    wire last_y = iy == {half,1'b0}, last_x = ix == {half,1'b0}, last_turn = turn == turns - 1'b1;
    wire [8:0] apart = turn >= chosen_turn ? turn - chosen_turn : chosen_turn - turn;
    wire [8:0] around = turns - apart;
    logic [12:0] each_q;
    logic far_away;
    wire clear = 18'(runner) * 10 < 18'(chosen) * 7;
    wire alike = 18'(runner) * 10 >= 18'(chosen) * 9;

    function automatic [15:0] clip(input logic signed [18:0] v);
        clip = v > 32767 ? 16'h7fff : v < -32768 ? 16'h8000 : v[15:0];
    endfunction

    assign req = state == READ || state == FETCH || state == STORE;
    assign we = state == STORE;
    assign addr = index;
    assign wdata = word;

    always_ff @(posedge clk) begin
        done <= 0;
        each_q <= each[turn];
        far_away <= apart >= 8 && around >= 8;
        if (rst) begin
            state <= IDLE;
            bad <= 0;
            feeding <= 0;
        end else case (state)
            IDLE: if (start) begin
                bad <= 0;
                level <= 0;
                heading <= 0;
                shift_x <= 0;
                shift_y <= 0;
                top <= 17'(ceiling) + 17'sd1300;
                state <= LEVEL;
            end
            LEVEL: begin
                clear_addr <= 0;
                index <= 0;
                cells <= 0;
                mapping <= 1;
                state <= CLEAR;
            end
            CLEAR: begin
                clear_addr <= clear_addr + 1'b1;
                if (&clear_addr) state <= READ;
            end
            READ: if (ack) begin
                word <= rdata;
                state <= TEST;
            end
            TEST: begin
                usable <= z >= top - LOW && z <= top - HIGH
                          && (mapping || (x >= -8192 && x <= 8191 && y >= -8192 && y <= 8191));
                here <= cell_of(19'(x),19'(y),mapping ? cell_bits : seen_bits);
                state <= LOOK;
            end
            LOOK: state <= KEEP;                      // seen_q is seen[here] in KEEP
            KEEP: begin
                if (usable && !mapping && !seen_q && cells != LIST) cells <= cells + 1'b1;
                index <= last_read && mapping ? first : index + 1'b1;
                if (last_read) mapping <= 0;
                state <= last_read && !mapping ? COUNTED : READ;
            end
            COUNTED: begin
                turn <= 0;
                fresh <= 1;
                fresh_near <= 1;
                best <= 0;
                near_best <= 0;
                angle <= heading - 13'(mid) * 13'(turn_step);
                from_x <= shift_x - $signed(17'(half) * 17'(shift_step));
                from_y <= shift_y - $signed(17'(half) * 17'(shift_step));
                if (level == 0 && cells < MIN_CELLS) begin
                    bad <= 1;
                    done <= 1;
                    state <= IDLE;
                end else state <= TRIG0;
            end
            TRIG0: begin
                rom_addr <= angle[10:0];
                state <= TRIG1;
            end
            TRIG1: begin
                rom_addr <= -angle[10:0];
                state <= TRIG2;
            end
            TRIG2: begin
                quarter_s <= rom_q;
                state <= TRIG3;
            end
            TRIG3: begin
                quarter_c <= angle[10:0] == 0 ? 17'h10000 : rom_q;
                state <= TRIG4;
            end
            TRIG4: begin
                case (angle[12:11])
                    0: begin sine <= qs; cosine <= qc; end
                    1: begin sine <= qc; cosine <= -qs; end
                    2: begin sine <= -qs; cosine <= -qc; end
                    3: begin sine <= -qc; cosine <= qs; end
                endcase
                ix <= 0;
                iy <= 0;
                at_x <= level == LEVELS ? 17'(shift_x) : from_x;
                at_y <= level == LEVELS ? 17'(shift_y) : from_y;
                fresh_turn <= 1;
                turn_best <= 0;
                feed <= 0;
                feeding <= 1;
                index <= first;
                state <= level == LEVELS ? FETCH : SWEEP;
            end
            SWEEP: begin
                if (feeding) begin
                    feed <= feed + 1'b1;
                    if (feed == cells - 1'b1) feeding <= 0;
                end else if (flow == 0) state <= COMPARE;
            end
            COMPARE: begin
                if (fresh || hits > best) begin
                    best <= hits;
                    best_turn <= turn;
                    best_angle <= angle;
                    best_x <= at_x;
                    best_y <= at_y;
                end
                if (is_near && (fresh_near || hits > near_best)) begin
                    near_best <= hits;
                    near_turn <= turn;
                    near_angle <= angle;
                    near_x <= at_x;
                    near_y <= at_y;
                end
                if (fresh_turn || hits > turn_best) turn_best <= hits;
                fresh <= 0;
                fresh_turn <= 0;
                if (is_near) fresh_near <= 0;
                state <= STEP;
            end
            STEP: begin
                each[turn] <= turn_best;
                feed <= 0;
                feeding <= 1;
                iy <= last_y ? 7'd0 : iy + 1'b1;
                at_y <= last_y ? from_y : at_y + $signed({1'b0,shift_step});
                state <= SWEEP;
                if (last_y) begin
                    ix <= ix + 1'b1;
                    at_x <= at_x + $signed({1'b0,shift_step});
                    if (last_x) begin
                        turn <= turn + 1'b1;
                        angle <= angle + turn_step;
                        feeding <= 0;
                        state <= !last_turn ? TRIG0 : level == 0 ? DECIDE : REFINED;
                    end
                end
            end
            // The marks point the same way at every stop. A heading near 0 wins unless
            // another one is clearly better: a rectangular room looks alike after half a turn.
            DECIDE: begin
                keep_near <= 16'(near_best) * 5 >= 16'(best) * 4;
                state <= JUDGE;
            end
            JUDGE: begin
                chosen <= keep_near ? near_best : best;
                chosen_turn <= keep_near ? near_turn : best_turn;
                heading <= keep_near ? near_angle : best_angle;
                shift_x <= 16'(keep_near ? near_x : best_x);
                shift_y <= 16'(keep_near ? near_y : best_y);
                runner <= 0;
                turn <= 0;
                wait_turn <= 0;
                state <= RUNNER;
            end
            RUNNER: begin                             // each_q and far_away follow by one clock
                wait_turn <= wait_turn + 1'b1;
                if (wait_turn == 2) begin
                    if (far_away && each_q > runner) runner <= each_q;
                    wait_turn <= 0;
                    turn <= turn + 1'b1;
                    if (last_turn) state <= RUNNER_END;
                end
            end
            // Few hits are enough if no other heading comes close.
            RUNNER_END: if (18'(chosen) * 16 < 18'(cells) * (clear ? MIN_SHARE : alike ? 10 : MIN_SHARE+3)
                            || (alike && !keep_near)) begin
                bad <= 1;
                done <= 1;
                state <= IDLE;
            end else begin
                level <= 1;
                state <= LEVEL;
            end
            REFINED: begin
                heading <= best_angle;
                angle <= best_angle;
                shift_x <= 16'(best_x);
                shift_y <= 16'(best_y);
                level <= level + 1'b1;
                state <= level == LEVELS-1 ? TRIG0 : LEVEL;
            end
            FETCH: if (ack) begin
                word <= rdata;
                wait_turn <= 0;
                state <= TURN;
            end
            TURN: begin
                wait_turn <= wait_turn + 1'b1;
                if (wait_turn == DEPTH) begin
                    word[63:48] <= clip(ux);
                    word[47:32] <= clip(uy);
                    state <= STORE;
                end
            end
            STORE: if (ack) begin
                index <= index + 1'b1;
                done <= index == count - 1'b1;
                state <= index == count - 1'b1 ? IDLE : FETCH;
            end
            default: state <= IDLE;
        endcase
    end
endmodule
