// Runs between acquisition and scene preparation and owns the memory while busy.
// Measures the distance from the sensor to the ceiling over nine squares, one straight
// above and eight around it, 1024 mm apart: the median of a 1 mm histogram each.
//   - Differences between opposite squares give the slope of the base. The scan is
//     levelled about the sensor.
//   - All scans see the same ceiling, so the difference of the middle distances is the
//     height change against the first scan. It is added to Z.
// Both are written back in place. The integer reference is tools/height_model.py.
//   ceiling_a, ceiling_b   mm, first and latest later scan, 0 = not measured (yet)
//   bad                    no trustworthy ceiling, or an implausible height change;
//                          the scan is then left as it was measured
`timescale 1ns/1ps
module height_align #(
    parameter integer HEIGHT=1300,       // Z of the sensor in the stored points
    parameter integer RADIUS=256, NEAREST=300, SPREAD=50, MIN_POINTS=500,
    parameter integer MAX_OFFSET=1500, MAX_RISE=200
) (
    input logic clk, rst,
    input logic restart, restart_first,  // a new later scan / first scan begins: forget the old one
    input logic start, second,           // second: any scan but the first
    input logic [21:0] first, count,     // points of this scan: [first,count)
    output logic req, we,
    output logic [21:0] addr,
    output logic [63:0] wdata,
    input logic ack,
    input logic [63:0] rdata,
    output logic done, bad,
    output logic [15:0] ceiling_a, ceiling_b
);
    typedef enum logic [4:0] {IDLE, CLEAR, READ, RANGE, LOOKUP, BUMP, NEXT,
        MEDIAN, MEDIAN_ADD, WINDOW, WINDOW_ADD, JUDGE, PICK, DIFFER, GATHER, SCALE, VERDICT,
        OFFSET, FETCH, MULTIPLY, SHIFT, STORE} state_t;
    state_t state;

    (* ram_style="block" *) logic [21:0] hist [0:8191];
    logic [12:0] bin, hist_wa, median;
    logic [21:0] hist_q, hist_wd;
    logic hist_we;
    always_ff @(posedge clk) begin
        if (hist_we) hist[hist_wa] <= hist_wd;
        hist_q <= hist[bin];
    end

    // Squares 0..8 row by row: column (k%3-1) along x, row (k/3-1) along y.
    logic [3:0] square;
    logic [12:0] height [0:8];
    logic signed [11:0] cx, cy;
    always_comb begin
        case (square)
            0, 3, 6: cx = -12'sd1024;
            2, 5, 8: cx = 12'sd1024;
            default: cx = 0;
        endcase
        cy = square < 3 ? -12'sd1024 : square < 6 ? 12'sd0 : 12'sd1024;
    end

    logic [21:0] index, total, near_median;
    logic [22:0] sum;
    logic [63:0] word;
    logic overhead;
    logic signed [16:0] offset;
    wire signed [16:0] x = $signed(word[63:48]), y = $signed(word[47:32]);
    wire signed [16:0] z = $signed(word[31:16]);
    wire signed [17:0] ex = x - cx, ey = y - cy;
    wire signed [17:0] rise = z - HEIGHT;
    wire last_point = index == count-1'b1;
    wire [12:0] window_end = median > 8191-SPREAD ? 13'd8191 : median + 13'(SPREAD);
    wire trusted = total >= (square == 4 ? MIN_POINTS : MIN_POINTS/2)
                   && {near_median,1'b0} >= total;

    // Slope of one axis from up to three rows of squares, Q16.
    logic axis;
    logic [1:0] row, found;
    logic [12:0] lower, middle, upper;
    logic signed [14:0] change;
    logic usable;
    logic signed [16:0] changes;
    logic signed [28:0] scaled;
    logic signed [22:0] slope_x, slope_y;
    always_comb case (found)
        1: scaled = changes * 29'sd2048;
        2: scaled = changes * 29'sd1024;
        3: scaled = changes * 29'sd683;
        default: scaled = 0;
    endcase
    logic signed [40:0] lift_x, lift_y, fall_x, fall_y;
    wire signed [41:0] fall = fall_x + fall_y + 42'sd32768;
    wire signed [40:0] shift_x = lift_x + 41'sd32768, shift_y = lift_y + 41'sd32768;

    function automatic [15:0] clip(input logic signed [27:0] v);
        clip = v > 32767 ? 16'h7fff : v < -32768 ? 16'h8000 : v[15:0];
    endfunction

    always_comb begin
        hist_we = state == CLEAR || state == BUMP;
        hist_wa = bin;
        hist_wd = state == CLEAR ? 22'd0 : hist_q + 1'b1;
    end
    assign req = state == READ || state == FETCH || state == STORE;
    assign we = state == STORE;
    assign addr = index;
    assign wdata = word;

    always_ff @(posedge clk) begin
        done <= 0;
        if (rst) begin
            state <= IDLE;
            bad <= 0;
            ceiling_a <= 0;
            ceiling_b <= 0;
        end else case (state)
            IDLE: if (start) begin
                index <= first;
                bin <= 0;
                total <= 0;
                square <= 0;
                state <= CLEAR;
            end else if (restart_first) begin
                ceiling_a <= 0;
                ceiling_b <= 0;
                bad <= 0;
            end else if (restart) begin
                ceiling_b <= 0;
                bad <= ceiling_a == 0;
            end
            CLEAR: begin
                bin <= bin + 1'b1;
                if (&bin) state <= first == count ? MEDIAN : READ;
            end
            READ: if (ack) begin
                word <= rdata;
                state <= RANGE;
            end
            RANGE: begin
                overhead <= ex >= -RADIUS && ex <= RADIUS && ey >= -RADIUS && ey <= RADIUS
                          && rise >= NEAREST && rise <= 8191;
                bin <= rise[12:0];
                state <= LOOKUP;
            end
            LOOKUP: state <= overhead ? BUMP : NEXT;   // hist_q is hist[bin] in BUMP
            BUMP: begin
                total <= total + 1'b1;
                state <= NEXT;
            end
            NEXT: begin
                index <= index + 1'b1;
                bin <= 0;
                sum <= 0;
                state <= last_point ? MEDIAN : READ;
            end
            // hist_q follows bin by one clock. Two clocks per bin.
            MEDIAN: begin
                near_median <= 0;
                state <= total == 0 ? JUDGE : MEDIAN_ADD;
            end
            MEDIAN_ADD: begin
                sum <= sum + hist_q;
                if ({sum + hist_q,1'b0} >= total) begin
                    median <= bin;
                    bin <= bin > SPREAD ? bin - 13'(SPREAD) : 13'd0;
                    state <= WINDOW;
                end else begin
                    bin <= bin + 1'b1;
                    state <= MEDIAN;
                end
            end
            WINDOW: state <= WINDOW_ADD;
            WINDOW_ADD: begin
                near_median <= near_median + hist_q;
                bin <= bin + 1'b1;
                state <= bin == window_end ? JUDGE : WINDOW;
            end
            JUDGE: begin
                height[square] <= trusted ? median : 13'd0;
                index <= first;
                bin <= 0;
                total <= 0;
                sum <= 0;
                axis <= 0;
                row <= 0;
                found <= 0;
                changes <= 0;
                square <= square + 1'b1;
                state <= square == 8 ? PICK : CLEAR;
            end
            PICK: begin
                lower <= axis ? height[row] : height[3*row];
                middle <= axis ? height[row+3] : height[3*row+1];
                upper <= axis ? height[row+6] : height[3*row+2];
                state <= DIFFER;
            end
            DIFFER: begin
                usable <= 1;
                if (lower != 0 && upper != 0) change <= 15'(upper) - 15'(lower);
                else if (lower != 0 && middle != 0) change <= (15'(middle) - 15'(lower)) <<< 1;
                else if (middle != 0 && upper != 0) change <= (15'(upper) - 15'(middle)) <<< 1;
                else usable <= 0;
                state <= GATHER;
            end
            GATHER: begin
                if (usable && change <= MAX_RISE && change >= -MAX_RISE) begin
                    changes <= changes + change;
                    found <= found + 1'b1;
                end
                row <= row + 1'b1;
                state <= row == 2 ? SCALE : PICK;
            end
            SCALE: begin
                if (axis) slope_y <= 23'((scaled + 29'sd32) >>> 6);
                else slope_x <= 23'((scaled + 29'sd32) >>> 6);
                axis <= 1;
                row <= 0;
                found <= 0;
                changes <= 0;
                state <= axis ? VERDICT : PICK;
            end
            VERDICT: begin
                if (second) ceiling_b <= {3'd0,height[4]};
                else ceiling_a <= {3'd0,height[4]};
                bad <= height[4] == 0 || (second && ceiling_a == 0);
                state <= OFFSET;
            end
            OFFSET: begin
                offset <= second ? $signed({1'b0,ceiling_a}) - $signed({1'b0,ceiling_b}) : 17'sd0;
                if (bad || (second && (ceiling_a > ceiling_b + 16'(MAX_OFFSET)
                                       || ceiling_b > ceiling_a + 16'(MAX_OFFSET)))) begin
                    bad <= 1;
                    done <= 1;
                    state <= IDLE;
                end else state <= FETCH;
            end
            FETCH: if (ack) begin
                word <= rdata;
                state <= MULTIPLY;
            end
            MULTIPLY: begin
                lift_x <= slope_x * rise;
                lift_y <= slope_y * rise;
                fall_x <= slope_x * x;
                fall_y <= slope_y * y;
                state <= SHIFT;
            end
            SHIFT: begin
                word[63:48] <= clip(28'(x) + 28'(shift_x >>> 16));
                word[47:32] <= clip(28'(y) + 28'(shift_y >>> 16));
                word[31:16] <= clip(28'(z) - 28'(fall >>> 16) + 28'(offset));
                state <= STORE;
            end
            STORE: if (ack) begin
                index <= index + 1'b1;
                done <= last_point;
                state <= last_point ? IDLE : FETCH;
            end
            default: state <= IDLE;
        endcase
    end
endmodule
