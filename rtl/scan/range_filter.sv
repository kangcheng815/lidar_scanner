`timescale 1ns/1ps
// One sample of look-ahead in the existing FIFO. No interpolation across
// invalid returns, depth edges or plane boundaries. Units: centidegrees, mm.
module range_filter #(
    parameter integer MAX_STEP = 80, MATCH_ANGLE = 28, WEAK = 96
) (
    input wire clk, rst, go, active,
    input wire [15:0] plane,
    input wire empty,
    input wire [39:0] head,
    output wire pop, drained,
    output wire valid,
    input wire ready,
    output wire [39:0] sample
);
    typedef enum logic [2:0] {CLEAR, FETCH, LOOK, MEASURE, GATE, MIX, SEND} state_t;
    state_t state;
    logic [9:0] cursor;
    logic [39:0] center;
    wire [15:0] angle = center[39:24], r = center[23:8];
    logic [15:0] left_r, left_angle, right_r, right_angle, result;
    logic have_left;
    wire bank = plane[0];
    // Bins span 0.64 degrees. Retain the angle residual for a tighter match.
    // Clear only the destination bank on every attempt, including retries.
    (* ram_style="block" *) logic [21:0] history [0:2047];
    logic [21:0] prior;
    wire [15:0] prev_r = prior[15:0];
    assign pop = state == FETCH && !empty;
    assign drained = state == FETCH && empty;
    assign valid = state == SEND;
    assign sample = {angle,result,center[7:0]};

    always_ff @(posedge clk) begin
        if (pop) prior <= history[{~bank,head[39:30]}];
        if (state == CLEAR) history[{bank,cursor}] <= 0;
        else if (valid && ready)
            history[{bank,angle[15:6]}] <= {angle[5:0],r};
    end

    function automatic [15:0] diff(input logic [15:0] x,y);
        diff = x >= y ? x-y : y-x;
    endfunction
    function automatic [15:0] step_angle(input logic [15:0] x,y);
        step_angle = y >= x ? y-x : 16'd36000-x+y;
    endfunction

    logic [15:0] dl, dr, lr, dp, pl, before_gap, after_gap;
    logic [17:0] vertical_sum;
    logic [15:0] vertical;
    logic matched, smooth_vertical, smooth_across, reject;
    wire [15:0] gate = 16'd24 + (r > 8192 ? 16'd128 : (r >> 6));
    wire [15:0] spike = gate + (gate << 1);
    wire adjacent = have_left && before_gap != 0 && after_gap != 0 &&
                    before_gap <= MAX_STEP && after_gap <= MAX_STEP;
    wire [17:0] mix_sum = {2'b0,vertical} + {1'b0,vertical,1'b0} + prev_r + 18'd2;

    always_ff @(posedge clk) begin
        if (rst || go) begin
            state <= rst ? FETCH : CLEAR;
            cursor <= 0;
            have_left <= 0;
        end else case (state)
            CLEAR: begin
                cursor <= cursor + 1'b1;
                if (&cursor) state <= FETCH;
            end
            FETCH: if (pop) begin
                center <= head;
                state <= LOOK;
            end
            LOOK: if (!empty) begin
                right_angle <= head[39:24];
                right_r <= head[23:8];
                state <= MEASURE;
            end else if (!active) begin
                // The last sample must retire before scan_ctrl advances.
                result <= r;
                state <= SEND;
            end
            MEASURE: begin
                before_gap <= step_angle(left_angle,angle);
                after_gap <= step_angle(angle,right_angle);
                dl <= diff(r,left_r);
                dr <= diff(r,right_r);
                lr <= diff(left_r,right_r);
                dp <= diff(r,prev_r);
                pl <= diff(prev_r,left_r);
                matched <= plane != 0 && prev_r != 0 &&
                           diff({10'b0,angle[5:0]},{10'b0,prior[21:16]}) <= MATCH_ANGLE;
                vertical_sum <= left_r + {r,1'b0} + right_r + 18'd2;
                state <= GATE;
            end
            GATE: begin
                vertical <= vertical_sum[17:2];
                smooth_vertical <= adjacent && dl <= gate && dr <= gate;
                smooth_across <= matched && dp <= (gate >> 1);
                // Keep strong single-ray foreground features. Discard only
                // corroborated far spikes or weak isolated near returns.
                reject <= adjacent && matched && lr <= gate && pl <= gate &&
                          dl > spike && dr > spike && dp > spike &&
                          (r > left_r || center[7:0] < WEAK);
                state <= MIX;
            end
            MIX: begin
                result <= !smooth_vertical ? r :
                          smooth_across ? mix_sum[17:2] : vertical;
                if (reject) begin
                    have_left <= 0;
                    state <= FETCH;
                end else state <= SEND;
            end
            SEND: if (ready) begin
                have_left <= 1;
                left_r <= r;
                left_angle <= angle;
                state <= FETCH;
            end
            default: state <= FETCH;
        endcase
    end
endmodule
