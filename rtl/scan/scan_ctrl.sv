// One manual zero per run. No new motion until all samples have retired.
// After a complete run, restart takes the present position as zero and runs again.
`timescale 1ns/1ps
module scan_ctrl #(
    parameter integer PLANES=120, CLK_HZ=81250000,
    parameter integer SETTLE=CLK_HZ/20, GUARD=CLK_HZ/100,
    parameter integer RETRIES=2, TIMEOUT=CLK_HZ,
    parameter TABLE_FILE="scan.mem"
) (
    input logic clk, rst, start, restart, moving,
    input logic hold,                        // stay at the station (a photo is being taken)
    input logic [15:0] pos,
    input logic packet_end, bad, complete, drained, fatal,
    input logic [21:0] count,
    output logic zero, go, active, rollback, prepare, failed,
    output logic [15:0] target, plane,
    output logic signed [17:0] ca, sa,
    output logic [21:0] checkpoint,
    output logic [15:0] retries,
    output logic station                     // a plane is done and the table stands still
);
    typedef enum logic [3:0] {IDLE, REF, ISSUE, WAIT_POS, SETTLE_POS, FLUSH,
        ALIGN, CAPTURE, DRAIN, RETRY, NEXT_PLANE, FINISH, STOP, ERROR} state_t;
    state_t state;
    logic [51:0] schedule [0:PLANES-1];
    initial $readmemh(TABLE_FILE, schedule);
    logic [31:0] timer, attempts;
    logic invalid;
    wire at_target = !moving && pos == target;
    assign {target,ca,sa} = schedule[plane];
    assign zero = state == REF;
    assign go = state == ISSUE;
    assign active = state == CAPTURE;
    assign rollback = state == RETRY;
    assign prepare = state == FINISH;
    assign failed = state == ERROR;
    assign station = state == NEXT_PLANE;

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            plane <= 0;
            timer <= 0;
            retries <= 0;
            attempts <= 0;
            checkpoint <= 0;
            invalid <= 0;
        end else if (fatal) state <= ERROR;
        else begin
            timer <= timer + 1;
            case (state)
                IDLE: if (start) state <= REF;
                REF: state <= ISSUE;
                ISSUE: begin
                    timer <= 0;
                    invalid <= 0;
                    checkpoint <= count;
                    state <= WAIT_POS;
                end
                WAIT_POS: if (at_target) begin
                    timer <= 0;
                    state <= SETTLE_POS;
                end else if (timer >= TIMEOUT) state <= ERROR;
                SETTLE_POS: if (!at_target) state <= ERROR;
                else if (timer >= SETTLE) begin
                    timer <= 0;
                    state <= FLUSH;
                end
                FLUSH: if (timer >= GUARD) begin
                    timer <= 0;
                    state <= ALIGN;
                end
                ALIGN: if (packet_end) begin
                    timer <= 0;
                    state <= CAPTURE;
                end else if (timer >= TIMEOUT) state <= RETRY;
                CAPTURE: if (bad || complete || !at_target || timer >= TIMEOUT) begin
                    invalid <= bad || !at_target || timer >= TIMEOUT;
                    state <= DRAIN;
                end
                DRAIN: if (drained) begin
                    if (invalid || count == checkpoint) state <= RETRY;
                    else state <= NEXT_PLANE;
                end
                RETRY: if (attempts >= RETRIES) state <= ERROR;
                else begin
                    retries <= retries + 1'b1;
                    attempts <= attempts + 1;
                    state <= ISSUE;
                end
                NEXT_PLANE: if (hold) ;
                else if (plane == PLANES-1) state <= FINISH;
                else begin
                    plane <= plane + 1'b1;
                    attempts <= 0;
                    state <= ISSUE;
                end
                FINISH: state <= STOP;
                STOP: if (restart) begin
                    plane <= 0;
                    attempts <= 0;
                    retries <= 0;
                    state <= REF;
                end
                default: state <= ERROR;
            endcase
        end
    end
endmodule
