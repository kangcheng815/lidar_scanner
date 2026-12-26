// Exclusive memory owner after capture. Addresses are 64-bit word indices.
// A request stays asserted with stable fields until ack (read data valid).
`timescale 1ns/1ps
module scene_prepare #(
    parameter integer LIMIT = 32768,
    parameter integer BASE = 4000000,
    parameter bit REQUIRE_SPAWN = 1,
    parameter bit DIRECT = 0     // show every raw point in place: no LIMIT, no copy
) (
    input logic clk, rst, start,
    input logic withdraw,        // hold: unpublish between frames, then wait for start
    input logic [21:0] count,
    output logic req, we,
    output logic [21:0] addr,
    output logic [63:0] wdata,
    input logic ack,
    input logic [63:0] rdata,
    input logic [13:0] grid_addr,
    output logic occupied,
    output logic scene_valid, rejected,
    output logic [21:0] display_count,
    input logic frame_start, ready,
    output logic valid, last,
    output logic [63:0] data
);
    typedef enum logic [3:0] {IDLE, CLEAR, FETCH, BIN, MARK, STORE, ADVANCE,
                              PUBLISH, READY, READ_POINT, SEND, ERROR} state_t;
    state_t state;
    logic [13:0] clear_addr;
    logic [21:0] index;
    logic [21:0] selected, cursor;
    logic [22:0] accum;
    logic signed [16:0] x, y, z;
    logic [6:0] col, row;
    logic in_grid, blocked;
    logic grid [0:16383];
    wire [22:0] sum = accum + display_count;
    wire [13:0] cell_addr = {row,col};

    // Min distance from (0,0) to a 100 mm cell in the centered grid.
    function automatic [6:0] offset_cells(input logic [6:0] v);
        offset_cells = v < 64 ? 63-v : v-64;
    endfunction
    always_ff @(posedge clk) begin
        if (state == CLEAR) grid[clear_addr] <= 0;
        else if (state == MARK && in_grid) grid[cell_addr] <= 1;
        occupied <= grid[grid_addr];
    end

    assign req = state == FETCH || state == STORE || state == READ_POINT;
    assign we = state == STORE;
    assign addr = we ? BASE + selected : state == READ_POINT ? (DIRECT ? 0 : BASE) + cursor : index;
    assign valid = state == SEND;
    assign last = valid && cursor == display_count-1;
    assign rejected = state == ERROR;

    always_ff @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            scene_valid <= 0;
            display_count <= 0;
        end else case (state)
            IDLE: if (start) begin
                index <= 0;
                selected <= 0;
                accum <= 0;
                blocked <= 0;
                clear_addr <= 0;
                display_count <= DIRECT || count < LIMIT ? count : LIMIT;
                state <= count == 0 ? ERROR : CLEAR;
            end
            CLEAR: begin
                clear_addr <= clear_addr + 1'b1;
                if (&clear_addr) state <= FETCH;
            end
            FETCH: if (ack) begin
                wdata <= rdata;
                x <= $signed(rdata[63:48]);
                y <= $signed(rdata[47:32]);
                z <= $signed(rdata[31:16]);
                state <= BIN;
            end
            BIN: begin
                in_grid <= x >= -6400 && x < 6400 && y >= -6400 && y < 6400
                           && z > 200 && z < 1500;
                col <= $unsigned(x + 17'sd6400) / 100;
                row <= $unsigned(y + 17'sd6400) / 100;
                state <= MARK;
            end
            MARK: begin
                if (in_grid && offset_cells(row) + offset_cells(col) < 3)
                    blocked <= 1;
                if (DIRECT) state <= ADVANCE;
                else if (sum >= count) begin
                    accum <= sum - count;
                    state <= STORE;
                end else begin
                    accum <= sum;
                    state <= ADVANCE;
                end
            end
            STORE: if (ack) begin
                selected <= selected + 1'b1;
                state <= ADVANCE;
            end
            ADVANCE: begin
                index <= index + 1'b1;
                state <= index == count-1 ? PUBLISH : FETCH;
            end
            PUBLISH: if ((REQUIRE_SPAWN && blocked) || (!DIRECT && selected != display_count)) state <= ERROR;
            else begin
                scene_valid <= 1;
                state <= READY;
            end
            READY: if (frame_start) begin
                cursor <= 0;
                state <= READ_POINT;
            end else if (withdraw) begin
                scene_valid <= 0;
                state <= IDLE;
            end
            READ_POINT: if (ack) begin
                data <= rdata;
                state <= SEND;
            end
            SEND: if (ready) begin
                cursor <= cursor + 1'b1;
                state <= last ? READY : READ_POINT;
            end
            default: state <= ERROR;
        endcase
    end
endmodule
