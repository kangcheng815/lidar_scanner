// point_color against tools/color_model.py: the model writes the points, the photo
// table and the settings; this bench runs them through point_color with a memory that
// answers after a random delay, logs for every point the photo word it read (or -1)
// and what it wrote back, and the model checks the log.
`timescale 1ns/1ps
module tb_color;
    localparam integer MAXN = 8192, PHOTO_BASE = 3887104;
    logic clk = 0, rst = 1, start = 0;
    always #5 clk = !clk;
    logic [63:0] points [0:MAXN-1];
    logic [19:0] shots [0:15];
    logic [23:0] cfg [0:3];
    logic [21:0] n;
    logic [15:0] yaw0;
    logic clockwise, rotate_ccw;
    wire [3:0] shot;
    wire shot_ok = shots[shot][16];
    wire [15:0] shot_pos = shots[shot][15:0];
    wire req, we, done;
    wire [21:0] addr, colored;
    wire [63:0] wdata;
    logic ack = 0;
    logic [63:0] rdata;
    logic [15:0] lfsr = 16'h1d2b;
    logic [3:0] wait_n = 0;

    point_color #(.PHOTO_BASE(PHOTO_BASE)) dut (
        .clk, .rst, .start, .first(22'd0), .count(n), .yaw0, .clockwise, .rotate_ccw,
        .shot, .shot_ok, .shot_pos, .req, .we, .addr, .wdata, .ack, .rdata, .done, .colored);

    function automatic logic [63:0] photo_word(input logic [21:0] a);
        logic [15:0] l = a[15:0];
        return {l, l ^ 16'h5a5a, ~l, 16'(l * 7 + 3)};
    endfunction

    // Memory: points below PHOTO_BASE, the photo pattern above.
    integer log_f, written = 0;
    integer last_photo = -1, last_lane = 0;
    always_ff @(posedge clk) begin
        lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        ack <= 0;
        if (req && !ack) begin
            if (wait_n == 0) wait_n <= 4'(lfsr[2:0]) + 1;
            else if (wait_n == 1) begin
                wait_n <= 0;
                ack <= 1;
                if (we) begin
                    if (addr >= n) $fatal(1, "write outside the points: %0d", addr);
                    points[addr] <= wdata;
                    $fwrite(log_f, "%0d %0d %0d %016x\n", addr, last_photo, last_lane, wdata);
                    last_photo <= -1;
                    written <= written + 1;
                end else if (addr >= PHOTO_BASE) begin
                    if (addr >= PHOTO_BASE + 16 * 19200) $fatal(1, "read past the photos: %0d", addr);
                    rdata <= photo_word(addr);
                    last_photo <= addr;
                    last_lane <= dut.lane;
                end else begin
                    if (addr >= n) $fatal(1, "read outside the points: %0d", addr);
                    rdata <= points[addr];
                end
            end else wait_n <= wait_n - 1;
        end
    end

    initial begin
        $readmemh("color_points.mem", points);
        $readmemh("color_shots.mem", shots);
        $readmemh("color_cfg.mem", cfg);
        n = cfg[0][21:0];
        yaw0 = cfg[1][15:0];
        clockwise = cfg[2][0];
        rotate_ccw = cfg[3][0];
        log_f = $fopen("color_log.txt", "w");
        repeat (5) @(posedge clk);
        rst <= 0;
        @(posedge clk);
        start <= 1;
        @(posedge clk);
        start <= 0;
        fork
            wait (done);
            begin
                #(64'd400 * n * 1000);
                $fatal(1, "point_color did not finish");
            end
        join_any
        disable fork;
        @(posedge clk);
        $fclose(log_f);
        if (written != n) $fatal(1, "%0d of %0d points written", written, n);
        $display("RTL: %0d points, %0d coloured", n, colored);
        $finish;
    end
endmodule
