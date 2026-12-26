`timescale 1ns/1ps
// Live view uses the game renderer and copies complete frames during VGA blanking.
module scene_vga #(parameter bit LIVE=0, parameter integer HEIGHT=1300) (
    input wire clk, pixel_clk, rst, scene_valid, grayscale,
    input wire small_dots,           // live: dots one pixel smaller, redraws at once
    input wire [5:0] yaw, pitch,
    output logic [5:0] displayed_yaw,
    output wire frame_start, ready,
    input wire valid, last,
    input wire [63:0] data,
    output wire [3:0] red, green, blue,
    output logic hs, vs,
    output logic rendered,           // a frame is on display, possibly of the previous scene
    output logic current             // the frame on display shows the present scene
);
    typedef enum logic [2:0] {WAIT_SCENE, LAUNCH, DRAW, WAIT_BLANK, COPY, DISPLAY} state_t;
    state_t state;
    logic [12:0] view_cfg;
    wire [12:0] requested = {small_dots,pitch,yaw};
    logic show, blank;
    (* ASYNC_REG="TRUE" *) logic [1:0] blank_sync=0;
    logic blank_prev;
    always_ff @(posedge clk) begin
        blank_sync <= {blank_sync[0],blank};
        blank_prev <= blank_sync[1];
    end
    wire done;
    logic [16:0] cursor, dest;
    logic writing;
    logic stale;                     // the scene was withdrawn after the last launch
    assign frame_start = state == LAUNCH && scene_valid && !rst;
    // 45 lines x 800 pixels x 3.25 UI clocks = 117000 clocks of blanking.
    // Copy 76800 pixels plus one RAM read cycle. Keep the old image while drawing.
    always_ff @(posedge clk) begin
        writing <= state == COPY;
        dest <= cursor;
        if (rst) begin
            state <= WAIT_SCENE;
            rendered <= 0;
            current <= 0;
            stale <= 0;
            displayed_yaw <= 0;
            writing <= 0;
            cursor <= 0;
        end else begin
        case (state)
            WAIT_SCENE: if (scene_valid) begin
                view_cfg <= requested;
                state <= LAUNCH;
            end
            LAUNCH: if (scene_valid) begin
                stale <= 0;
                state <= DRAW;
            end else state <= WAIT_SCENE;
            DRAW: if (done) begin
                if (LIVE) state <= WAIT_BLANK;
                else begin
                    rendered <= 1;
                    current <= 1;
                    state <= DISPLAY;
                end
            end
            WAIT_BLANK: if (blank_sync[1] && !blank_prev) begin
                cursor <= 0;
                state <= COPY;
            end
            COPY: begin
                if (cursor == 76799) begin
                    displayed_yaw <= view_cfg[5:0];
                    rendered <= 1;
                    current <= !stale;
                    state <= DISPLAY;
                end else cursor <= cursor + 1'b1;
            end
            DISPLAY: if (LIVE && (stale || requested != view_cfg)) state <= WAIT_SCENE;
            default: state <= WAIT_SCENE;
        endcase
        if (LIVE && !scene_valid) begin
            stale <= 1;
            current <= 0;
        end
        end
    end

    wire signed [15:0] sy, cy, sp, cp;
    if (LIVE) begin : camera
        // Sample every 16th entry of the game's Q14 sine table.
        logic signed [15:0] lut [0:1023];
        initial $readmemh("sin1024.mem",lut);
        wire [5:0] heading = view_cfg[5:0], tilt = view_cfg[11:6];
        assign sy = lut[{heading,4'b0}];
        assign cy = lut[{heading+6'd16,4'b0}];
        assign sp = lut[{tilt,4'b0}];
        assign cp = lut[{tilt+6'd16,4'b0}];
    end else begin : mock_camera
        assign sy = 16'sd4240;
        assign cy = 16'sd15826;
        assign sp = -16'sd6270;
        assign cp = 16'sd15137;
    end
    wire we;
    wire [16:0] wa, ra;
    wire [11:0] wd, rd;
    // Points arrive in sweep order. Compare the slope over four points (about
    // two degrees, so range noise does not dominate) to distinguish
    // horizontal surfaces without knowing the sensor's height above the floor.
    // Stage the deltas for one cycle; scene_prepare holds data until ready.
    wire draw_ready;
    logic sampled;
    logic [3:0] have;
    wire have_prev = have[3];
    logic [47:0] hist [0:3];
    wire [47:0] prev = hist[3];
    logic [16:0] dx, dy, dz;
    function automatic [16:0] delta(input signed [15:0] a, b);
        delta = a >= b ? a-b : b-a;
    endfunction
    always_ff @(posedge clk) begin
        if (rst || frame_start) begin
            sampled <= 0;
            have <= 0;
        end else if (valid && ready) begin
            hist[0] <= data[63:16];
            for (int k=1;k<4;k++) hist[k] <= hist[k-1];
            have <= {have[2:0],1'b1};
            sampled <= 0;
        end else if (valid && !sampled) begin
            dx <= delta(data[63:48],prev[47:32]);
            dy <= delta(data[47:32],prev[31:16]);
            dz <= delta(data[31:16],prev[15:0]);
            sampled <= 1;
        end
    end
    wire prepared = !LIVE || sampled;
    assign ready = draw_ready && prepared;
    wire flat_surface = have_prev && dx < 512 && dy < 512 &&
                        (dx > (dz << 1) || dy > (dz << 1));
    wire [3:0] tone = 4'd9 + {2'b00,data[3:2]};
    wire signed [15:0] px = data[63:48], py = data[47:32], pz = data[31:16];
    wire [15:0] ax = px < 0 ? -px : px;
    wire [15:0] ay = py < 0 ? -py : py;
    wire [11:0] wall = ax >= ay ? 12'h467 : 12'h689;
    logic [11:0] color;
    always_comb begin
        if (LIVE) begin
            // grayscale (live): photo colours where point_color found one (bit 0).
            if (grayscale && data[0]) color = data[15:4];
            else if (flat_surface && pz < HEIGHT)
                color = {tone-4'd2,tone-4'd3,tone-4'd4};
            else if (flat_surface)
                color = {tone+4'd2,tone+4'd2,tone+4'd1};
            else color = {tone-4'd1,tone,tone+4'd1};
        end
        else if (grayscale) color = data[15:4];
        else if (!data[15]) color = pz >= 768 ? 12'hfd7 : ay >= 288 ? 12'hb53 : 12'he83;
        else if (pz < 128) color = (px[8] ^ py[8]) ? 12'h344 : 12'h455;
        else if (pz >= 2560) color = 12'habc;
        else color = pz >= 2048 ? wall + 12'h222 : wall;
    end
    game_render #(.STREAM(1), .ANGULAR_SPLATS(LIVE), .CEIL_BG(LIVE ? 12'h234 : 12'h998),
                  .FLOOR_BG(LIVE ? 12'h234 : 12'h753)) renderer (
        .clk, .rst, .start(frame_start), .done,
        .cam_x(16'sd0), .cam_y(16'sd0), .cam_z(HEIGHT[15:0]),
        .dot_trim(view_cfg[12]), .sin_y(sy), .cos_y(cy), .sin_p(sp), .cos_p(cp),
        .body_en(1'b0), .body_x(16'd0), .body_y(16'd0), .body_z(16'd0),
        .body_clr(1'b0), .brush_en(1'b0), .br_ox(12'd0), .br_oy(12'd0),
        .br_oz(12'd0), .brush_rgb(12'd0), .col_ax(16'd0), .col_ay(16'd0),
        .col_bx(16'd0), .col_by(16'd0), .col_zlo(16'd0), .col_zhi(16'd0),
        .hit_a(), .hit_b(), .pick_body(), .pick_ox(), .pick_oy(), .pick_oz(),
        .pt_addr(), .pt_data({data[63:16],color,(LIVE ? 4'd0 : data[3:0])}),
        .stream_valid(valid && prepared), .stream_last(last),
        .stream_ready(draw_ready), .body_addr(), .body_data(40'd0),
        .fb_we(we), .fb_addr(wa), .fb_data(wd), .fb_raddr(ra), .fb_rdata(rd));
    ram_qvga back (.clk, .we, .waddr(wa), .wdata(wd), .raddr(LIVE && state == COPY ? cursor : ra), .rdata(rd));

    (* ram_style="block" *) logic [11:0] front [0:76799];
    always_ff @(posedge clk) begin
        if (LIVE) begin
            if (writing) front[dest] <= rd;
        end else if (we) front[wa] <= wd;
    end
    (* ASYNC_REG="TRUE" *) logic [1:0] reset_sync=3, done_sync=0;
    logic [9:0] x,y;
    logic visible;
    logic [11:0] rgb;
    wire [16:0] pixel_addr = y[8:1]*320 + x[9:1];
    always_ff @(posedge pixel_clk) begin
        reset_sync <= {reset_sync[0],rst};
        done_sync <= {done_sync[0],rendered};
        blank <= !reset_sync[1] && y >= 480;
        if (reset_sync[1]) begin
            x <= 0;
            y <= 0;
            show <= 0;
        end else if (x == 799) begin
            x <= 0;
            y <= y == 524 ? 0 : y+1'b1;
            if (y == 524) show <= done_sync[1];
        end else x <= x+1'b1;
        if (x < 640 && y < 480 && show) rgb <= front[pixel_addr];
        visible <= x < 640 && y < 480 && show;
        hs <= !(x >= 656 && x < 752);
        vs <= !(y >= 490 && y < 492);
    end
    assign {red,green,blue} = visible ? rgb : 12'd0;
endmodule
