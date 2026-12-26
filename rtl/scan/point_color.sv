// Colours one scan's points from the photos photo_store took during that scan.
// Runs once a scan is complete and before height_align, while the points are still
// in the scanner's own frame (sensor at Z = HEIGHT on the turntable axis), and owns
// the memory while busy. Each point is read, projected into the nearest photo and
// written back with the pixel's colour:
//   bits 15:4  RGB444 of the pixel, 0 when no photo sees the point
//   bits 3:1   reflectivity, as before (bits 3:2 shade the uncoloured view)
//   bit  0     1: coloured
// The LiDAR range that bits 15:4 held is not used after capture.
//
// Camera: on the turntable axis, CAM_UP mm above the laser centre, looking out
// horizontally, the sensor's long side vertical. At turntable position p it faces
//   yaw0 + s * p * 360 / SPR   (s = +1 counter-clockwise from above, -1 clockwise)
// in the points' frame (0 = +X, 90 degrees = +Y). Angles are binary: 65536 per turn
// at the ports, 2^20 inside. Photo k was meant for position round(k * SPR / SHOTS),
// shot_pos is where it was really taken.
//
// Per point: CORDIC vectoring gives the azimuth and horizontal range, the nearest
// photo is picked, a CORDIC rotation turns the point into that camera, two divisions
// give the pixel. If the pixel is off the photo (or the photo is missing), the photo
// on the other side is tried once. No occlusion test: the camera is only CAM_UP mm
// from the laser, so what the LiDAR saw the camera sees too, except at close edges.
// The float reference is tools/color_model.py.
`timescale 1ns/1ps
module point_color #(
    parameter integer HEIGHT = 1300, CAM_UP = 70,
    parameter integer FOCAL_Q4 = 11547,      // focal length in 1/16 px (25 degrees over 320 px)
    parameter integer SPR = 4096, SHOTS = 26, PHOTOS = 16,
    parameter integer PHOTO_BASE = 3887104,  // photo k: FRAME_WORDS words from PHOTO_BASE + k*FRAME_WORDS
    parameter integer MAX_DELTA = 5461,      // 30 degrees: farther off the photo's axis is not tried
    parameter integer MIN_DEPTH = 50         // mm in front of the camera
) (
    input logic clk, rst, start,
    input logic [21:0] first, count,         // points [first,count)
    input logic [15:0] yaw0,
    input logic clockwise,
    input logic rotate_ccw,                  // sensor image turned counter-clockwise to stand up
    output logic [3:0] shot,                 // photo looked up: shot_ok and shot_pos belong to it
    input logic shot_ok,
    input logic [15:0] shot_pos,
    output logic req, we,
    output logic [21:0] addr,
    output logic [63:0] wdata,
    input logic ack,
    input logic [63:0] rdata,
    output logic done,
    output logic [21:0] colored              // points coloured in the last run
);
    localparam integer FRAME_WORDS = 320 * 240 / 4;
    localparam longint PHI_SCALE = (64'd1 << 36) / SPR;  // position -> 2^20 per turn, times 2^16
    localparam integer K2 = 44430;                       // CORDIC gain squared, Q14
    localparam integer MIN_DD = MIN_DEPTH * 16 * 2712 / 1000;
    localparam integer ITER = 18, DBITS = 37;
    typedef enum logic [3:0] {IDLE, FETCH, VECTOR, PICK, LOOKUP, ROTATE, DIV_U, DIV_V,
                              PIXEL, READ_PIXEL, STORE, NEXT} state_t;
    state_t state;

    function automatic signed [20:0] atan_step(input logic [4:0] n);
        case (n)
            0: atan_step = 131072;  1: atan_step = 77376;  2: atan_step = 40884;
            3: atan_step = 20753;   4: atan_step = 10417;  5: atan_step = 5213;
            6: atan_step = 2607;    7: atan_step = 1304;   8: atan_step = 652;
            9: atan_step = 326;     10: atan_step = 163;   11: atan_step = 81;
            12: atan_step = 41;     13: atan_step = 20;    14: atan_step = 10;
            15: atan_step = 5;      16: atan_step = 3;     17: atan_step = 1;
            default: atan_step = 0;
        endcase
    endfunction

    logic [21:0] index;
    logic [63:0] word;
    logic [4:0] i;
    logic signed [24:0] cx, cy;              // CORDIC vector, mm * 16
    logic signed [20:0] cz;                  // CORDIC angle, 2^20 per turn
    logic [19:0] azimuth;
    logic signed [24:0] up;                  // mm * 16 * K^2 above the camera
    logic [3:0] other;                       // second photo to try
    logic second;                            // trying it
    logic signed [24:0] radius;              // K * range * 16 after vectoring
    logic [DBITS-1:0] num;
    logic [26:0] rem;
    logic [26:0] den;
    logic [5:0] bit_n;
    logic [15:0] qu, qv;                     // quarter pixels, saturated
    logic neg_u, neg_v;
    logic [11:0] rgb;
    logic hit;
    logic [1:0] lane;

    wire signed [15:0] px = word[63:48], py = word[47:32], pz = word[31:16];
    // Which photo's slot the azimuth falls in, counted in the turning direction.
    wire [15:0] rel = clockwise ? yaw0 - azimuth[19:4] : azimuth[19:4] - yaw0;
    wire [31:0] slots = 32'(rel) * SHOTS;   // 65536 per slot
    wire [31:0] rounded = slots + 32'd32768;
    wire [4:0] slot_raw = rounded[20:16];
    wire [4:0] slot = slot_raw >= SHOTS ? slot_raw - 5'(SHOTS) : slot_raw;
    // Past the slot's centre: the neighbour on that side is the second choice.
    wire late = !slots[15];
    wire [4:0] next_slot = slot == SHOTS-1 ? 5'd0 : slot + 1'b1;
    wire [4:0] prev_slot = slot == 0 ? 5'(SHOTS-1) : slot - 1'b1;
    wire [4:0] side = late ? next_slot : prev_slot;
    // Heading of the photo and the point's angle off its axis.
    wire [51:0] phi_full = 52'(shot_pos) * 52'(PHI_SCALE);
    wire [19:0] phi = phi_full[35:16];
    wire [19:0] heading = {yaw0,4'd0} + (clockwise ? -phi : phi);
    wire signed [19:0] delta = azimuth - heading;
    wire in_reach = delta <= MAX_DELTA * 16 && delta >= -MAX_DELTA * 16;
    // Pixel in the upright photo (240 x 320, quarter pixels from its corner), then
    // in the sensor's 320 x 240 image.
    wire signed [17:0] col4 = 18'sd480 + (neg_u ? 18'(qu) : -18'(qu));
    wire signed [17:0] row4 = 18'sd640 - (neg_v ? -18'(qv) : 18'(qv));
    wire [8:0] col = 9'(col4 >>> 2), row = 9'(row4 >>> 2);
    wire on_photo = col4 >= 0 && col4 < 960 && row4 >= 0 && row4 < 1280;
    wire [8:0] sensor_x = rotate_ccw ? 9'd319 - row : row;
    wire [8:0] sensor_y = rotate_ccw ? col : 9'd239 - col;
    wire [16:0] pixel = 17'(sensor_y) * 320 + 17'(sensor_x);
    wire [15:0] rgb565 = rdata[lane*16 +: 16];

    assign req = state == FETCH || state == READ_PIXEL || state == STORE;
    assign we = state == STORE;
    assign wdata = hit ? {word[63:16], rgb, word[3:1], 1'b1} : {word[63:16], 12'd0, word[3:1], 1'b0};

    always_ff @(posedge clk) begin
        done <= 0;
        if (rst) begin
            state <= IDLE;
            colored <= 0;
        end else case (state)
            IDLE: if (start) begin
                index <= first;
                colored <= 0;
                if (first == count) done <= 1;
                else begin
                    addr <= first;
                    state <= FETCH;
                end
            end
            FETCH: if (ack) begin
                word <= rdata;
                // Into the right half-plane, then vector onto +X.
                cx <= $signed(rdata[63:48]) < 0 ? -(25'($signed(rdata[63:48])) <<< 4)
                                                : 25'($signed(rdata[63:48])) <<< 4;
                cy <= $signed(rdata[63:48]) < 0 ? -(25'($signed(rdata[47:32])) <<< 4)
                                                : 25'($signed(rdata[47:32])) <<< 4;
                cz <= $signed(rdata[63:48]) < 0 ? 21'sd524288 : 21'sd0;
                up <= 25'(((48'($signed(rdata[31:16])) - (HEIGHT + CAM_UP)) * K2) >>> 10);
                i <= 0;
                second <= 0;
                hit <= 0;
                state <= VECTOR;
            end
            VECTOR: begin
                if (cy > 0) begin
                    cx <= cx + (cy >>> i);
                    cy <= cy - (cx >>> i);
                    cz <= cz + atan_step(i);
                end else begin
                    cx <= cx - (cy >>> i);
                    cy <= cy + (cx >>> i);
                    cz <= cz - atan_step(i);
                end
                i <= i + 1'b1;
                if (i == ITER-1) state <= PICK;
            end
            PICK: begin
                azimuth <= cz[19:0];
                radius <= cx;
                state <= LOOKUP;
            end
            LOOKUP: begin
                // azimuth is settled here; shot follows the slot or the second choice.
                if (!second) begin
                    shot <= slot < PHOTOS ? 4'(slot) : 4'd0;
                    other <= side < PHOTOS ? 4'(side) : 4'd0;
                    second <= 1'b0;
                end
                state <= ROTATE;
                i <= 0;
                bit_n <= 0;
            end
            ROTATE: begin
                if (i == 0) begin
                    // shot_pos is valid one cycle after shot changed.
                    if (!shot_ok || (!second && slot >= PHOTOS) || (second && side >= PHOTOS)
                        || !in_reach) begin
                        state <= PIXEL;           // not seen: PIXEL moves on
                        qu <= 16'hffff;
                    end else begin
                        cx <= radius;
                        cy <= 0;
                        cz <= delta;
                        i <= 1;
                    end
                end else begin
                    if (cz >= 0) begin
                        cx <= cx - (cy >>> (i-1));
                        cy <= cy + (cx >>> (i-1));
                        cz <= cz - atan_step(i-1);
                    end else begin
                        cx <= cx + (cy >>> (i-1));
                        cy <= cy - (cx >>> (i-1));
                        cz <= cz + atan_step(i-1);
                    end
                    i <= i + 1'b1;
                    if (i == ITER) begin
                        state <= DIV_U;
                    end
                end
            end
            DIV_U, DIV_V: begin
                if (bit_n == 0) begin
                    // cx: depth, cy: to the left (both * 16 * K^2)
                    if (state == DIV_U && cx <= MIN_DD) begin
                        qu <= 16'hffff;
                        state <= PIXEL;
                    end else begin
                        if (state == DIV_U) begin
                            neg_u <= cy < 0;
                            num <= DBITS'(cy < 0 ? -cy : cy) * FOCAL_Q4;
                        end else begin
                            neg_v <= up < 0;
                            num <= DBITS'(up < 0 ? -up : up) * FOCAL_Q4;
                        end
                        den <= 27'(cx) <<< 2;
                        rem <= 0;
                        bit_n <= 1;
                    end
                end else begin
                    // Restoring division, one quotient bit per clock; num becomes the quotient.
                    if ({rem[25:0], num[DBITS-1]} >= den) begin
                        rem <= {rem[25:0], num[DBITS-1]} - den;
                        num <= {num[DBITS-2:0], 1'b1};
                    end else begin
                        rem <= {rem[25:0], num[DBITS-1]};
                        num <= {num[DBITS-2:0], 1'b0};
                    end
                    if (bit_n == DBITS) begin
                        bit_n <= 0;
                        state <= state == DIV_U ? DIV_V : PIXEL;
                    end else bit_n <= bit_n + 1'b1;
                end
                if (state == DIV_U && bit_n == DBITS)
                    qu <= {num[DBITS-2:0], {rem[25:0], num[DBITS-1]} >= den} > 65535 ? 16'hffff
                        : 16'({num[DBITS-2:0], {rem[25:0], num[DBITS-1]} >= den});
                if (state == DIV_V && bit_n == DBITS)
                    qv <= {num[DBITS-2:0], {rem[25:0], num[DBITS-1]} >= den} > 65535 ? 16'hffff
                        : 16'({num[DBITS-2:0], {rem[25:0], num[DBITS-1]} >= den});
            end
            PIXEL: begin
                if (qu != 16'hffff && qv != 16'hffff && on_photo) begin
                    addr <= 22'(PHOTO_BASE) + 22'(shot) * FRAME_WORDS + 22'(pixel[16:2]);
                    lane <= pixel[1:0];
                    state <= READ_PIXEL;
                end else if (!second) begin
                    // Try the photo on the other side once.
                    second <= 1;
                    shot <= other;
                    state <= LOOKUP;
                end else begin
                    addr <= index;
                    state <= STORE;
                end
            end
            READ_PIXEL: if (ack) begin
                rgb <= {rgb565[15:12], rgb565[10:7], rgb565[4:1]};
                hit <= 1;
                addr <= index;
                state <= STORE;
            end
            STORE: if (ack) begin
                if (hit) colored <= colored + 1'b1;
                state <= NEXT;
            end
            NEXT: begin
                if (index == count - 1) begin
                    done <= 1;
                    state <= IDLE;
                end else begin
                    index <= index + 1'b1;
                    addr <= index + 1'b1;
                    state <= FETCH;
                end
            end
            default: state <= IDLE;
        endcase
    end
endmodule
