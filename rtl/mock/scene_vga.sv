`timescale 1ns/1ps
// Render once at the scanner origin, yaw +15 degrees, pitch -22.5 degrees.
// Mirror writes into dual-clock scanout RAM; never display a partial frame.
module scene_vga (
    input wire clk, pixel_clk, rst, scene_valid, grayscale,
    output wire frame_start, ready,
    input wire valid, last,
    input wire [63:0] data,
    output wire [3:0] red, green, blue,
    output logic hs, vs,
    output logic rendered
);
    logic started, raw;
    wire done;
    assign frame_start = scene_valid && !started && !rst;
    always_ff @(posedge clk) begin
        if (rst) begin
            started <= 0;
            rendered <= 0;
        end else begin
            if (frame_start) begin
                started <= 1;
                raw <= grayscale;
            end
            if (done) rendered <= 1;
        end
    end
    wire we;
    wire [16:0] wa, ra;
    wire [11:0] wd, rd;
    // Diagnostic palette for the known synthetic scene. Only change RGB at
    // the renderer input. The DDR archive and display list retain intensity.
    wire signed [15:0] px = data[63:48], py = data[47:32], pz = data[31:16];
    wire [15:0] ax = px < 0 ? -px : px;
    wire [15:0] ay = py < 0 ? -py : py;
    wire [11:0] wall = ax >= ay ? 12'h467 : 12'h689;
    logic [11:0] color;
    always_comb begin
        if (raw) color = data[15:4];
        else if (!data[15]) color = pz >= 768 ? 12'hfd7 : ay >= 288 ? 12'hb53 : 12'he83;
        else if (pz < 128) color = (px[8] ^ py[8]) ? 12'h344 : 12'h455;
        else if (pz >= 2560) color = 12'habc;
        else color = pz >= 2048 ? wall + 12'h222 : wall;
    end
    game_render #(.STREAM(1)) renderer (
        .clk, .rst, .start(frame_start), .done,
        .cam_x(16'sd0), .cam_y(16'sd0), .cam_z(16'sd1300),
        .sin_y(16'sd4240), .cos_y(16'sd15826), .sin_p(-16'sd6270), .cos_p(16'sd15137),
        .body_en(1'b0), .body_x(16'd0), .body_y(16'd0), .body_z(16'd0),
        .body_clr(1'b0), .brush_en(1'b0), .br_ox(12'd0), .br_oy(12'd0),
        .br_oz(12'd0), .brush_rgb(12'd0), .col_ax(16'd0), .col_ay(16'd0),
        .col_bx(16'd0), .col_by(16'd0), .col_zlo(16'd0), .col_zhi(16'd0),
        .hit_a(), .hit_b(), .pick_body(), .pick_ox(), .pick_oy(), .pick_oz(),
        .pt_addr(), .pt_data({data[63:16],color,data[3:0]}),
        .stream_valid(valid), .stream_last(last),
        .stream_ready(ready), .body_addr(), .body_data(40'd0),
        .fb_we(we), .fb_addr(wa), .fb_data(wd), .fb_raddr(ra), .fb_rdata(rd));
    ram_qvga back (.clk, .we, .waddr(wa), .wdata(wd), .raddr(ra), .rdata(rd));

    (* ram_style="block" *) logic [11:0] front [0:76799];
    always_ff @(posedge clk) if (we) front[wa] <= wd;
    (* ASYNC_REG="TRUE" *) logic [1:0] reset_sync=3, done_sync=0;
    logic [9:0] x,y;
    logic show, visible;
    logic [11:0] rgb;
    wire [16:0] pixel_addr = y[8:1]*320 + x[9:1];
    always_ff @(posedge pixel_clk) begin
        reset_sync <= {reset_sync[0],rst};
        done_sync <= {done_sync[0],rendered};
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
