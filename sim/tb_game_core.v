// Plays a scripted round on game_core and dumps every rendered frame.
//
// Each frame goes to out/game_s<SCEN>_f<NN>.txt: one header line with the
// exact renderer inputs and its hit/pick results, then 76,800 pixels in hex,
// then the 2,048 figure colours after the render.
// sim/check_game.py re-renders each one with tools/game_model.py and demands
// identical pixels. The game rules themselves are checked here with asserts.
//
//   SCEN = 0  full round: pick a colour, walk, place the figure, paint a spot
//             on it, hand over, miss, find, new round whitens the figure
//   SCEN = 1  walk into a wall, then slide along it
`timescale 1ns / 1ps
module tb_game_core;
    parameter SCEN    = 0;
    parameter SPAWN_X = 900;
    parameter SPAWN_Y = 1400;

    localparam CENTER = 120 * 320 + 160;

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg btn_u = 0, btn_d = 0, btn_l = 0, btn_r = 0, btn_c = 0;
    reg signed [8:0] m_dx = 0, m_dy = 0;
    reg m_valid = 0, m_left = 0, m_right = 0;
    wire [3:0] vga_r, vga_g, vga_b;
    wire vga_hs, vga_vs, vga_de;
    wire [1:0] phase, shots;
    wire [7:0] secs;
    wire body_en;
    wire [11:0] paint;

    game_core #(
        .PT_FILE0("../data/room_0.mem"), .PT_FILE1("../data/room_1.mem"),
        .PT_FILE2("../data/room_2.mem"), .PT_FILE3("../data/room_3.mem"),
        .BODY_FILE("../data/body.mem"), .SIN_FILE("../data/sin1024.mem"),
        .SPAN_FILE("../data/splat_span.mem"),
        .SPAWN_X(SPAWN_X), .SPAWN_Y(SPAWN_Y), .STEP_MM(75)  // 150 mm per 30 Hz update
    ) u (
        .clk(clk), .rst(rst),
        .btn_u(btn_u), .btn_d(btn_d), .btn_l(btn_l), .btn_r(btn_r), .btn_c(btn_c),
        .m_dx(m_dx), .m_dy(m_dy), .m_valid(m_valid), .m_left(m_left), .m_right(m_right),
        .vga_r(vga_r), .vga_g(vga_g), .vga_b(vga_b),
        .vga_hs(vga_hs), .vga_vs(vga_vs), .vga_de(vga_de),
        .phase(phase), .shots(shots), .secs(secs), .body_en(body_en), .paint(paint)
    );

    integer errors = 0;
    task check(input cond, input [8*48-1:0] what);
        if (!cond) begin
            errors = errors + 1;
            $display("CHECK FAILED: %0s  (t=%0t)", what, $time);
        end
    endtask

    // ---- dump every rendered frame ----
    integer frame = 0, fd, i;
    integer rcyc = 0, rmax = 0;   // cycles per render; 1,666,667 = one 60 Hz refresh
    always @(posedge clk)
        if (u.rend_start) rcyc = 0;
        else begin
            rcyc = rcyc + 1;
            if (u.rend_done && rcyc > rmax) rmax = rcyc;
        end
    // fixed 30 fps: every game update comes at least two refreshes after the last
    always @(posedge clk)
        if (!rst && u.fstate == 1 && u.vs_cnt < 2) begin
            errors = errors + 1;
            $display("CHECK FAILED: game update after %0d refresh(es), want >= 2  (t=%0t)", u.vs_cnt, $time);
        end
    reg [8*64-1:0] fname;
    always @(posedge clk) if (u.rend_done) begin
        $sformat(fname, "out/game_s%0d_f%02d.txt", SCEN, frame);
        fd = $fopen(fname, "w");
        $fdisplay(fd, "%0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d %0d",
            u.u_render.cam_x, u.u_render.cam_y, u.u_render.cam_z,
            u.sin_y, u.cos_y, u.sin_p, u.cos_p,
            u.body_en, u.body_x, u.body_y, u.u_render.body_z, u.paint,
            u.u_render.col_ax, u.u_render.col_ay, u.u_render.col_bx, u.u_render.col_by,
            u.u_render.col_zlo, u.u_render.col_zhi,
            u.hit_a, u.hit_b, u.pick_body,
            u.body_clr, u.brush_en, u.br_ox, u.br_oy, u.br_oz,
            u.pick_ox, u.pick_oy, u.pick_oz);
        for (i = 0; i < 76800; i = i + 1)
            $fdisplay(fd, "%03x", u.front ? u.u_fb0.peek(i) : u.u_fb1.peek(i));
        for (i = 0; i < 2048; i = i + 1)
            $fdisplay(fd, "%03x", u.u_render.body_col[i]);
        $fclose(fd);
        frame = frame + 1;
    end

    task wait_frames(input integer n);
        integer target;
        begin
            target = frame + n;
            while (frame < target) @(posedge clk);
            repeat (4) @(posedge clk);
        end
    endtask

    task mouse(input integer dx, input integer dy);
        begin
            @(posedge clk); m_dx <= dx; m_dy <= dy; m_valid <= 1;
            @(posedge clk); m_valid <= 0;
        end
    endtask

    task click_left;  begin @(posedge clk); m_left  <= 1; repeat (8) @(posedge clk); m_left  <= 0; end endtask
    task click_right; begin @(posedge clk); m_right <= 1; repeat (8) @(posedge clk); m_right <= 0; end endtask
    task press_c;     begin @(posedge clk); btn_c   <= 1; repeat (8) @(posedge clk); btn_c   <= 0; end endtask

    // ---- capture one VGA frame from the pins (pixels are sampled right after ce) ----
    integer vfd, vcount;
    reg     vcap = 0;
    always @(posedge clk) if (vcap && u.u_vga.div == 0 && vga_de) begin
        $fdisplay(vfd, "%x%x%x", vga_r, vga_g, vga_b);
        vcount = vcount + 1;
    end
    task capture_vga(input [8*32-1:0] name);
        begin
            @(negedge vga_vs);
            vfd = $fopen(name, "w"); vcount = 0; vcap = 1;
            @(negedge vga_vs);
            vcap = 0; $fclose(vfd);
            check(vcount == 640 * 480, "VGA frame has 640x480 active pixels");
        end
    endtask

    wire [11:0] front_center = u.front ? u.u_fb1.peek(CENTER) : u.u_fb0.peek(CENTER);
    integer x_before, y_before, n_painted, n_white, k;
    reg [11:0] brush;
    task count_colours;
        begin
            n_painted = 0; n_white = 0;
            for (k = 0; k < 2048; k = k + 1) begin
                if (u.u_render.body_col[k] == brush)   n_painted = n_painted + 1;
                if (u.u_render.body_col[k] == 12'hFFF) n_white   = n_white + 1;
            end
        end
    endtask

    initial begin
        repeat (20) @(posedge clk);
        rst <= 0;
        wait_frames(3);

        if (SCEN == 0) begin
            // pick up the colour under the crosshair as the brush
            check(paint == 12'hFFF, "brush starts white");
            click_left;
            wait_frames(2);
            check(paint == front_center && paint != 12'hFFF, "brush = colour under crosshair");
            brush = paint;

            // walk forward, straight along +X
            btn_u <= 1; wait_frames(8); btn_u <= 0; wait_frames(2);
            check(u.pos_x >= SPAWN_X + 7 * 150 && u.pos_y == SPAWN_Y, "walked forward along +X");

            // seeker cannot be called in before the body is placed
            click_right; wait_frames(2);
            check(phase == 0, "no hand-over without a body");

            press_c; wait_frames(2);
            check(body_en && u.body_x == u.pos_x && u.body_y == u.pos_y, "body placed at the player");

            // step back and look down at the 30 cm figure
            btn_d <= 1; wait_frames(4); btn_d <= 0;
            repeat (6) mouse(0, -236);
            wait_frames(2);
            check(u.pick_body, "crosshair on the figure after stepping back");
            count_colours;
            check(n_white == 2048, "figure still white before painting");

            // left click on the figure paints a spot with the brush colour
            click_left; wait_frames(2);
            count_colours;
            check(paint == brush, "painting does not change the brush");
            check(n_painted > 10 && n_painted + n_white == 2048 && n_white > 1500,
                  "a spot of the figure took the brush colour");
            capture_vga("out/vga_hide.txt");

            click_right; wait_frames(2);
            check(phase == 1 && shots == 3, "seek phase started with 3 shots");
            check(u.pos_x == SPAWN_X && u.pos_y == SPAWN_Y, "seeker starts at the spawn point");
            repeat (4) mouse(0, -250);   // look down toward the figure

            // look away and fire: a miss
            mouse(200, 0); mouse(200, 0); mouse(200, 0);
            wait_frames(2);
            check(!u.pick_body, "looking away: crosshair off the body");
            click_left; wait_frames(2);
            check(phase == 1 && shots == 2, "a miss costs one shot");
            capture_vga("out/vga_seek.txt");

            // look back and fire: found
            mouse(-200, 0); mouse(-200, 0); mouse(-200, 0);
            wait_frames(2);
            check(u.pick_body, "looking back: crosshair on the body");
            click_left; wait_frames(2);
            check(phase == 2, "hit ends the round as FOUND");

            // pitch clamps, and BTNC starts a new round
            repeat (12) mouse(0, 255);
            wait_frames(2);
            check(u.pitch == 200, "pitch clamps at +200");
            press_c; wait_frames(2);
            check(phase == 0 && !body_en && paint == 12'hFFF, "BTNC starts a new round");
            check(u.pitch == 0 && u.pos_x == SPAWN_X, "new round respawns the player");
            count_colours;
            check(n_white == 2048, "new round whitens the figure");
        end else begin
            // walk into the east wall (x = 6000)
            btn_u <= 1; wait_frames(8);
            x_before = u.pos_x;
            check(u.pos_x >= 5400 && u.pos_x <= 5750, "stopped about R_HIT short of the wall");
            wait_frames(3);
            check(u.pos_x == x_before, "stays put while pushing into the wall");
            // strafe right (toward -Y) while still pushing: slides along the wall
            y_before = u.pos_y;
            btn_r <= 1; wait_frames(4); btn_r <= 0; btn_u <= 0; wait_frames(2);
            check(u.pos_x == x_before && u.pos_y <= y_before - 4 * 150, "slides along the wall");
        end

        check(rmax < 2 * 1666667, "every render fits in one 30 Hz frame");
        if (errors == 0) $display("PASS: scenario %0d, %0d frames, longest render %0d cycles", SCEN, frame, rmax);
        else             $display("FAIL: scenario %0d, %0d check(s) failed", SCEN, errors);
        $finish;
    end

    initial begin
        // 4 s of simulated time (about 2.5 s are needed at 30 fps); one 4e9 literal
        // would overflow the 32-bit integer a plain delay is parsed as
        repeat (4) #1_000_000_000;
        $display("FAIL: timeout");
        $finish;
    end
endmodule

// Parameterised wrappers, so the run script needs no command-line generics.
module tb_game_round;
    tb_game_core #(.SCEN(0)) t ();
endmodule

module tb_game_wall;
    tb_game_core #(.SCEN(1), .SPAWN_X(5200), .SPAWN_Y(2500)) t ();
endmodule
