// Camouflage hide-and-seek on a scanned point cloud: everything except the
// board I/O (buttons are already debounced here, the mouse already decoded).
//
// Two players share the board, one after the other:
//   HIDE     The hider walks the scene in first person and dresses up a
//            small (30 cm) figure. BTNC stands the figure where the hider is;
//            it can be moved again. Mouse-left with the crosshair on the
//            scene picks up the colour there (the brush, shown top left);
//            with the crosshair on the figure it paints a BRUSH_R spot of the
//            figure in the brush colour. The figure starts white.
//            Mouse-right hands over to the seeker.
//   SEEK     The view returns to the spawn point. The seeker has SEEK_SECS
//            seconds and SHOTS shots. Mouse-left fires: if the crosshair is
//            on the body the seeker wins, otherwise a shot is used up.
//   FOUND / ESCAPED   Result is shown until BTNC starts a new round.
//
// Controls: btn_u/d = forward/back, btn_l/r = strafe (the WASD keys),
// mouse X = yaw, mouse Y = pitch.
//
// Frame loop: wait for vertical blanking -> swap buffers -> update the game
// -> look up sines -> compute where the player wants to go -> render. The
// renderer reports whether that candidate position touches the scene, and
// the move is applied (or not) on the next update. The loop runs at a fixed
// 60/FRAME_DIV Hz (30 Hz by default): buffers swap only every FRAME_DIV-th
// refresh. If a render ever runs later than that, the step is scaled by the
// number of refreshes that actually passed.
`timescale 1ns / 1ps
module game_core #(
    parameter PT_FILE0    = "room_0.mem",   // scene, split as in pt_rom.v
    parameter PT_FILE1    = "room_1.mem",
    parameter PT_FILE2    = "room_2.mem",
    parameter PT_FILE3    = "room_3.mem",
    parameter BODY_FILE   = "body.mem",
    parameter SIN_FILE    = "sin1024.mem",
    parameter SPAN_FILE   = "splat_span.mem",
    parameter SPAWN_X     = 900,     // mm
    parameter SPAWN_Y     = 1400,
    parameter SPAWN_YAW   = 0,       // 1/1024 turn, 0 = +X, counter-clockwise
    parameter FLOOR_Z     = 0,
    parameter EYE_H       = 1300,    // eye height above the floor, mm
    parameter FRAME_DIV   = 2,       // 60 Hz refreshes per game frame (1..3): 2 = 30 fps
    parameter STEP_MM     = 33,      // walking step per 60 Hz refresh (2 m/s)
    parameter R_HIT       = 300,     // collision radius, mm
    parameter COL_ZLO     = 200,     // scene points this far above the floor block the player
    parameter COL_ZHI     = 1500,
    parameter SPLAT_K     = 20000,
    parameter BODY_K      = 2000,    // splat size of the figure's points
    parameter BRUSH_R     = 35,      // paint brush radius on the figure, mm
    parameter MOUSE_SHIFT = 3,       // yaw/pitch unit = 2^MOUSE_SHIFT mouse counts
    parameter PITCH_MAX   = 200,     // +-70 degrees
    parameter SEEK_SECS   = 90,      // at most 255
    parameter SHOTS       = 3        // at most 3
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        btn_u, btn_d, btn_l, btn_r, btn_c,
    input  wire signed [8:0] m_dx, m_dy,
    input  wire        m_valid,
    input  wire        m_left, m_right,
    output wire [3:0]  vga_r, vga_g, vga_b,
    output wire        vga_hs, vga_vs, vga_de,
    output reg  [1:0]  phase,
    output reg  [1:0]  shots,
    output reg  [7:0]  secs,
    output reg         body_en,
    output reg  [11:0] paint
);
    localparam PH_HIDE = 2'd0, PH_SEEK = 2'd1, PH_FOUND = 2'd2, PH_ESCAPED = 2'd3;
    localparam AW = MOUSE_SHIFT + 10;                  // yaw accumulator width
    localparam signed [15:0] PITCH_LIM = PITCH_MAX << MOUSE_SHIFT;

    // ------------------------------------------------------------ ROMs
    localparam N_POINTS = 32768, PT_AW = 15, N_BODY = 2048, BODY_AW = 11;
    wire [PT_AW-1:0]   pt_addr;
    wire [63:0]        pt_q;
    pt_rom #(.FILE0(PT_FILE0), .FILE1(PT_FILE1), .FILE2(PT_FILE2), .FILE3(PT_FILE3))
        u_pts (.clk(clk), .addr(pt_addr), .q(pt_q));

    // the small tables live in LUTs; block RAM is kept for the frame buffers
    (* rom_style = "distributed" *) reg [39:0] body_rom [0:N_BODY-1];
    (* rom_style = "distributed" *) reg [15:0] sin_rom  [0:1023];
    initial begin
        $readmemh(BODY_FILE, body_rom);
        $readmemh(SIN_FILE, sin_rom);
    end
    wire [BODY_AW-1:0] body_addr;
    reg  [39:0]        body_q;
    reg  [9:0]         sin_addr;
    reg  signed [15:0] sin_q;
    always @(posedge clk) begin
        body_q <= body_rom[body_addr];
        sin_q  <= sin_rom[sin_addr];
    end

    // ------------------------------------------------------------ framebuffers
    reg         front;            // buffer being displayed; the other is drawn
    wire        fb_we;
    wire [16:0] fb_waddr, fb_raddr, vga_addr;
    wire [11:0] fb_wdata;
    wire [11:0] fb0_q, fb1_q;
    // the front buffer is read by the VGA scan-out, the back one by the renderer
    ram_qvga #(.WIDTH(12)) u_fb0 (
        .clk(clk), .we(fb_we && front), .waddr(fb_waddr), .wdata(fb_wdata),
        .raddr(front ? fb_raddr : vga_addr), .rdata(fb0_q)
    );
    ram_qvga #(.WIDTH(12)) u_fb1 (
        .clk(clk), .we(fb_we && !front), .waddr(fb_waddr), .wdata(fb_wdata),
        .raddr(front ? vga_addr : fb_raddr), .rdata(fb1_q)
    );

    // ------------------------------------------------------------ VGA + HUD
    wire        frame_tick;
    wire [11:0] center_rgb;
    vga_game u_vga (
        .clk(clk), .rst(rst),
        .fb_addr(vga_addr), .fb_q(front ? fb1_q : fb0_q),
        .phase(phase), .paint(paint), .shots(shots), .secs(secs),
        .frame_tick(frame_tick), .center_rgb(center_rgb),
        .vga_r(vga_r), .vga_g(vga_g), .vga_b(vga_b),
        .vga_hs(vga_hs), .vga_vs(vga_vs), .vga_de(vga_de)
    );

    // ------------------------------------------------------------ player state
    reg signed [15:0] pos_x, pos_y;        // feet, mm
    reg [AW-1:0]      yaw_acc;             // yaw in the top 10 bits
    reg signed [15:0] pitch_acc;           // pitch << MOUSE_SHIFT
    reg [9:0]         yaw;                 // latched once per frame
    reg signed [9:0]  pitch;
    reg signed [15:0] sin_y, cos_y, sin_p, cos_p;
    reg signed [15:0] cand_ax, cand_by;    // x-only and y-only candidate moves
    reg signed [15:0] body_x, body_y;
    reg               body_clr;            // whiten the figure during the next render
    reg               brush_en;            // paint a spot during the next render
    reg signed [11:0] br_ox, br_oy, br_oz;
    wire signed [11:0] pick_ox, pick_oy, pick_oz;

    wire signed [15:0] pitch_next = pitch_acc + m_dy;
    localparam signed [15:0] FLOOR_Z16 = FLOOR_Z;
    localparam signed [15:0] EYE_Z     = FLOOR_Z + EYE_H;
    localparam signed [15:0] COL_LO    = FLOOR_Z + COL_ZLO;
    localparam signed [15:0] COL_HI    = FLOOR_Z + COL_ZHI;

    // ------------------------------------------------------------ renderer
    reg  rend_start;
    wire rend_done, hit_a, hit_b, pick_body;
    game_render #(
        .N_POINTS(N_POINTS), .PT_AW(PT_AW), .N_BODY(N_BODY), .BODY_AW(BODY_AW),
        .SPLAT_K(SPLAT_K), .BODY_K(BODY_K), .BRUSH_R(BRUSH_R),
        .R_HIT(R_HIT), .SPAN_FILE(SPAN_FILE)
    ) u_render (
        .clk(clk), .rst(rst), .start(rend_start), .done(rend_done),
        .cam_x(pos_x), .cam_y(pos_y), .cam_z(EYE_Z),
        .dot_trim(1'b0), .sin_y(sin_y), .cos_y(cos_y), .sin_p(sin_p), .cos_p(cos_p),
        .body_en(body_en), .body_x(body_x), .body_y(body_y), .body_z(FLOOR_Z16),
        .body_clr(body_clr), .brush_en(brush_en),
        .br_ox(br_ox), .br_oy(br_oy), .br_oz(br_oz), .brush_rgb(paint),
        .col_ax(cand_ax), .col_ay(pos_y), .col_bx(pos_x), .col_by(cand_by),
        .col_zlo(COL_LO), .col_zhi(COL_HI),
        .hit_a(hit_a), .hit_b(hit_b), .pick_body(pick_body),
        .pick_ox(pick_ox), .pick_oy(pick_oy), .pick_oz(pick_oz),
        .pt_addr(pt_addr), .pt_data(pt_q),
        .stream_valid(1'b0), .stream_last(1'b0), .stream_ready(),
        .body_addr(body_addr), .body_data(body_q),
        .fb_we(fb_we), .fb_addr(fb_waddr), .fb_data(fb_wdata),
        .fb_raddr(fb_raddr), .fb_rdata(front ? fb0_q : fb1_q)
    );

    // ------------------------------------------------------------ input events
    reg m_left_d, m_right_d, btn_c_d;
    reg fire_pend, next_pend, place_pend;  // rising edges waiting for the next update

    // ------------------------------------------------------------ frame loop
    localparam F_WAIT = 0, F_UPD = 1, F_TRIG = 2, F_STEP = 3, F_MOVE = 4,
               F_CAND = 5, F_REND = 6;
    reg [2:0] fstate;
    reg [2:0] tcnt;
    reg [1:0] vs_cnt;              // refreshes since the last update (1..3)
    reg [1:0] vs_lat;
    reg [5:0] sub;                 // 1/60 s counter for the seek timer

    wire moving = (phase == PH_HIDE) || (phase == PH_SEEK);
    wire signed [1:0] ax_fb = moving ? {1'b0, btn_u} - {1'b0, btn_d} : 2'sd0;  // +1 forward
    wire signed [1:0] ax_st = moving ? {1'b0, btn_r} - {1'b0, btn_l} : 2'sd0;  // +1 right
    reg  signed [1:0] ax_fb_r, ax_st_r;

    // step * cos, step * sin; then forward (cos, sin) and right (sin, -cos)
    wire [9:0] step = STEP_MM * vs_lat;
    reg signed [27:0] sc, ss;
    reg signed [15:0] mvx, mvy;
    function signed [28:0] pick3(input signed [1:0] a, input signed [27:0] val);
        pick3 = (a == 2'sd1) ? val : (a == -2'sd1) ? -val : 29'sd0;
    endfunction
    wire signed [30:0] mvx_w = pick3(ax_fb_r, sc) + pick3(ax_st_r, ss) + 31'sd8192;
    wire signed [30:0] mvy_w = pick3(ax_fb_r, ss) - pick3(ax_st_r, sc) + 31'sd8192;

    task respawn;
        begin
            pos_x     <= SPAWN_X;
            pos_y     <= SPAWN_Y;
            yaw_acc   <= SPAWN_YAW << MOUSE_SHIFT;
            pitch_acc <= 0;
            yaw       <= SPAWN_YAW;
            pitch     <= 0;
        end
    endtask

    always @(posedge clk) begin
        rend_start <= 1'b0;

        // mouse look
        if (m_valid) begin
            yaw_acc <= yaw_acc - {{(AW-9){m_dx[8]}}, m_dx};
            pitch_acc <= (pitch_next >  PITCH_LIM) ?  PITCH_LIM :
                         (pitch_next < -PITCH_LIM) ? -PITCH_LIM : pitch_next;
        end

        // button / click edges, held until the next game update
        m_left_d  <= m_left;
        m_right_d <= m_right;
        btn_c_d   <= btn_c;
        if (m_left  && !m_left_d)  fire_pend  <= 1'b1;
        if (m_right && !m_right_d) next_pend  <= 1'b1;
        if (btn_c   && !btn_c_d)   place_pend <= 1'b1;

        // refresh counter and seek timer
        if (frame_tick) begin
            if (vs_cnt != 2'd3) vs_cnt <= vs_cnt + 1'b1;
            if (phase == PH_SEEK && secs != 0) begin
                if (sub == 6'd59) begin
                    sub  <= 0;
                    secs <= secs - 1'b1;
                end else
                    sub <= sub + 1'b1;
            end
        end

        case (fstate)
        // vs_cnt still holds the count before this tick, so this tick is
        // refresh number vs_cnt + 1 since the last update
        F_WAIT: if (frame_tick && vs_cnt >= FRAME_DIV - 1) begin
            front  <= ~front;       // show the frame that was just drawn
            fstate <= F_UPD;
        end

        F_UPD: begin
            vs_lat <= (vs_cnt == 0) ? 2'd1 : vs_cnt;
            vs_cnt <= 0;
            // apply last frame's move unless the scene was in the way
            if (!hit_a) pos_x <= cand_ax;
            if (!hit_b) pos_y <= cand_by;
            yaw      <= yaw_acc[AW-1 -: 10];
            pitch    <= pitch_acc >>> MOUSE_SHIFT;

            fire_pend  <= 1'b0;
            next_pend  <= 1'b0;
            place_pend <= 1'b0;
            case (phase)
            PH_HIDE: begin
                // pick_* describe the frame now on screen, the one aimed at
                if (fire_pend && pick_body) begin
                    brush_en <= 1'b1;
                    br_ox    <= pick_ox;
                    br_oy    <= pick_oy;
                    br_oz    <= pick_oz;
                end else if (fire_pend)
                    paint <= center_rgb;
                if (place_pend) begin
                    body_x  <= pos_x;
                    body_y  <= pos_y;
                    body_en <= 1'b1;
                end
                if (next_pend && body_en) begin
                    phase <= PH_SEEK;
                    shots <= SHOTS;
                    secs  <= SEEK_SECS;
                    sub   <= 0;
                    respawn;
                end
            end
            PH_SEEK: begin
                if (fire_pend && pick_body) phase <= PH_FOUND;   // a hit beats the clock
                else if (secs == 0)         phase <= PH_ESCAPED;
                else if (fire_pend) begin
                    shots <= shots - 1'b1;
                    if (shots == 2'd1) phase <= PH_ESCAPED;
                end
            end
            default: if (place_pend) begin   // new round
                phase    <= PH_HIDE;
                body_en  <= 1'b0;
                body_clr <= 1'b1;
                paint    <= 12'hFFF;
                respawn;
            end
            endcase
            tcnt   <= 0;
            fstate <= F_TRIG;
        end

        // sin_q shows the entry for the address set two cycles earlier
        F_TRIG: begin
            tcnt <= tcnt + 1'b1;
            case (tcnt)
            3'd0: sin_addr <= yaw;
            3'd1: sin_addr <= yaw + 10'd256;
            3'd2: begin sin_y <= sin_q; sin_addr <= pitch; end
            3'd3: begin cos_y <= sin_q; sin_addr <= pitch + 10'sd256; end
            3'd4: sin_p <= sin_q;
            default: begin cos_p <= sin_q; fstate <= F_STEP; end
            endcase
            ax_fb_r <= ax_fb;
            ax_st_r <= ax_st;
        end

        F_STEP: begin
            sc     <= $signed({1'b0, step}) * cos_y;
            ss     <= $signed({1'b0, step}) * sin_y;
            fstate <= F_MOVE;
        end

        F_MOVE: begin
            mvx    <= mvx_w >>> 14;
            mvy    <= mvy_w >>> 14;
            fstate <= F_CAND;
        end

        F_CAND: begin
            cand_ax    <= pos_x + mvx;
            cand_by    <= pos_y + mvy;
            rend_start <= 1'b1;
            fstate     <= F_REND;
        end

        // body_clr / brush_en were held for exactly this render
        F_REND: if (rend_done) begin
            body_clr <= 1'b0;
            brush_en <= 1'b0;
            fstate   <= F_WAIT;
        end

        default: fstate <= F_WAIT;
        endcase

        if (rst) begin
            fstate     <= F_WAIT;
            front      <= 1'b0;
            vs_cnt     <= 0;
            sub        <= 0;
            phase      <= PH_HIDE;
            shots      <= SHOTS;
            secs       <= SEEK_SECS;
            body_en    <= 1'b0;
            body_clr   <= 1'b1;
            brush_en   <= 1'b0;
            br_ox      <= 0;
            br_oy      <= 0;
            br_oz      <= 0;
            paint      <= 12'hFFF;
            body_x     <= 0;
            body_y     <= 0;
            cand_ax    <= SPAWN_X;
            cand_by    <= SPAWN_Y;
            fire_pend  <= 1'b0;
            next_pend  <= 1'b0;
            place_pend <= 1'b0;
            rend_start <= 1'b0;
            respawn;
        end
    end
endmodule
