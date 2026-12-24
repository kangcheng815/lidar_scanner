// Point-cloud renderer for the game: one frame per start pulse.
//
// A frame takes three passes over the 320x240 back framebuffer:
//   clear   Z-buffer to empty; colour to CEIL_BG above the horizon and
//           FLOOR_BG below it, so small gaps between points are not black
//   points  every point of the scene ROM, then the hider's body points (if
//           enabled), transformed into camera space, projected with a 90
//           degree horizontal field of view and drawn as a round splat through
//           a 12-bit Z-buffer (depth in 4 mm steps). The splat diameter is
//           SPLAT_K / depth pixels (1..24); data/splat_span.mem gives its shape.
//   post    one raster scan that looks at the 4 neighbours of every pixel:
//           smooths colours between pixels at a similar depth, fills gaps of
//           one pixel, and darkens pixels whose neighbours are clearly nearer
//           (a simple eye-dome lighting) so objects get outlines.
//
// Two extra results ride on the point stream, valid from done until the next
// start:
//   hit_a / hit_b  a scene point lies within R_HIT (Manhattan, horizontal) of
//                  candidate position A / B and between col_zlo and col_zhi.
//                  The game tests "x moved" and "y moved" separately, so the
//                  player slides along walls.
//   pick_body      the pixel under the crosshair (160,120) shows the hider;
//   pick_ox/oy/oz  then the body offset (mm from the feet) of the point seen.
//
// The body has its own colour per point (body_col, 2048 x 12 bit, starts
// white). During the body pass each point's colour is first updated:
//   body_clr          back to white (a new round)
//   brush_en          points within BRUSH_R of (br_ox, br_oy, br_oz) take
//                     brush_rgb (the hider painting itself)
// and then drawn with its brightness. The body pass also runs, without
// drawing, when only body_clr is set.
//
// All camera/body/collision inputs must stay stable from start to done.
// The arithmetic is mirrored line by line in tools/game_model.py.
`timescale 1ns / 1ps
module game_render #(
    parameter N_POINTS  = 32768,
    parameter PT_AW     = 15,
    parameter N_BODY    = 2048,
    parameter BODY_AW   = 11,
    parameter SPLAT_K   = 20000,     // splat diameter in px = SPLAT_K / depth_mm
    parameter BODY_K    = 2000,      // the same for the body, whose points are much denser
    parameter BRUSH_R   = 35,        // mm
    parameter NEAR      = 64,        // mm; nearer points are dropped
    parameter R_HIT     = 300,       // mm
    parameter [11:0] CEIL_BG  = 12'h998,
    parameter [11:0] FLOOR_BG = 12'h753,
    parameter BLUR_T    = 3,         // post pass, in 1/16 octave of depth
    parameter EDL_T     = 4,
    parameter EDL_SHIFT = 1,
    parameter EDL_MAX   = 10,        // darkest edge = (16 - EDL_MAX) / 16
    parameter SPAN_FILE = "splat_span.mem",
    parameter STREAM = 0,
    parameter ANGULAR_SPLATS = 0
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,
    output reg                done,
    // camera: position in mm, sines/cosines in Q1.14
    input  wire signed [15:0] cam_x, cam_y, cam_z,
    input  wire signed [15:0] sin_y, cos_y, sin_p, cos_p,
    input  wire               dot_trim,      // ANGULAR_SPLATS only: dots one pixel smaller
    // hider body
    input  wire               body_en,
    input  wire signed [15:0] body_x, body_y, body_z,
    input  wire               body_clr,
    input  wire               brush_en,
    input  wire signed [11:0] br_ox, br_oy, br_oz,
    input  wire [11:0]        brush_rgb,
    // collision candidates
    input  wire signed [15:0] col_ax, col_ay, col_bx, col_by, col_zlo, col_zhi,
    output reg                hit_a, hit_b,
    output reg                pick_body,
    output reg  signed [11:0] pick_ox, pick_oy, pick_oz,
    // scene points: [63:48] X [47:32] Y [31:16] Z (mm) [15:4] RGB, 1-cycle latency
    output reg  [PT_AW-1:0]   pt_addr,
    input  wire [63:0]        pt_data,
    input  wire               stream_valid, stream_last,
    output wire               stream_ready,
    // body ROM: [39:36] brightness [35:24] ox [23:12] oy [11:0] oz, 1-cycle latency
    output reg  [BODY_AW-1:0] body_addr,
    input  wire [39:0]        body_data,
    // back framebuffer: write port, and read port (1-cycle latency) for the post pass
    output reg                fb_we,
    output reg  [16:0]        fb_addr,
    output reg  [11:0]        fb_data,
    output wire [16:0]        fb_raddr,
    input  wire [11:0]        fb_rdata
);
    localparam W = 320, H = 240, NPIX = W * H;
    localparam [16:0] CENTER = (H / 2) * W + W / 2;
    localparam [11:0] Z_EMPTY = 12'hFFF, Z_MAX = 12'hFFE;

    localparam S_IDLE = 0, S_CLEAR = 1, S_ADDR = 2, S_WAIT = 3, S_LOAD = 4,
               S_SUB = 5, S_M1 = 6, S_M2 = 7, S_M3 = 8, S_M4 = 9, S_CHK = 10,
               S_DIV = 11, S_SPL1 = 12, S_SPL2 = 13, S_CLIP = 14, S_ROW = 15,
               S_ROW2 = 16, S_PIX = 17, S_FLUSH = 18, S_FLUSH2 = 19, S_NEXT = 20,
               S_POSTI = 21, S_POST = 22, S_DRAIN = 23, S_DONE = 24;
    reg [4:0] state;

    reg [16:0] idx;
    reg        is_body;
    reg        final_point;
    assign stream_ready = STREAM && state == S_LOAD && !is_body;
    reg [16:0] clr_addr;
    reg [8:0]  clr_x;

    // 4-bit channels times k/16 (k = 0..16), rounded down
    function [11:0] scale_rgb(input [11:0] c, input [4:0] k);
        reg [8:0] r, g, b;
        begin
            r = c[11:8] * k;
            g = c[7:4]  * k;
            b = c[3:0]  * k;
            scale_rgb = {r[7:4], g[7:4], b[7:4]};
        end
    endfunction

    // log2(z) in 1/16 octave: 16 * msb + the 4 bits after the leading one
    function [7:0] log_u(input [11:0] z);
        reg [3:0]  msb;
        reg [15:0] sh;
        integer    b;
        begin
            msb = 0;
            for (b = 1; b < 12; b = b + 1)
                if ((z >> b) != 0) msb = b;
            sh    = {z, 4'b0000} >> msb;
            log_u = {msb, sh[3:0]};
        end
    endfunction

    // ---- clear: horizon test 160 sin_p + (120 - row) cos_p > 0 ----
    wire signed [25:0] sp26 = sin_p, cp26 = cos_p;
    reg  signed [25:0] hz;

    // ---- current point ----
    reg signed [15:0] px, py, pz;
    reg [11:0]        rgb;

    wire signed [15:0] box = {{4{body_data[35]}}, body_data[35:24]};
    wire signed [15:0] boy = {{4{body_data[23]}}, body_data[23:12]};
    wire signed [15:0] boz = {{4{body_data[11]}}, body_data[11:0]};
    wire [4:0]         body_k = {1'b0, body_data[39:36]} + 5'd1;

    // ---- body colours and brush ----
    (* ram_style = "distributed" *) reg [11:0] body_col [0:N_BODY-1];
    integer bi;
    initial for (bi = 0; bi < N_BODY; bi = bi + 1) body_col[bi] = 12'hFFF;
    localparam [26:0] BRUSH_R2 = BRUSH_R * BRUSH_R;
    reg signed [12:0] bdx, bdy, bdz;
    reg        [25:0] bsx, bsy, bsz;
    reg        [11:0] bcol;
    wire       [26:0] bsum = bsx + bsy + bsz;
    wire       [11:0] bnew = body_clr ? 12'hFFF :
                             (brush_en && bsum <= BRUSH_R2) ? brush_rgb : bcol;

    // ---- collision ----
    reg [16:0] adx_a, ady_a, adx_b, ady_b;
    reg        z_in;
    function [16:0] absdiff(input signed [15:0] a, input signed [15:0] b);
        reg signed [16:0] d;
        begin
            d = a - b;
            absdiff = d[16] ? -d : d;
        end
    endfunction

    // ---- camera transform ----
    reg signed [16:0] dx, dy, dz;
    reg signed [33:0] p_xc, p_ys, p_xs, p_yc;
    reg signed [18:0] fwd, rgt;
    reg signed [35:0] q_fc, q_zs, q_zc, q_fs;
    reg signed [18:0] depth, upc;

    wire signed [34:0] fwd_sum = p_xc + p_ys;
    wire signed [34:0] rgt_sum = p_xs - p_yc;
    wire signed [36:0] dep_sum = q_fc + q_zs;
    wire signed [36:0] upc_sum = q_zc - q_fs;

    wire [18:0] abs_r = rgt[18] ? -rgt : rgt;
    wire [18:0] abs_u = upc[18] ? -upc : upc;
    wire [18:0] depth_u = depth;                 // only used when depth > 0
    wire        reject = (depth < NEAR) || (abs_r > depth_u) ||
                         ({abs_u, 2'b00} > {depth_u, 1'b0} + depth_u);

    // ---- perspective divide: q = floor(|n| * 160 / depth), q <= 160 ----
    reg [26:0] num_u, num_v, dsh;
    reg [7:0]  qu, qv;
    reg [2:0]  dcnt;

    // ---- splat ----
    reg [4:0] size;
    integer   n;
    reg [4:0] size_c, size_b;
    always @* begin
        size_c = 5'd1;
        size_b = 5'd1;
        for (n = 2; n <= 24; n = n + 1) begin
            if (depth <= SPLAT_K / n) size_c = n[4:0];
            if (depth <= BODY_K / n)  size_b = n[4:0];
        end
    end

    reg [3:0] span_rom [0:767];      // [(size-1)*32 + row]: pixels trimmed from each end
    initial $readmemh(SPAN_FILE, span_rom);

    reg signed [10:0] u, v;
    reg signed [10:0] x0, x1, y0, y1;
    wire signed [10:0] x0c = x0 < 0 ? 11'sd0 : x0;
    wire signed [10:0] x1c = x1 > W - 1 ? W - 1 : x1;
    wire signed [10:0] y0c = y0 < 0 ? 11'sd0 : y0;
    wire signed [10:0] y1c = y1 > H - 1 ? H - 1 : y1;
    reg [8:0]  cx, cx1;
    reg [7:0]  cy, cy1;
    reg [16:0] row_base, cur_addr;
    reg [11:0] z12;

    wire signed [10:0] row_j  = $signed({3'b000, cy}) - y0;
    wire [3:0]         trim   = span_rom[{size - 5'd1, row_j[4:0]}];
    wire signed [10:0] xa     = x0 + $signed({7'b0, trim});
    wire signed [10:0] xb     = x1 - $signed({7'b0, trim});
    reg  signed [10:0] xa_r, xb_r;

    // ---- Z-buffer: one read port, one write port ----
    wire [11:0] zq;
    // read address -> RAM -> zq -> zq_r -> depth test. The extra register keeps
    // the RAM-to-RAM path short. A splat never visits a pixel twice and splats
    // are many cycles apart, so a read can never miss an earlier write.
    reg        rd_vld, rd_vld2;
    reg [16:0] rd_addr_d, rd_addr2;
    reg [11:0] zq_r;
    wire       z_pass   = rd_vld2 && (z12 < zq_r);
    wire       clearing = (state == S_CLEAR);
    wire        z_we    = clearing || z_pass;
    wire [16:0] z_waddr = clearing ? clr_addr : rd_addr2;
    wire [11:0] z_wdata = clearing ? Z_EMPTY : z12;
    ram_qvga #(.WIDTH(12)) u_zbuf (
        .clk(clk), .we(z_we), .waddr(z_waddr), .wdata(z_wdata),
        .raddr(cur_addr), .rdata(zq)
    );
    assign fb_raddr = cur_addr;

    // ---- post pass pipeline ----
    // S_POST walks "incoming" rows 0..240 (240 is a virtual empty row); while
    // row r comes in, pixel row r-1 is finished from line buffers holding rows
    // r-2 and r-1. Off-screen neighbours count as copies of the pixel itself.
    reg [7:0]  pr;                   // incoming row
    reg [8:0]  pc;                   // column
    reg [3:0]  drain;
    reg [16:0] pw_addr;              // output pixel, raster order
    reg        t1_v;  reg [7:0] t1_r;  reg [8:0] t1_x;
    reg        t3_v;  reg [7:0] t3_r;  reg [8:0] t3_x;  reg [23:0] t3_n;
    (* ram_style = "distributed" *) reg [23:0] lb_a [0:W-1];   // {z, rgb} of row r-2
    (* ram_style = "distributed" *) reg [23:0] lb_b [0:W-1];   // {z, rgb} of row r-1
    wire [23:0] lb_up  = lb_a[t3_x];
    wire [23:0] lb_cen = lb_b[t3_x];
    wire [23:0] lb_rt  = lb_b[t3_x + 9'd1];
    reg  [23:0] prev_cen;
    always @(posedge clk)
        if (t3_v) begin
            lb_a[t3_x] <= lb_cen;
            lb_b[t3_x] <= t3_n;
        end

    // stage 4: the 5 pixels;  stage 5: their depths in log units
    reg        t4_v;  reg [23:0] q_c, q_l, q_r, q_u, q_d;
    reg        t5_v;  reg [7:0]  l_c, l_l, l_r, l_u, l_d;
    reg [11:0] c5_c, c5_l, c5_r, c5_u, c5_d;
    reg        e5_c, e5_l, e5_r, e5_u, e5_d;           // empty
    // stage 6: per-neighbour decisions
    reg        t6_v, e6_c;
    reg [11:0] c6_c, use_l, use_r, use_u, use_d, f_l, f_r, f_u, f_d;
    reg [9:0]  s6;
    reg [2:0]  nd6;
    // stage 7: sums
    reg        t7_v, e7_c, nd7;
    reg [11:0] c7_c, sm7, fill7;
    reg [4:0]  k7;

    function signed [9:0] ldiff(input [7:0] a, input [7:0] b);
        ldiff = $signed({2'b00, a}) - $signed({2'b00, b});
    endfunction
    function same(input [7:0] a, input [7:0] b);
        reg signed [9:0] d;
        begin
            d = ldiff(a, b);
            same = (d <= BLUR_T) && (d >= -BLUR_T);
        end
    endfunction
    function [7:0] edl_term(input [7:0] a, input [7:0] b);
        reg signed [9:0] d;
        begin
            d = ldiff(a, b) - EDL_T;
            edl_term = d > 0 ? d[7:0] : 8'd0;
        end
    endfunction
    function [6:0] ch(input [11:0] c, input integer k);   // channel k (2 = red)
        ch = (c >> (4 * k)) & 4'hF;
    endfunction

    wire [11:0] first5 = !e5_l ? c5_l : !e5_r ? c5_r : !e5_u ? c5_u : !e5_d ? c5_d : c5_c;
    wire [9:0]  s_sh   = s6 >> EDL_SHIFT;
    integer     kk;
    reg  [6:0]  acc_s [0:2];
    reg  [6:0]  acc_f [0:2];
    always @* begin
        for (kk = 0; kk < 3; kk = kk + 1) begin
            acc_s[kk] = 4 * ch(c6_c, kk) + ch(use_l, kk) + ch(use_r, kk) + ch(use_u, kk) + ch(use_d, kk);
            acc_f[kk] = ch(f_l, kk) + ch(f_r, kk) + ch(f_u, kk) + ch(f_d, kk);
        end
    end

    always @(posedge clk) begin
        // stage 1: address issued last cycle is being read
        t1_v <= (state == S_POST);
        t1_r <= pr;
        t1_x <= pc;
        // stage 3: data back from the Z-buffer and the framebuffer
        t3_v <= t1_v;
        t3_r <= t1_r;
        t3_x <= t1_x;
        t3_n <= {(t1_r == H) ? Z_EMPTY : zq, fb_rdata};
        // stage 4: neighbourhood of pixel (t3_x, t3_r - 1)
        t4_v     <= t3_v && (t3_r != 0);
        q_c      <= lb_cen;
        q_l      <= (t3_x == 0) ? lb_cen : prev_cen;
        q_r      <= (t3_x == W - 1) ? lb_cen : lb_rt;
        q_u      <= (t3_r == 1) ? lb_cen : lb_up;
        q_d      <= (t3_r == H) ? lb_cen : t3_n;
        prev_cen <= lb_cen;
        // stage 5
        t5_v <= t4_v;
        l_c <= log_u(q_c[23:12]);  c5_c <= q_c[11:0];  e5_c <= q_c[23:12] == Z_EMPTY;
        l_l <= log_u(q_l[23:12]);  c5_l <= q_l[11:0];  e5_l <= q_l[23:12] == Z_EMPTY;
        l_r <= log_u(q_r[23:12]);  c5_r <= q_r[11:0];  e5_r <= q_r[23:12] == Z_EMPTY;
        l_u <= log_u(q_u[23:12]);  c5_u <= q_u[11:0];  e5_u <= q_u[23:12] == Z_EMPTY;
        l_d <= log_u(q_d[23:12]);  c5_d <= q_d[11:0];  e5_d <= q_d[23:12] == Z_EMPTY;
        // stage 6
        t6_v  <= t5_v;
        e6_c  <= e5_c;
        c6_c  <= c5_c;
        use_l <= same(l_c, l_l) ? c5_l : c5_c;
        use_r <= same(l_c, l_r) ? c5_r : c5_c;
        use_u <= same(l_c, l_u) ? c5_u : c5_c;
        use_d <= same(l_c, l_d) ? c5_d : c5_c;
        s6    <= edl_term(l_c, l_l) + edl_term(l_c, l_r) + edl_term(l_c, l_u) + edl_term(l_c, l_d);
        f_l   <= e5_l ? first5 : c5_l;
        f_r   <= e5_r ? first5 : c5_r;
        f_u   <= e5_u ? first5 : c5_u;
        f_d   <= e5_d ? first5 : c5_d;
        nd6   <= !e5_l + !e5_r + !e5_u + !e5_d;
        // stage 7
        t7_v  <= t6_v;
        e7_c  <= e6_c;
        nd7   <= nd6 >= 3'd2;
        c7_c  <= c6_c;
        sm7   <= {acc_s[2][6:3], acc_s[1][6:3], acc_s[0][6:3]};
        fill7 <= {acc_f[2][5:2], acc_f[1][5:2], acc_f[0][5:2]};
        k7    <= 5'd16 - ((s_sh > EDL_MAX) ? EDL_MAX : s_sh[4:0]);

        if (rst) begin
            t1_v <= 1'b0; t3_v <= 1'b0; t4_v <= 1'b0;
            t5_v <= 1'b0; t6_v <= 1'b0; t7_v <= 1'b0;
        end
    end

    always @(posedge clk) begin
        done      <= 1'b0;
        rd_vld    <= 1'b0;
        rd_addr_d <= cur_addr;
        rd_vld2   <= rd_vld;
        rd_addr2  <= rd_addr_d;
        zq_r      <= zq;
        fb_we     <= 1'b0;

        // framebuffer write for a pixel that passed the depth test
        if (z_pass) begin
            fb_we   <= 1'b1;
            fb_addr <= rd_addr2;
            fb_data <= rgb;
            if (rd_addr2 == CENTER) begin
                pick_body <= is_body;
                if (is_body) begin
                    pick_ox <= body_data[35:24];
                    pick_oy <= body_data[23:12];
                    pick_oz <= body_data[11:0];
                end
            end
        end
        // framebuffer write from the post pass
        if (t7_v) begin
            fb_we   <= 1'b1;
            fb_addr <= pw_addr;
            fb_data <= !e7_c ? scale_rgb(sm7, k7) : nd7 ? fill7 : c7_c;
            pw_addr <= pw_addr + 1'b1;
        end

        case (state)
        S_IDLE: if (start) begin
            clr_addr  <= 0;
            clr_x     <= 0;
            hz        <= (sp26 <<< 7) + (sp26 <<< 5) + (cp26 <<< 7) - (cp26 <<< 3);
            idx       <= 0;
            is_body   <= 1'b0;
            hit_a     <= 1'b0;
            hit_b     <= 1'b0;
            pick_body <= 1'b0;
            state     <= S_CLEAR;
        end

        S_CLEAR: begin
            fb_we    <= 1'b1;
            fb_addr  <= clr_addr;
            fb_data  <= (hz > 0) ? CEIL_BG : FLOOR_BG;
            clr_addr <= clr_addr + 1'b1;
            if (clr_x == W - 1) begin
                clr_x <= 0;
                hz    <= hz - cp26;
            end else
                clr_x <= clr_x + 1'b1;
            if (clr_addr == NPIX - 1) state <= S_ADDR;
        end

        S_ADDR: begin
            pt_addr   <= idx[PT_AW-1:0];
            body_addr <= idx[BODY_AW-1:0];
            state     <= S_WAIT;
        end

        S_WAIT: state <= S_LOAD;  // ROM output register

        S_LOAD: if (!STREAM || is_body || stream_valid) begin
            if (is_body) begin
                px  <= body_x + box;
                py  <= body_y + boy;
                pz  <= body_z + boz;
                bdx  <= $signed(body_data[35:24]) - br_ox;
                bdy  <= $signed(body_data[23:12]) - br_oy;
                bdz  <= $signed(body_data[11:0])  - br_oz;
                bcol <= body_col[idx[BODY_AW-1:0]];
            end else begin
                px  <= pt_data[63:48];
                final_point <= stream_last;
                py  <= pt_data[47:32];
                pz  <= pt_data[31:16];
                rgb <= pt_data[15:4];
            end
            state <= S_SUB;
        end

        S_SUB: begin
            dx    <= px - cam_x;
            dy    <= py - cam_y;
            dz    <= pz - cam_z;
            adx_a <= absdiff(px, col_ax);
            ady_a <= absdiff(py, col_ay);
            adx_b <= absdiff(px, col_bx);
            ady_b <= absdiff(py, col_by);
            z_in  <= (pz > col_zlo) && (pz < col_zhi);
            bsx   <= bdx * bdx;
            bsy   <= bdy * bdy;
            bsz   <= bdz * bdz;
            state <= S_M1;
        end

        S_M1: begin
            p_xc <= dx * cos_y;
            p_ys <= dy * sin_y;
            p_xs <= dx * sin_y;
            p_yc <= dy * cos_y;
            if (!is_body && z_in) begin
                if ({1'b0, adx_a} + ady_a < R_HIT) hit_a <= 1'b1;
                if ({1'b0, adx_b} + ady_b < R_HIT) hit_b <= 1'b1;
            end
            if (is_body) begin
                body_col[idx[BODY_AW-1:0]] <= bnew;
                rgb <= scale_rgb(bnew, body_k);
            end
            state <= S_M2;
        end

        S_M2: begin
            fwd   <= fwd_sum >>> 14;
            rgt   <= rgt_sum >>> 14;
            state <= (is_body && !body_en) ? S_NEXT : S_M3;   // colour update only
        end

        S_M3: begin
            q_fc  <= fwd * cos_p;
            q_zs  <= dz * sin_p;
            q_zc  <= dz * cos_p;
            q_fs  <= fwd * sin_p;
            state <= S_M4;
        end

        S_M4: begin
            depth <= dep_sum >>> 14;
            upc   <= upc_sum >>> 14;
            state <= S_CHK;
        end

        S_CHK: begin
            // |n| * 160 = (|n| << 7) + (|n| << 5)
            num_u <= {abs_r, 7'd0} + {abs_r, 5'd0};
            num_v <= {abs_u, 7'd0} + {abs_u, 5'd0};
            dsh   <= {1'b0, depth_u, 7'd0};
            qu    <= 0;
            qv    <= 0;
            dcnt  <= 3'd7;
            size  <= is_body ? size_b : size_c;
            z12   <= (depth_u[18:2] > Z_MAX) ? Z_MAX : depth_u[13:2];
            state <= reject ? S_NEXT : S_DIV;
        end

        S_DIV: begin
            if (num_u >= dsh) begin
                num_u    <= num_u - dsh;
                qu[dcnt] <= 1'b1;
            end
            if (num_v >= dsh) begin
                num_v    <= num_v - dsh;
                qv[dcnt] <= 1'b1;
            end
            dsh  <= dsh >> 1;
            dcnt <= dcnt - 1'b1;
            if (dcnt == 0) state <= S_SPL1;
        end

        S_SPL1: begin
            // At the scan origin, sampling pitch is angular. Compensate for
            // perspective stretch near the edges without enlarging close points.
            if (ANGULAR_SPLATS && !is_body)
                size <= ((qu >= 128 || qv >= 112) ? 5'd6 :
                         (qu >= 80 || qv >= 80) ? 5'd5 : 5'd4) - {4'd0, dot_trim};
            u     <= rgt[18] ? 11'sd160 - $signed({3'b0, qu}) : 11'sd160 + $signed({3'b0, qu});
            v     <= upc[18] ? 11'sd120 + $signed({3'b0, qv}) : 11'sd120 - $signed({3'b0, qv});
            state <= S_SPL2;
        end

        S_SPL2: begin
            x0    <= u - $signed({7'b0, size[4:1]});
            x1    <= u - $signed({7'b0, size[4:1]}) + $signed({6'b0, size}) - 11'sd1;
            y0    <= v - $signed({7'b0, size[4:1]});
            y1    <= v - $signed({7'b0, size[4:1]}) + $signed({6'b0, size}) - 11'sd1;
            state <= S_CLIP;
        end

        // clip the splat's bounding square to the screen
        S_CLIP: begin
            if (x0c > x1c || y0c > y1c) state <= S_NEXT;
            else begin
                cy       <= y0c[7:0];
                cy1      <= y1c[7:0];
                row_base <= {y0c[7:0], 8'd0} + {y0c[7:0], 6'd0};
                state    <= S_ROW;
            end
        end

        // this row of the disc, clipped to the screen
        S_ROW: begin
            xa_r  <= xa < 0 ? 11'sd0 : xa;
            xb_r  <= xb > W - 1 ? W - 1 : xb;
            state <= S_ROW2;
        end

        S_ROW2: begin
            if (xa_r > xb_r) begin            // row entirely off screen
                if (cy == cy1) state <= S_FLUSH;
                else begin
                    cy       <= cy + 1'b1;
                    row_base <= row_base + W;
                    state    <= S_ROW;
                end
            end else begin
                cx       <= xa_r[8:0];
                cx1      <= xb_r[8:0];
                cur_addr <= row_base + xa_r[8:0];
                state    <= S_PIX;
            end
        end

        S_PIX: begin
            // cur_addr is being read this cycle; its result is used two cycles later
            rd_vld <= 1'b1;
            if (cx == cx1) begin
                if (cy == cy1) state <= S_FLUSH;
                else begin
                    cy       <= cy + 1'b1;
                    row_base <= row_base + W;
                    state    <= S_ROW;
                end
            end else begin
                cx       <= cx + 1'b1;
                cur_addr <= cur_addr + 1'b1;
            end
        end

        // let the last read reach the depth test
        S_FLUSH:  state <= S_FLUSH2;
        S_FLUSH2: state <= S_NEXT;

        S_NEXT: begin
            if (!is_body && (STREAM ? final_point : idx == N_POINTS - 1)) begin
                idx     <= 0;
                is_body <= 1'b1;
                state   <= (body_en || body_clr) ? S_ADDR : S_POSTI;
            end else if (is_body && idx == N_BODY - 1)
                state <= S_POSTI;
            else begin
                idx   <= idx + 1'b1;
                state <= S_ADDR;
            end
        end

        S_POSTI: begin
            pr       <= 0;
            pc       <= 0;
            cur_addr <= 0;
            pw_addr  <= 0;
            state    <= S_POST;
        end

        S_POST: begin
            cur_addr <= cur_addr + 1'b1;
            if (pc == W - 1) begin
                pc <= 0;
                pr <= pr + 1'b1;
                if (pr == H) begin
                    drain <= 0;
                    state <= S_DRAIN;
                end
            end else
                pc <= pc + 1'b1;
        end

        S_DRAIN: begin                         // let the pipeline empty
            drain <= drain + 1'b1;
            if (drain == 4'd9) state <= S_DONE;
        end

        S_DONE: begin
            done  <= 1'b1;
            state <= S_IDLE;
        end

        default: state <= S_IDLE;
        endcase

        if (rst) begin
            state   <= S_IDLE;
            done    <= 1'b0;
            fb_we   <= 1'b0;
            pw_addr <= 0;
            pick_ox <= 0;
            pick_oy <= 0;
            pick_oz <= 0;
        end
    end
endmodule
