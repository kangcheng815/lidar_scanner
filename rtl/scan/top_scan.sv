`timescale 1ns/1ps
`ifdef MOCK_BOARD
`define SCAN_VIDEO
`elsif LIVE_BOARD
`define SCAN_VIDEO
`endif
module top_scan (
`ifdef LIVE_BOARD
    input wire PS2_CLK, PS2_DATA, BTND,
    output wire [7:0] AN,
    output wire CA, CB, CC, CD, CE, CF, CG, DP,
`endif
`ifdef SCAN_VIDEO
    output wire [3:0] VGA_R, VGA_G, VGA_B,
    output wire VGA_HS, VGA_VS,
`endif
    input wire CLK100MHZ, CPU_RESETN, BTNC, JD1,
    input wire [13:0] SW,
    output wire [3:0] JC,
    output wire [15:0] LED,
    output wire USB_TX,
    output wire [12:0] ddr2_addr,
    output wire [2:0] ddr2_ba,
    output wire ddr2_cas_n, ddr2_ck_n, ddr2_ck_p, ddr2_cke,
    output wire ddr2_ras_n, ddr2_we_n, ddr2_odt, ddr2_cs_n,
    output wire [1:0] ddr2_dm,
    inout wire [15:0] ddr2_dq,
    inout wire [1:0] ddr2_dqs_n, ddr2_dqs_p
);
    wire clk, ui_rst, calibrated, refclk, ref_raw, feedback;
`ifdef SCAN_VIDEO
    wire pixel_raw, pixel_clk;
    BUFG video_buf (.I(pixel_raw), .O(pixel_clk));
`endif
    // Board MIG: 100 MHz input, 325 MHz DDR clock, 4:1 user clock.
    // Generate the IDELAY reference from the free-running 81.25 MHz UI clock.
    MMCME2_BASE #(.CLKIN1_PERIOD(12.308), .CLKFBOUT_MULT_F(8.0),
                  .CLKOUT0_DIVIDE_F(3.25), .CLKOUT1_DIVIDE(26)) ref_mmcm (
`ifdef SCAN_VIDEO
        .CLKOUT1(pixel_raw),
`endif
        .CLKIN1(clk), .CLKFBIN(feedback), .CLKFBOUT(feedback),
        .CLKOUT0(ref_raw), .RST(!CPU_RESETN), .PWRDWN(1'b0));
    BUFG ref_buf (.I(ref_raw), .O(refclk));

    wire rst = ui_rst || !calibrated;
    (* ASYNC_REG="TRUE" *) reg [1:0] button;
    always @(posedge clk) button <= {button[0],BTNC};
    wire [15:0] plane, pos, retries;
    wire [21:0] display_count;
    wire [21:0] count, addr;
    wire [63:0] data, wdata, rdata;
    wire [3:0] fault;
    wire moving, active, scene_valid, valid, ready, last;
    wire occupied, no_room, align_bad, pose_bad;
    wire [1:0] number;
    wire [15:0] ceiling_a, ceiling_b;
    (* ASYNC_REG="TRUE" *) reg [13:0] sw_meta, grid_addr;
    always @(posedge clk) begin
        sw_meta <= SW;
        grid_addr <= sw_meta;
    end
    wire req, we, ack, mem_error;
    wire scan_rx, frame_start;
`ifdef SCAN_VIDEO
    wire live, rendered;
    lidar_monitor sensor (.clk, .rst, .rx(JD1), .live);
`endif
`ifdef LIVE_BOARD
    // SW1 raised: turntable and cables are back at the start mark, so BTNC may
    // start one scan. Scans stay in memory until reset. With SW3 up, the next one
    // replaces the latest instead of being added.
    wire trigger, clockwise;
    wire redo = grid_addr[3];
    // BTND held for a second: turntable back to the start of the latest scan.
    (* ASYNC_REG="TRUE" *) reg [1:0] back_button;
    always @(posedge clk) back_button <= {back_button[0],BTND};
    wire rewind, interrupted, away, showing;
    wire [6:0] remaining;
    rewind_gate back (.clk, .rst, .button(back_button[1]), .stop(button[1]), .live, .start(trigger),
                      .scene_valid, .failed(fault != 0), .active, .away, .pos, .rewind, .interrupted,
                      .showing, .remaining);
    start_gate gate (.clk, .rst, .button(button[1]), .live, .rewound(grid_addr[1]),
                     .scene_valid, .blocked(scene_valid && !redo && (ceiling_a == 0 || no_room)),
                     .rewinding(rewind || interrupted), .direction(grid_addr[2]),
                     .trigger, .clockwise);
    wire flip_vertical = 1'b0;
`ifdef FINE_SCAN
    // 0.25 degree stations, three LiDAR turns each. A longer capture is likelier
    // to meet a bad packet, so allow more attempts.
    scan_core #(.LIVE(1), .MAX_POS(2275), .PLANES(801), .TABLE_FILE("live_fine.mem"),
                .MAX_SCANS(2),            // 1.6 million points each
                .REVS(3), .RETRIES(5),
`else
    scan_core #(.LIVE(1), .MAX_POS(2275), .PLANES(401), .TABLE_FILE("live.mem"),
`endif
                // Where the laser runs, measured with tools/align_scans.py from four
                // recordings of 2026-12-24 (its "bracket:" line gives these values).
                // Measure again after changing the bracket. The board model in
                // tools/board_model.py reads them from here.
                .ROLL(60),       // sensor rolled in its bracket, 0.01 degrees
                .RADIAL(-3),     // mm off the motor axis along the scan plane
                .LATERAL(2),     // mm behind the motor axis, towards the LiDAR body
                .LEAN(-1830),    // plane leans -1.60 degrees, 65536*tan
                .CONE(-1115),    // beam -0.975 degrees off square, 65536*tan. LiDAR itself
                .MIN_MM(200), .REQUIRE_SPAWN(0)) core (
`else
    wire trigger = button[1];
    wire flip_vertical = 0, clockwise = 0, redo = 0, rewind = 0;
    wire away;
    scan_core core (
`endif
        .clk, .rst, .start(trigger), .rx(scan_rx), .coil(JC), .plane, .pos,
        .flip_vertical, .clockwise, .redo, .rewind, .away,
        .retries, .moving, .active, .scene_valid, .fault, .count, .display_count,
        .number, .no_room, .align_bad, .pose_bad, .ceiling_a, .ceiling_b,
        .req, .we, .addr, .wdata, .ack, .mem_error, .rdata,
        .grid_addr, .occupied, .frame_start,
        .ready, .valid, .last, .data);
`ifdef LIVE_BOARD
    assign scan_rx = JD1;
    // The PC gets every LiDAR byte plus a marker whenever a capture starts or ends.
    // Code 5: no usable ceiling, 6: walls do not fit the earlier scans. The room is
    // still shown, without the scan in question.
    wire [3:0] problem = fault != 0 ? fault : align_bad ? 4'd5 : pose_bad ? 4'd6 : 4'd0;
    usb_tap tap (.clk, .rst, .rx(JD1), .clockwise, .active, .scene_valid, .fault(problem),
                 .plane({number[0],number[1],plane[11:0]}), .tx(USB_TX));
    // Sensor to ceiling in mm: first scan on the left, latest later one on the right.
    logic [12:0] shown_a, shown_b;
    logic [15:0] digits_a, digits_b;
    wire [19:0] bcd_a, bcd_b;
    bin2bcd16 to_bcd_a (.bin({3'd0,shown_a}), .bcd(bcd_a));
    bin2bcd16 to_bcd_b (.bin({3'd0,shown_b}), .bcd(bcd_b));
    always_ff @(posedge clk) begin
        shown_a <= ceiling_a[12:0];
        shown_b <= ceiling_b[12:0];
        digits_a <= shown_a == 0 ? 16'hffff : bcd_a[15:0];
        digits_b <= shown_b == 0 ? 16'hffff : bcd_b[15:0];
    end
    seg7_driver display (.clk, .digits({digits_a,digits_b}), .dp_mask(8'd0), .an(AN),
                         .seg({CG,CF,CE,CD,CC,CB,CA}), .dp(DP));
    // Two-degree bins, ending at 100 (200 degrees). Counts down while rewinding.
`ifdef FINE_SCAN
    wire [6:0] progress = plane[9:3];
`else
    wire [6:0] progress = plane[8:2];
`endif
    wire current;
    assign LED = {current, calibrated, active, moving, problem, live, showing ? remaining : progress};
    wire [5:0] yaw, pitch, displayed_yaw;
    look_keys keys (.clk, .rst(rst || !scene_valid), .ps2_clk(PS2_CLK),
                    .ps2_data(PS2_DATA), .displayed_yaw, .yaw, .pitch);
    scene_vga #(.LIVE(1)) video (
        .clk, .pixel_clk, .rst, .scene_valid, .frame_start, .grayscale(1'b0), .small_dots(grid_addr[0]),
        .yaw, .pitch, .displayed_yaw,
        .ready, .valid, .last, .data, .red(VGA_R), .green(VGA_G), .blue(VGA_B),
        .hs(VGA_HS), .vs(VGA_VS), .rendered, .current);
`elsif MOCK_BOARD
    mock_lidar replay (.clk, .rst, .start(button[1]), .active,
        .stop(scene_valid || fault != 0), .plane, .tx(scan_rx));
    scene_vga video (.clk, .pixel_clk, .rst, .scene_valid, .frame_start, .grayscale(grid_addr[0]), .small_dots(1'b0),
        .yaw(6'd0), .pitch(6'd0), .displayed_yaw(),
        .ready, .valid, .last, .data, .red(VGA_R), .green(VGA_G), .blue(VGA_B),
        .hs(VGA_HS), .vs(VGA_VS), .rendered, .current());
    assign LED = {rendered, calibrated, active, moving, fault, live, plane[6:0]};
    assign USB_TX = scan_rx;
`else
    reg published;
    always @(posedge clk) published <= !rst && scene_valid;
    assign scan_rx = JD1;
    assign frame_start = scene_valid && !published;
    assign LED = {scene_valid, calibrated, active, moving, fault,
                  scene_valid ? occupied : retries != 0, plane[6:0]};
    point_tx export_points (.clk, .rst, .valid, .ready, .data, .tx(USB_TX));
`endif

    wire [26:0] awaddr, araddr;
    wire [127:0] wd, rd;
    wire [15:0] strb;
    wire [1:0] bresp, rresp;
    wire awvalid, wvalid, arvalid, bready, rready, awready, wready, arready, bvalid, rvalid;
    point_axi bridge (.*);
    scan_ddr ddr (
        .sys_clk_i(CLK100MHZ), .clk_ref_i(refclk), .sys_rst(CPU_RESETN),
        .ui_clk(clk), .ui_clk_sync_rst(ui_rst), .init_calib_complete(calibrated),
        .aresetn(!ui_rst), .app_sr_req(1'b0), .app_ref_req(1'b0), .app_zq_req(1'b0),
        .ddr2_addr, .ddr2_ba, .ddr2_cs_n, .ddr2_cas_n, .ddr2_ck_n, .ddr2_ck_p, .ddr2_cke,
        .ddr2_ras_n, .ddr2_we_n, .ddr2_odt, .ddr2_dm, .ddr2_dq, .ddr2_dqs_n, .ddr2_dqs_p,
        .s_axi_awid(4'd0), .s_axi_awaddr(awaddr), .s_axi_awlen(8'd0),
        .s_axi_awsize(3'd4), .s_axi_awburst(2'd1), .s_axi_awlock(1'b0),
        .s_axi_awcache(4'd0), .s_axi_awprot(3'd0), .s_axi_awqos(4'd0),
        .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_arid(4'd0), .s_axi_araddr(araddr), .s_axi_arlen(8'd0),
        .s_axi_arsize(3'd4), .s_axi_arburst(2'd1), .s_axi_arlock(1'b0),
        .s_axi_arcache(4'd0), .s_axi_arprot(3'd0), .s_axi_arqos(4'd0),
        .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_wdata(wd), .s_axi_wstrb(strb), .s_axi_wlast(1'b1),
        .s_axi_wvalid(wvalid),
        .s_axi_wready(wready),
        .s_axi_bresp(bresp),
        .s_axi_bvalid(bvalid),
        .s_axi_bready(bready),
        .s_axi_rvalid(rvalid),
        .s_axi_rready(rready),
        .s_axi_rresp(rresp),
        .s_axi_rdata(rd));
endmodule
`ifdef SCAN_VIDEO
`undef SCAN_VIDEO
`endif
