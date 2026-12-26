// OV7670 DVP receiver (runs entirely on PCLK).
//
// The camera changes D/HREF/VSYNC after the falling PCLK edge, so they are
// registered on the rising edge (IOB flops). With COM10 = 0x00, VSYNC is high
// between frames and HREF is high while a line's bytes are valid. RGB565
// comes as two bytes per pixel, high byte first:
//   byte 0 = R4 R3 R2 R1 R0 G5 G4 G3     byte 1 = G2 G1 G0 B4 B3 B2 B1 B0
//
// Each pixel is written as RGB444 to (y * W + x). A frame starts at the VSYNC
// falling edge and ends at the next rising edge; the first, partial frame
// after reset is ignored. A frame is good when it has exactly H lines of
// exactly 2*W bytes and does not end in the middle of a line. A bad frame is
// still written (this is a test path, not the DDR store), but it is reported.
`timescale 1ns / 1ps
module dvp_rx #(
    parameter int W = 320,
    parameter int H = 240
) (
    input  logic        pclk,
    input  logic        rst,            // synchronous to pclk
    input  logic        vsync,
    input  logic        href,
    input  logic [7:0]  d,
    // frame buffer write port
    output logic        we,
    output logic [16:0] waddr,
    output logic [11:0] wdata,
    output logic [15:0] raw,            // the same pixel's two bytes, {first, second}
    // status, updated at frame_end and stable until the next one
    output logic        frame_end,      // one-PCLK pulse
    output logic        frame_ok,
    output logic [10:0] line_bytes,     // byte count of the last line of the frame
    output logic [9:0]  lines           // number of lines in the frame
);
    (* IOB = "TRUE" *) logic       vs_r, hr_r;
    (* IOB = "TRUE" *) logic [7:0] d_r;
    always_ff @(posedge pclk) begin
        vs_r <= vsync;
        hr_r <= href;
        d_r  <= d;
    end

    logic        vs_p, hr_p, in_frame, err, phase;
    logic [10:0] bcnt, last_bcnt;
    logic [9:0]  lcnt;
    logic [8:0]  x;
    logic [16:0] base;
    logic [7:0]  hi;

    always_ff @(posedge pclk) begin
        we        <= 1'b0;
        frame_end <= 1'b0;
        vs_p      <= vs_r;
        hr_p      <= hr_r;
        if (rst) begin
            in_frame   <= 1'b0;
            frame_ok   <= 1'b0;
            line_bytes <= 11'd0;
            lines      <= 10'd0;
        end else if (vs_r && !vs_p) begin            // VSYNC rise: end of frame
            if (in_frame) begin
                frame_end  <= 1'b1;
                frame_ok   <= !err && bcnt == 0 && !hr_r && lcnt == H;
                line_bytes <= bcnt != 0 ? bcnt : last_bcnt;
                lines      <= lcnt;
            end
            in_frame <= 1'b0;
        end else if (!vs_r && vs_p) begin            // VSYNC fall: start of frame
            in_frame  <= 1'b1;
            err       <= 1'b0;
            lcnt      <= 10'd0;
            bcnt      <= 11'd0;
            last_bcnt <= 11'd0;
            base      <= 17'd0;
            x         <= 9'd0;
            phase     <= 1'b0;
        end else if (in_frame) begin
            if (hr_r) begin
                if (bcnt != 11'h7FF) bcnt <= bcnt + 1'b1;
                phase <= !phase;
                if (!phase)
                    hi <= d_r;
                else begin
                    if (x < W && lcnt < H) begin
                        we    <= 1'b1;
                        raw   <= {hi, d_r};
                        waddr <= base + x;
                        wdata <= {hi[7:4], hi[2:0], d_r[7], d_r[4:1]};
                    end else
                        err <= 1'b1;
                    x <= x + 1'b1;
                end
            end else if (hr_p) begin                 // HREF fall: end of line
                if (bcnt != 2 * W) err <= 1'b1;
                last_bcnt <= bcnt;
                bcnt      <= 11'd0;
                lcnt      <= lcnt + 1'b1;
                base      <= base + W;
                x         <= 9'd0;
                phase     <= 1'b0;
            end
        end
    end
endmodule
