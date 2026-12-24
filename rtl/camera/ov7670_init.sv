// OV7670 bring-up: wait, soft reset, read the chip ID, write the register table.
//
// Sequence (restarted by rst or start):
//   wait WAIT_CYC -> COM7 = 0x80 (soft reset) -> wait WAIT_CYC
//   -> read PID (0x0A) and VER (0x0B) -> write every entry of reg_table
//
// The table selects QVGA 320x240 RGB565 by VGA timing + DCW down-scaling, with
// PCLK divided by 2 (about 12 MHz PCLK, 30 fps from a 24-25 MHz XCLK), and
// leaves auto exposure / gain / white balance on. It is a starting point taken
// from the usual published settings, not a verified table for every module
// (see docs/ov7670-plan.md section 3). bars = 1 enables the 8-bar colour test
// pattern (bit 7 of SCALING_XSC), which is what the first board test uses.
`timescale 1ns / 1ps
module ov7670_init #(
    parameter int QDIV     = 250,           // SCCB quarter period (100 kHz)
    parameter int WAIT_CYC = 1_000_000      // 10 ms at 100 MHz, after power-up and after reset
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       start,               // pulse: run the sequence again
    input  logic       bars,                // colour-bar test pattern
    output logic       busy,
    output logic       done,                // level: table written
    output logic       nack,                // level: some transfer was not acknowledged
    output logic [7:0] pid,
    output logic [7:0] ver,
    output logic       id_ok,               // PID == 0x76 (VER differs between revisions)
    inout  wire        sioc,
    inout  wire        siod
);
    localparam logic [7:0] CAM_ID = 8'h42;

    // {addr, data}; 16'hFFFF ends the table
    function automatic logic [15:0] reg_table(input logic [6:0] i, input logic b);
        case (i)
        7'd0:  reg_table = 16'h12_04;               // COM7: RGB output (VGA timing)
        7'd1:  reg_table = 16'h11_00;               // CLKRC: internal clock = XCLK
        7'd2:  reg_table = 16'h0C_04;               // COM3: DCW (down-sampling) enable
        7'd3:  reg_table = 16'h3E_19;               // COM14: manual scaling, PCLK / 2
        7'd4:  reg_table = b ? 16'h70_BA : 16'h70_3A; // SCALING_XSC (bit 7: test pattern)
        7'd5:  reg_table = 16'h71_35;               // SCALING_YSC
        7'd6:  reg_table = 16'h72_11;               // SCALING_DCWCTR: /2 both ways
        7'd7:  reg_table = 16'h73_F1;               // SCALING_PCLK_DIV: /2
        7'd8:  reg_table = 16'hA2_02;               // SCALING_PCLK_DELAY
        7'd9:  reg_table = 16'h40_D0;               // COM15: RGB565, output range 00-FF
        7'd10: reg_table = 16'h8C_00;               // RGB444: off
        7'd11: reg_table = 16'h04_00;               // COM1: no CCIR656
        7'd12: reg_table = 16'h15_00;               // COM10: VSYNC active high, free PCLK
        7'd13: reg_table = 16'h3A_04;               // TSLB
        7'd14: reg_table = 16'h17_16;               // HSTART
        7'd15: reg_table = 16'h18_04;               // HSTOP
        7'd16: reg_table = 16'h32_24;               // HREF
        7'd17: reg_table = 16'h19_02;               // VSTRT
        7'd18: reg_table = 16'h1A_7A;               // VSTOP
        7'd19: reg_table = 16'h03_0A;               // VREF
        7'd20: reg_table = 16'h14_18;               // COM9: AGC ceiling 4x
        7'd21: reg_table = 16'h4F_B3;               // colour matrix (MTX1..MTX6, MTXS)
        7'd22: reg_table = 16'h50_B3;
        7'd23: reg_table = 16'h51_00;
        7'd24: reg_table = 16'h52_3D;
        7'd25: reg_table = 16'h53_A7;
        7'd26: reg_table = 16'h54_E4;
        7'd27: reg_table = 16'h58_9E;
        7'd28: reg_table = 16'h3D_C0;               // COM13: gamma, UV auto adjust
        7'd29: reg_table = 16'hB0_84;               // reserved; needed for correct colour
        7'd30: reg_table = 16'h13_E7;               // COM8: fast AEC, AGC, AWB, AEC on
        default: reg_table = 16'hFFFF;
        endcase
    endfunction

    typedef enum logic [2:0] {S_IDLE, S_WAIT0, S_RESET, S_WAIT1, S_PID, S_VER, S_TABLE, S_DONE} state_t;
    state_t     st;
    logic [31:0] wcnt;
    logic [6:0]  idx;
    logic        req, issued;

    logic       m_start, m_rd, m_busy, m_done, m_nack;
    logic [7:0] m_addr, m_wdata, m_rdata;

    sccb_master #(.QDIV(QDIV)) sccb (
        .clk(clk), .rst(rst), .start(m_start), .rd(m_rd), .id(CAM_ID),
        .addr(m_addr), .wdata(m_wdata), .busy(m_busy), .done(m_done),
        .nack(m_nack), .rdata(m_rdata), .sioc(sioc), .siod(siod));

    wire [15:0] entry = reg_table(idx, bars);

    always_comb begin
        m_rd    = 1'b0;
        m_addr  = entry[15:8];
        m_wdata = entry[7:0];
        case (st)
        S_RESET: begin m_addr = 8'h12; m_wdata = 8'h80; end
        S_PID:   begin m_addr = 8'h0A; m_rd = 1'b1; end
        S_VER:   begin m_addr = 8'h0B; m_rd = 1'b1; end
        default: ;
        endcase
    end
    assign m_start = !issued && !m_busy &&
                     (st == S_RESET || st == S_PID || st == S_VER ||
                      (st == S_TABLE && entry != 16'hFFFF));
    assign busy  = st != S_IDLE && st != S_DONE;
    assign done  = st == S_DONE;
    assign id_ok = pid == 8'h76;

    always_ff @(posedge clk) begin
        if (rst || start) begin
            st     <= S_WAIT0;
            wcnt   <= 0;
            idx    <= 0;
            issued <= 1'b0;
            nack   <= 1'b0;
            if (rst) begin pid <= 8'h00; ver <= 8'h00; end
        end else begin
            if (m_start) issued <= 1'b1;
            if (m_done) begin
                issued <= 1'b0;
                if (m_nack) nack <= 1'b1;
            end
            case (st)
            S_WAIT0, S_WAIT1:
                if (wcnt == WAIT_CYC - 1) begin
                    wcnt <= 0;
                    if (st == S_WAIT0) st <= S_RESET;
                    else               st <= S_PID;
                end else
                    wcnt <= wcnt + 1'b1;
            S_RESET: if (m_done) st <= S_WAIT1;
            S_PID:   if (m_done) begin pid <= m_rdata; st <= S_VER; end
            S_VER:   if (m_done) begin ver <= m_rdata; st <= S_TABLE; end
            S_TABLE:
                if (entry == 16'hFFFF) st <= S_DONE;
                else if (m_done) idx <= idx + 1'b1;
            default: ;
            endcase
        end
    end
endmodule
