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
// pattern, which is what the first board test uses. The pattern number is
// {SCALING_YSC[7], SCALING_XSC[7]}: 0 off, 1 shifting "1" (bytes 01 02 04 ..),
// 2 colour bars, 3 fade to gray.
//
// After the table (done = 1), a wr pulse writes one more register, wr_addr =
// wr_data, e.g. COM8 to freeze or release auto exposure. done drops for that
// write; wr is ignored at any other time.
`timescale 1ns / 1ps
module ov7670_init #(
    parameter int QDIV     = 250,           // SCCB quarter period (100 kHz)
    parameter int WAIT_CYC = 1_000_000      // 10 ms at 100 MHz, after power-up and after reset
) (
    input  logic       clk,
    input  logic       rst,
    input  logic       start,               // pulse: run the sequence again
    input  logic       bars,                // colour-bar test pattern
    input  logic       wr,                  // pulse while done: write one register
    input  logic [7:0] wr_addr,
    input  logic [7:0] wr_data,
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
    function automatic logic [15:0] reg_table(input logic [7:0] i, input logic b);
        case (i)
        8'd0:  reg_table = 16'h12_04;               // COM7: RGB output (VGA timing)
        8'd1:  reg_table = 16'h11_00;               // CLKRC: internal clock = XCLK
        8'd2:  reg_table = 16'h0C_04;               // COM3: DCW (down-sampling) enable
        8'd3:  reg_table = 16'h3E_19;               // COM14: manual scaling, PCLK / 2
        8'd4:  reg_table = 16'h70_3A;               // SCALING_XSC (bit 7: test pattern bit 0)
        8'd5:  reg_table = b ? 16'h71_B5 : 16'h71_35; // SCALING_YSC (bit 7: test pattern bit 1)
        8'd6:  reg_table = 16'h72_11;               // SCALING_DCWCTR: /2 both ways
        8'd7:  reg_table = 16'h73_F1;               // SCALING_PCLK_DIV: /2
        8'd8:  reg_table = 16'hA2_02;               // SCALING_PCLK_DELAY
        8'd9:  reg_table = 16'h40_D0;               // COM15: RGB565, output range 00-FF
        8'd10: reg_table = 16'h8C_00;               // RGB444: off
        8'd11: reg_table = 16'h04_00;               // COM1: no CCIR656
        8'd12: reg_table = 16'h15_00;               // COM10: VSYNC active high, free PCLK
        8'd13: reg_table = 16'h3A_04;               // TSLB
        8'd14: reg_table = 16'h17_16;               // HSTART
        8'd15: reg_table = 16'h18_04;               // HSTOP
        8'd16: reg_table = 16'h32_24;               // HREF
        8'd17: reg_table = 16'h19_02;               // VSTRT
        8'd18: reg_table = 16'h1A_7A;               // VSTOP
        8'd19: reg_table = 16'h03_0A;               // VREF
        8'd20: reg_table = 16'h14_38;               // COM9: AGC ceiling 16x
        8'd21: reg_table = 16'h4F_B3;               // colour matrix (MTX1..MTX6, MTXS)
        8'd22: reg_table = 16'h50_B3;
        8'd23: reg_table = 16'h51_00;
        8'd24: reg_table = 16'h52_3D;
        8'd25: reg_table = 16'h53_A7;
        8'd26: reg_table = 16'h54_E4;
        8'd27: reg_table = 16'h58_9E;
        8'd28: reg_table = 16'h3D_C0;               // COM13: gamma, UV auto adjust
        8'd29: reg_table = 16'hB0_84;               // reserved; needed for correct colour
        // Gamma, AEC/AGC, black level, white balance and reserved values: OmniVision's
        // defaults as listed in the Linux driver (drivers/media/i2c/ov7670.c), same order.
        // 6B (PLL x4) is left out on purpose: XCLK is used undivided here.
        8'd30: reg_table = 16'h7A_20;
        8'd31: reg_table = 16'h7B_10;
        8'd32: reg_table = 16'h7C_1E;
        8'd33: reg_table = 16'h7D_35;
        8'd34: reg_table = 16'h7E_5A;
        8'd35: reg_table = 16'h7F_69;
        8'd36: reg_table = 16'h80_76;
        8'd37: reg_table = 16'h81_80;
        8'd38: reg_table = 16'h82_88;
        8'd39: reg_table = 16'h83_8F;
        8'd40: reg_table = 16'h84_96;
        8'd41: reg_table = 16'h85_A3;
        8'd42: reg_table = 16'h86_AF;
        8'd43: reg_table = 16'h87_C4;
        8'd44: reg_table = 16'h88_D7;
        8'd45: reg_table = 16'h89_E8;
        8'd46: reg_table = 16'h13_E0;
        8'd47: reg_table = 16'h00_00;
        8'd48: reg_table = 16'h10_00;
        8'd49: reg_table = 16'h0D_40;
        8'd50: reg_table = 16'hA5_05;
        8'd51: reg_table = 16'hAB_07;
        8'd52: reg_table = 16'h24_95;
        8'd53: reg_table = 16'h25_33;
        8'd54: reg_table = 16'h26_E3;
        8'd55: reg_table = 16'h9F_78;
        8'd56: reg_table = 16'hA0_68;
        8'd57: reg_table = 16'hA1_03;
        8'd58: reg_table = 16'hA6_D8;
        8'd59: reg_table = 16'hA7_D8;
        8'd60: reg_table = 16'hA8_F0;
        8'd61: reg_table = 16'hA9_90;
        8'd62: reg_table = 16'hAA_94;
        8'd63: reg_table = 16'h13_E5;
        8'd64: reg_table = 16'h0E_61;
        8'd65: reg_table = 16'h0F_4B;
        8'd66: reg_table = 16'h16_02;
        8'd67: reg_table = 16'h1E_07;
        8'd68: reg_table = 16'h21_02;
        8'd69: reg_table = 16'h22_91;
        8'd70: reg_table = 16'h29_07;
        8'd71: reg_table = 16'h33_0B;
        8'd72: reg_table = 16'h35_0B;
        8'd73: reg_table = 16'h37_1D;
        8'd74: reg_table = 16'h38_71;
        8'd75: reg_table = 16'h39_2A;
        8'd76: reg_table = 16'h3C_78;
        8'd77: reg_table = 16'h4D_40;
        8'd78: reg_table = 16'h4E_20;
        8'd79: reg_table = 16'h69_00;
        8'd80: reg_table = 16'h74_10;
        8'd81: reg_table = 16'h8D_4F;
        8'd82: reg_table = 16'h8E_00;
        8'd83: reg_table = 16'h8F_00;
        8'd84: reg_table = 16'h90_00;
        8'd85: reg_table = 16'h91_00;
        8'd86: reg_table = 16'h96_00;
        8'd87: reg_table = 16'h9A_00;
        8'd88: reg_table = 16'hB1_0C;
        8'd89: reg_table = 16'hB2_0E;
        8'd90: reg_table = 16'hB3_82;
        8'd91: reg_table = 16'hB8_0A;
        8'd92: reg_table = 16'h43_0A;
        8'd93: reg_table = 16'h44_F0;
        8'd94: reg_table = 16'h45_34;
        8'd95: reg_table = 16'h46_58;
        8'd96: reg_table = 16'h47_28;
        8'd97: reg_table = 16'h48_3A;
        8'd98: reg_table = 16'h59_88;
        8'd99: reg_table = 16'h5A_88;
        8'd100: reg_table = 16'h5B_44;
        8'd101: reg_table = 16'h5C_67;
        8'd102: reg_table = 16'h5D_49;
        8'd103: reg_table = 16'h5E_0E;
        8'd104: reg_table = 16'h6C_0A;
        8'd105: reg_table = 16'h6D_55;
        8'd106: reg_table = 16'h6E_11;
        8'd107: reg_table = 16'h6F_9F;
        8'd108: reg_table = 16'h6A_40;
        8'd109: reg_table = 16'h01_40;
        8'd110: reg_table = 16'h02_60;
        8'd111: reg_table = 16'h13_E7;
        8'd112: reg_table = 16'h41_08;
        8'd113: reg_table = 16'h3F_00;
        8'd114: reg_table = 16'h75_05;
        8'd115: reg_table = 16'h76_E1;
        8'd116: reg_table = 16'h4C_00;
        8'd117: reg_table = 16'h77_01;
        8'd118: reg_table = 16'h4B_09;
        8'd119: reg_table = 16'hC9_60;
        8'd120: reg_table = 16'h41_38;
        8'd121: reg_table = 16'h56_40;
        8'd122: reg_table = 16'h34_11;
        8'd123: reg_table = 16'h3B_12;
        8'd124: reg_table = 16'hA4_88;
        8'd125: reg_table = 16'h96_00;
        8'd126: reg_table = 16'h97_30;
        8'd127: reg_table = 16'h98_20;
        8'd128: reg_table = 16'h99_30;
        8'd129: reg_table = 16'h9A_84;
        8'd130: reg_table = 16'h9B_29;
        8'd131: reg_table = 16'h9C_03;
        8'd132: reg_table = 16'h9D_4C;
        8'd133: reg_table = 16'h9E_3F;
        8'd134: reg_table = 16'h78_04;
        8'd135: reg_table = 16'h79_01;
        8'd136: reg_table = 16'hC8_F0;
        8'd137: reg_table = 16'h79_0F;
        8'd138: reg_table = 16'hC8_00;
        8'd139: reg_table = 16'h79_10;
        8'd140: reg_table = 16'hC8_7E;
        8'd141: reg_table = 16'h79_0A;
        8'd142: reg_table = 16'hC8_80;
        8'd143: reg_table = 16'h79_0B;
        8'd144: reg_table = 16'hC8_01;
        8'd145: reg_table = 16'h79_0C;
        8'd146: reg_table = 16'hC8_0F;
        8'd147: reg_table = 16'h79_0D;
        8'd148: reg_table = 16'hC8_20;
        8'd149: reg_table = 16'h79_09;
        8'd150: reg_table = 16'hC8_80;
        8'd151: reg_table = 16'h79_02;
        8'd152: reg_table = 16'hC8_C0;
        8'd153: reg_table = 16'h79_03;
        8'd154: reg_table = 16'hC8_40;
        8'd155: reg_table = 16'h79_05;
        8'd156: reg_table = 16'hC8_30;
        8'd157: reg_table = 16'h79_26;
        8'd158: reg_table = 16'h13_E7;               // COM8: fast AEC, AGC, AWB, AEC on
        default: reg_table = 16'hFFFF;
        endcase
    endfunction

    typedef enum logic [3:0] {S_IDLE, S_WAIT0, S_RESET, S_WAIT1, S_PID, S_VER, S_TABLE, S_DONE, S_ONE} state_t;
    state_t     st;
    logic [31:0] wcnt;
    logic [7:0]  idx;
    logic        req, issued;
    logic [7:0]  one_addr, one_data;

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
        S_ONE:   begin m_addr = one_addr; m_wdata = one_data; end
        default: ;
        endcase
    end
    assign m_start = !issued && !m_busy &&
                     (st == S_RESET || st == S_PID || st == S_VER || st == S_ONE ||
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
            S_DONE:
                if (wr) begin
                    one_addr <= wr_addr;
                    one_data <= wr_data;
                    st       <= S_ONE;
                end
            S_ONE:   if (m_done) st <= S_DONE;
            default: ;
            endcase
        end
    end
endmodule
