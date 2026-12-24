// LD14P on PMOD JA, reachable from the PC through the Nexys A7's own USB port.
//
// The board's USB-UART (the PROG/UART micro-USB, J6, the same cable that
// programs the FPGA) takes the place of the kit's CH9102 adapter, so the PC
// tools work unchanged on the board's COM port:
//   python tools/ld14p_capture.py --port COMx               live view + recording
//   python tools/ld14p_capture.py --port COMx --speed 6     speed command (SW[14] on)
//
//   LD14P Tx  -> PMOD JA pin 1 -> uart_rx (glitch filter) -> FIFO -> uart_tx -> PC
//   PC        -> PMOD JA pin 2 -> LD14P Rx, only while SW[15] and SW[14] are on;
//                otherwise JA pin 2 is held low (LD14P internal speed mode, 6 Hz)
//
// Bytes are received and sent again rather than wired through, so the
// 110-210 ns glitches measured on the PMOD line (2026-12-15) do not reach the
// PC. A byte with a bad stop bit is dropped; the PC tool resynchronizes on the
// next packet header. The LD14P sends about 15,700 bytes/s, 68 % of the line
// at 230400 baud, so the FIFO only absorbs clock differences.
//
// Everything top_m1 does keeps working (top_m1 is instantiated as is):
//   SW[15] = 1  parser input from the LD14P (normal use here)
//   SW[15] = 0  parser input from the PC (tools/fake_lidar.py); the PC still
//               receives whatever the LD14P sends
//   7-seg digits 4..0  distance near 0 deg, mm;  digits 7..5  error count
//   LED[0] heartbeat, LED[1] CRC error, LED[2] framing error,
//   LED[3] range error, LED[4] packets arriving        (as in top_m1)
//
//   LED[5]   bytes going to the PC (on for 0.1 s after each byte)
//   LED[6]   bytes coming from the PC (on for 0.1 s after each falling edge)
//   LED[7]   sticky: FIFO overflow, a byte to the PC was lost
//   LED[14]  PC -> LD14P Rx path open (SW[15] and SW[14])
//   LED[15]  echoes SW[15]
//   CPU_RESETN clears everything.
//
// Caution: once the LD14P has accepted a speed or start/stop command it stays
// under external control until its power is cycled (manual section 2.2).
`timescale 1ns / 1ps
module top_usb #(
    parameter PC_BAUD = 230_400       // PC side; the LD14P side is fixed at 230400
) (
    input  wire        CLK100MHZ,
    input  wire        CPU_RESETN,
    input  wire [15:0] SW,
    input  wire        UART_TXD_IN,   // PC -> FPGA (USB-UART bridge)
    output wire        UART_RXD_OUT,  // FPGA -> PC
    input  wire        LIDAR_TX,      // LD14P Tx, PMOD JA pin 1
    output wire        LIDAR_RX,      // LD14P Rx, PMOD JA pin 2
    output wire [15:0] LED,
    output wire [7:0]  AN,
    output wire        CA, CB, CC, CD, CE, CF, CG, DP
);
    wire clk = CLK100MHZ;

    reg [1:0] rst_sync = 2'b11;
    always @(posedge clk) rst_sync <= {rst_sync[0], ~CPU_RESETN};
    wire rst = rst_sync[1];

    // ---- milestone 1 display, unchanged ----
    wire [15:0] m1_led;
    top_m1 u_m1 (
        .CLK100MHZ(clk), .CPU_RESETN(CPU_RESETN), .SW(SW),
        .UART_TXD_IN(UART_TXD_IN), .LIDAR_TX(LIDAR_TX),
        .LED(m1_led), .AN(AN),
        .CA(CA), .CB(CB), .CC(CC), .CD(CD), .CE(CE), .CF(CF), .CG(CG), .DP(DP)
    );

    // ---- LD14P -> PC ----
    wire [7:0] l_byte;
    wire       l_valid, l_ferr;
    uart_rx #(.CLK_HZ(100_000_000), .BAUD(230_400)) u_lrx (
        .clk(clk), .rst(rst), .rx(LIDAR_TX),
        .data(l_byte), .valid(l_valid), .frame_err(l_ferr)
    );

    localparam integer FD = 16;                // FIFO depth (power of 2)
    localparam integer AW = $clog2(FD);
    reg [7:0]  fifo [0:FD-1];
    reg [AW:0] wr_ptr = 0, rd_ptr = 0;         // one extra bit tells full from empty
    wire       empty = (wr_ptr == rd_ptr);
    wire       full  = (wr_ptr[AW-1:0] == rd_ptr[AW-1:0]) && (wr_ptr[AW] != rd_ptr[AW]);
    reg        ovf = 1'b0;

    wire tx_busy;
    wire tx_go = !empty && !tx_busy;

    always @(posedge clk) begin
        if (l_valid && !full)
            fifo[wr_ptr[AW-1:0]] <= l_byte;
        if (rst) begin
            wr_ptr <= 0;
            rd_ptr <= 0;
            ovf    <= 1'b0;
        end else begin
            if (l_valid) begin
                if (full) ovf    <= 1'b1;
                else      wr_ptr <= wr_ptr + 1'b1;
            end
            if (tx_go) rd_ptr <= rd_ptr + 1'b1;
        end
    end

    uart_tx #(.CLK_HZ(100_000_000), .BAUD(PC_BAUD)) u_tx (
        .clk(clk), .rst(rst), .data(fifo[rd_ptr[AW-1:0]]), .start(tx_go),
        .busy(tx_busy), .tx(UART_RXD_OUT)
    );

    // ---- PC -> LD14P Rx ----
    reg pc_s1 = 1'b1, pc_s2 = 1'b1, pc_prev = 1'b1;
    reg [1:0] en_s = 2'b00;
    reg       rx_out = 1'b0;
    always @(posedge clk) begin
        pc_s1   <= UART_TXD_IN;
        pc_s2   <= pc_s1;
        pc_prev <= pc_s2;
        en_s    <= {en_s[0], SW[15] & SW[14]};
        rx_out  <= en_s[1] ? pc_s2 : 1'b0;   // registered: no glitch on the pin
    end
    assign LIDAR_RX = rx_out;

    // ---- activity LEDs: 0.1 s at 100 MHz ----
    localparam [23:0] HOLD = 24'd10_000_000;
    reg [23:0] to_pc_cnt = 0, from_pc_cnt = 0;
    always @(posedge clk) begin
        if (rst) begin
            to_pc_cnt   <= 0;
            from_pc_cnt <= 0;
        end else begin
            if (tx_go)                  to_pc_cnt <= HOLD;
            else if (to_pc_cnt != 0)    to_pc_cnt <= to_pc_cnt - 1'b1;
            if (pc_prev && !pc_s2)      from_pc_cnt <= HOLD;
            else if (from_pc_cnt != 0)  from_pc_cnt <= from_pc_cnt - 1'b1;
        end
    end

    assign LED = {m1_led[15], en_s[1], 6'd0, ovf, (from_pc_cnt != 0), (to_pc_cnt != 0),
                  m1_led[4:0]};
endmodule
