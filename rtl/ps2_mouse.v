// PS/2 mouse host for the Nexys A7 USB HID port (the on-board PIC24 presents
// a USB mouse as a PS/2 mouse on PS2_CLK / PS2_DATA).
//
// Start-up: send 0xFF (reset), wait for the mouse ID 0x00 that follows the
// self-test, send 0xF4 (enable data reporting), wait for the 0xFA ack. A step
// that gets no answer in time falls through or restarts, so a mouse plugged
// in later, or one that answers only part of the sequence, still comes up.
//
// Then every 3-byte movement packet gives one valid pulse:
//   dx  counts moved right (9-bit signed)     btn_l / btn_r  button levels
//   dy  counts moved up
//
// Both lines are open-drain: this module only ever drives them low.
`timescale 1ns / 1ps
module ps2_mouse #(
    parameter CLK_HZ     = 100_000_000,
    parameter T_FILTER   = CLK_HZ / 400_000,  // 2.5 us line debounce
    parameter T_INHIBIT  = CLK_HZ / 6_667,    // 150 us clock-low request to send
    parameter T_WATCHDOG = CLK_HZ / 50,       // 20 ms: a byte or packet abandoned midway
    parameter T_POWERUP  = CLK_HZ / 4,        // wait before the first command
    parameter T_RESPONSE = CLK_HZ             // 1 s for the reset self-test
) (
    input  wire              clk,
    input  wire              rst,
    inout  wire              ps2_clk,
    inout  wire              ps2_data,
    output reg  signed [8:0] dx, dy,
    output reg               btn_l, btn_r,
    output reg               valid,
    output reg               ready      // mouse initialised and reporting
);
    reg clk_low, data_low;
    assign ps2_clk  = clk_low  ? 1'b0 : 1'bz;
    assign ps2_data = data_low ? 1'b0 : 1'bz;

    // ---- synchronise and debounce both lines ----
    reg [1:0]  c_sync, d_sync;
    reg        c_f, d_f, c_f_d;
    reg [15:0] c_cnt, d_cnt;
    always @(posedge clk) begin
        c_sync <= {c_sync[0], ps2_clk};
        d_sync <= {d_sync[0], ps2_data};
        if (c_sync[1] == c_f) c_cnt <= 0;
        else if (c_cnt == T_FILTER - 1) begin c_f <= c_sync[1]; c_cnt <= 0; end
        else c_cnt <= c_cnt + 1'b1;
        if (d_sync[1] == d_f) d_cnt <= 0;
        else if (d_cnt == T_FILTER - 1) begin d_f <= d_sync[1]; d_cnt <= 0; end
        else d_cnt <= d_cnt + 1'b1;
        c_f_d <= c_f;
        if (rst) begin c_f <= 1'b1; d_f <= 1'b1; c_f_d <= 1'b1; c_cnt <= 0; d_cnt <= 0; end
    end
    wire c_fall = c_f_d && !c_f;

    // ---- byte transmit / receive ----
    localparam B_IDLE = 0, B_RX = 1, B_INHIBIT = 2, B_TX = 3, B_TXACK = 4;
    reg [2:0]  bstate;
    reg [3:0]  bitn;
    reg [10:0] sh;          // receive shift register
    reg [9:0]  tx_sh;       // {stop=1(release), parity, data[7:0]}
    reg [31:0] wd;          // watchdog
    reg        tx_req;
    reg [7:0]  tx_byte;
    reg        tx_done, tx_fail;
    reg        rx_valid;
    reg [7:0]  rx_byte;

    always @(posedge clk) begin
        tx_done  <= 1'b0;
        tx_fail  <= 1'b0;
        rx_valid <= 1'b0;
        wd       <= wd + 1'b1;

        case (bstate)
        B_IDLE: begin
            wd <= 0;
            if (tx_req) begin
                clk_low <= 1'b1;             // inhibit the device
                bstate  <= B_INHIBIT;
            end else if (c_fall && !d_f) begin
                bitn   <= 4'd1;              // start bit seen
                bstate <= B_RX;
            end
        end

        B_RX: begin
            if (c_fall) begin
                wd   <= 0;
                sh   <= {d_f, sh[10:1]};
                bitn <= bitn + 1'b1;
                if (bitn == 4'd10) begin     // this edge carries the stop bit
                    // sh[10:2] now holds {parity, data[7:0]}; odd parity overall
                    if (d_f && (^sh[10:2]) == 1'b1) begin
                        rx_byte  <= sh[9:2];
                        rx_valid <= 1'b1;
                    end
                    bstate <= B_IDLE;
                end
            end else if (wd == T_WATCHDOG) bstate <= B_IDLE;
        end

        B_INHIBIT: if (wd == T_INHIBIT) begin
            data_low <= 1'b1;                // start bit
            clk_low  <= 1'b0;                // release: the device now clocks
            tx_sh    <= {1'b1, ~^tx_byte, tx_byte};
            bitn     <= 0;
            wd       <= 0;
            bstate   <= B_TX;
        end

        B_TX: begin
            if (c_fall) begin
                wd       <= 0;
                data_low <= ~tx_sh[0];       // data, parity, then release for stop
                tx_sh    <= {1'b1, tx_sh[9:1]};
                bitn     <= bitn + 1'b1;
                if (bitn == 4'd9) bstate <= B_TXACK;
            end else if (wd == T_WATCHDOG) begin
                data_low <= 1'b0;
                tx_fail  <= 1'b1;
                bstate   <= B_IDLE;
            end
        end

        B_TXACK: begin
            if (c_fall) begin                // device holds data low to acknowledge
                tx_done <= !d_f;
                tx_fail <= d_f;
                bstate  <= B_IDLE;
            end else if (wd == T_WATCHDOG) begin
                tx_fail <= 1'b1;
                bstate  <= B_IDLE;
            end
        end

        default: bstate <= B_IDLE;
        endcase

        if (rst) begin
            bstate   <= B_IDLE;
            clk_low  <= 1'b0;
            data_low <= 1'b0;
            wd       <= 0;
        end
    end

    // ---- start-up sequence and packet assembly ----
    localparam I_POWERUP = 0, I_RESET = 1, I_WAIT_ID = 2, I_ENABLE = 3,
               I_WAIT_ACK = 4, I_STREAM = 5;
    reg [2:0]  istate;
    reg [31:0] tmr;
    reg [1:0]  nbyte;
    reg [7:0]  b0, b1;

    always @(posedge clk) begin
        valid <= 1'b0;
        tmr   <= tmr + 1'b1;

        case (istate)
        I_POWERUP: if (tmr == T_POWERUP) begin
            tx_byte <= 8'hFF;
            tx_req  <= 1'b1;
            istate  <= I_RESET;
        end

        I_RESET: begin
            if (bstate == B_INHIBIT) tx_req <= 1'b0;
            if (tx_done || tx_fail) begin
                tmr    <= 0;
                istate <= I_WAIT_ID;
            end
        end

        // 0xFA, 0xAA, then the ID 0x00; no answer -> try enabling anyway
        I_WAIT_ID: if ((rx_valid && rx_byte == 8'h00) || tmr == T_RESPONSE) begin
            tx_byte <= 8'hF4;
            tx_req  <= 1'b1;
            istate  <= I_ENABLE;
        end

        I_ENABLE: begin
            if (bstate == B_INHIBIT) tx_req <= 1'b0;
            if (tx_done || tx_fail) begin
                tmr    <= 0;
                istate <= I_WAIT_ACK;
            end
        end

        I_WAIT_ACK: begin
            if (rx_valid && rx_byte == 8'hFA) begin
                ready  <= 1'b1;
                nbyte  <= 0;
                istate <= I_STREAM;
            end else if (tmr == T_RESPONSE) begin
                tmr    <= 0;
                istate <= I_POWERUP;      // nothing there yet: start over
            end
        end

        I_STREAM: begin
            if (rx_valid) begin
                tmr <= 0;
                case (nbyte)
                2'd0: if (rx_byte[3]) begin   // bit 3 is always 1 in the first byte
                    b0    <= rx_byte;
                    nbyte <= 2'd1;
                end
                2'd1: if (b0 == 8'hAA && rx_byte == 8'h00) begin
                    // not a packet: the mouse was re-plugged and announced itself
                    // (self-test passed, ID 0). It is silent until enabled again.
                    nbyte   <= 0;
                    ready   <= 1'b0;
                    tx_byte <= 8'hF4;
                    tx_req  <= 1'b1;
                    istate  <= I_ENABLE;
                end else begin
                    b1    <= rx_byte;
                    nbyte <= 2'd2;
                end
                default: begin
                    nbyte <= 0;
                    dx    <= {b0[4], b1};
                    dy    <= {b0[5], rx_byte};
                    btn_l <= b0[0];
                    btn_r <= b0[1];
                    valid <= 1'b1;
                end
                endcase
            end else if (nbyte != 0 && tmr == T_WATCHDOG)
                nbyte <= 0;                   // packet abandoned midway: resynchronise
        end

        default: istate <= I_POWERUP;
        endcase

        if (rst) begin
            istate <= I_POWERUP;
            tmr    <= 0;
            tx_req <= 1'b0;
            ready  <= 1'b0;
            btn_l  <= 1'b0;
            btn_r  <= 1'b0;
            dx     <= 0;
            dy     <= 0;
            nbyte  <= 0;
        end
    end
endmodule
