`timescale 1ns/1ps
// A real 8N1 serial source. Send guard packets until the controller opens
// capture. Change plane and packet indices only between whole packets.
module mock_lidar #(parameter integer DIV=353) (
    input logic clk, rst, start, active, stop,
    input logic [15:0] plane,
    output logic tx
);
    (* rom_style="block" *) logic [9:0] lookup [0:7319];
    (* rom_style="block" *) logic [7:0] payload [0:65535];
    initial begin
        $readmemh("mock_index.mem",lookup);
        $readmemh("mock_bytes.mem",payload);
    end
    logic [5:0] packet_no, byte_no;
    logic [12:0] packet_addr;
    logic [9:0] packet_id;
    logic [7:0] octet;
    logic [3:0] bit_no;
    logic [9:0] bits;
    logic [16:0] timer;
    logic running;
    typedef enum logic [2:0] {WAITING, INDEX_ROM, BYTE_ROM, LOAD, SEND, GAP} state_t;
    state_t state;
    always_ff @(posedge clk) begin
        packet_id <= lookup[packet_addr];
        octet <= payload[{packet_id,byte_no}];
    end
    assign tx = state == SEND ? bits[0] : 1'b1;
    always_ff @(posedge clk) begin
        if (rst) begin
            state <= WAITING;
            running <= 0;
            packet_no <= 0;
            packet_addr <= 0;
            byte_no <= 0;
        end else begin
            if (start) running <= 1;
            if (stop) running <= 0;
            case (state)
                WAITING: if (running && !stop) begin
                    packet_addr <= active ? plane * 61 + packet_no : 0;
                    packet_no <= !active || packet_no == 60 ? 0 : packet_no + 1'b1;
                    byte_no <= 0;
                    state <= INDEX_ROM;
                end
                INDEX_ROM: state <= BYTE_ROM;
                BYTE_ROM: state <= LOAD;
                LOAD: begin
                    bits <= {1'b1,octet,1'b0};
                    timer <= DIV-1;
                    bit_no <= 0;
                    state <= SEND;
                end
                SEND: if (timer != 0) timer <= timer-1'b1;
                else if (bit_no != 9) begin
                    bits <= {1'b1,bits[9:1]};
                    bit_no <= bit_no+1'b1;
                    timer <= DIV-1;
                end else if (byte_no != 46) begin
                    byte_no <= byte_no+1'b1;
                    state <= BYTE_ROM;
                end else begin
                    timer <= 170*DIV-1;
                    state <= GAP;
                end
                GAP: if (timer == 0) state <= WAITING;
                     else timer <= timer-1'b1;
                default: state <= WAITING;
            endcase
        end
    end
endmodule
