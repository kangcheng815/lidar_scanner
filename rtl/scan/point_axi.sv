// Single outstanding full-width AXI transaction, masked to one point.
// Master holds req, addr, we, wdata through ack. AW and W may stall independently.
`timescale 1ns/1ps
module point_axi (
    input logic clk, rst, req, we,
    input logic [21:0] addr,
    input logic [63:0] wdata,
    output logic [63:0] rdata,
    output logic ack, mem_error,
    output logic [26:0] awaddr, araddr,
    output logic [127:0] wd,
    output logic [15:0] strb,
    output logic awvalid, wvalid, arvalid, bready, rready,
    input logic awready, wready, arready, bvalid, rvalid,
    input logic [127:0] rd,
    input logic [1:0] bresp, rresp
);
    logic sent_addr, sent_data;
    assign awaddr = {2'b00,addr[21:1],4'b0};
    assign araddr = awaddr;
    assign wd = {2{wdata}};
    assign strb = addr[0] ? 16'hff00 : 16'h00ff;
    assign rdata = addr[0] ? rd[127:64] : rd[63:0];
    assign awvalid = req && we && !sent_addr;
    assign arvalid = req && !we && !sent_addr;
    assign wvalid = req && we && !sent_data;
    assign bready = sent_addr && sent_data;
    assign rready = sent_addr && !we;
    assign ack = (bready && bvalid) || (rready && rvalid);
    assign mem_error = ack && (we ? bresp != 0 : rresp != 0);
    always_ff @(posedge clk) begin
        if (rst || ack) begin
            sent_addr <= 0;
            sent_data <= 0;
        end else begin
            if ((awvalid && awready) || (arvalid && arready)) sent_addr <= 1;
            if (wvalid && wready) sent_data <= 1;
        end
    end
endmodule
