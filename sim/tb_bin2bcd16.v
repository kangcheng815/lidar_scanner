// Exhaustive check of rtl/bin2bcd16.v: every 16-bit input against integer
// division, digit by digit.
`timescale 1ns / 1ps
module tb_bin2bcd16;
    reg  [15:0] bin = 0;
    wire [19:0] bcd;
    bin2bcd16 dut (.bin(bin), .bcd(bcd));

    integer n, d, errors = 0;
    initial begin
        for (n = 0; n < 65536; n = n + 1) begin
            bin = n;
            #1;
            for (d = 0; d < 5; d = d + 1)
                if (bcd[4*d +: 4] !== (n / (10 ** d)) % 10) begin
                    if (errors < 10)
                        $display("FAIL: %0d -> %h, digit %0d is %0d", n, bcd, d, bcd[4*d +: 4]);
                    errors = errors + 1;
                end
        end
        if (errors == 0) $display("PASS: all 65536 values");
        else             $display("FAIL: %0d wrong digits", errors);
        $finish;
    end
endmodule
