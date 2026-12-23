`timescale 1ns/1ps
// J5 USB HID bridge, PS/2 set 2. Use make codes (including key repeat)
// so a lost break or a disconnected keyboard cannot leave the camera spinning.
module look_keys #(parameter integer CLK_HZ=81250000) (
    input wire clk, rst, ps2_clk, ps2_data,
    input wire [5:0] displayed_yaw,
    output logic [5:0] yaw, pitch
);
    (* ASYNC_REG="TRUE" *) logic [1:0] ck=3, dat=3;
    logic [7:0] history='1;
    logic high;
    wire fall = high && !(|history);
    always_ff @(posedge clk) begin
        ck <= {ck[0],ps2_clk};
        dat <= {dat[0],ps2_data};
        history <= {history[6:0],ck[1]};
        if (&history || rst) high <= 1;
        else if (fall) high <= 0;
    end

    localparam integer GAP = CLK_HZ/50;
    logic [$clog2(GAP+1)-1:0] age;
    logic [3:0] n;
    logic [8:0] bits;
    logic extended, released;
    logic [5:0] home;
    always_ff @(posedge clk) begin
        if (rst) begin
            age <= 0;
            n <= 0;
            extended <= 0;
            released <= 0;
            home <= 0;
            yaw <= 0;
            pitch <= 0;
        end else if (fall) begin
            age <= 0;
            if (n == 0) begin
                if (!dat[1]) n <= 1;
            end else if (n < 10) begin
                bits <= {dat[1],bits[8:1]};
                n <= n + 1'b1;
            end else begin
                n <= 0;
                released <= 0;
                extended <= 0;
                if (dat[1] && (^bits)) begin
                    if (bits[7:0] == 8'he0) extended <= 1;
                    else if (bits[7:0] == 8'hf0) begin
                        released <= 1;
                        extended <= extended;
                    end else if (!released) begin
                        case ({extended,bits[7:0]})
                            9'h16b: yaw <= yaw + 6'd1;  // left
                            9'h174: yaw <= yaw - 6'd1;  // right
                            9'h175: if (pitch != 6'd12) pitch <= pitch + 6'd1;
                            9'h172: if (pitch != 6'd52) pitch <= pitch - 6'd1;
                            9'h02b: home <= displayed_yaw; // F
                            9'h029: begin yaw <= home; pitch <= 0; end // space
                            9'h032: begin yaw <= home + 6'd32; pitch <= 0; end // B
                            default: ;
                        endcase
                    end
                end
            end
        end else if (age < GAP) age <= age + 1'b1;
        else begin
            n <= 0;
            extended <= 0;
            released <= 0;
        end
    end
endmodule
