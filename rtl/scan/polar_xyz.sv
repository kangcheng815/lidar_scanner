// Vertical CORDIC with Q16 mm coordinates, Q12 centidegree residual.
// Horizontal Q16 sin/cos stay constant from ISSUE until the pipeline drains.
// The laser does not sweep a plane through the motor axis: it lies LATERAL mm beside it,
// leans by LEAN (Q16 slope, times height above the sensor) and sweeps a shallow cone,
// CONE (Q16 slope, times range).
`timescale 1ns/1ps
module polar_xyz #(
    parameter integer HEIGHT = 1300, RADIAL = 0, LATERAL = 0, LEAN = 0, CONE = 0,
    parameter bit COVER_RIGHT = 1, STORE_RANGE = 0
) (
    input logic clk, rst, start, consume,
    input logic [15:0] theta, distance,
    input logic [7:0] intensity,
    input logic signed [17:0] ca, sa,
    output logic idle, valid, clipped,
    output logic [63:0] point
);
    typedef enum logic [2:0] {IDLE, ROTATE, SKEW, ASIDE, PROJECT, SUM, PACK, HOLD} state_t;
    state_t state;
    logic [4:0] i;
    logic signed [34:0] x, y;
    logic signed [27:0] z;
    logic signed [53:0] xc, xs, es, ec, wx, wy, wz;
    // Live DDR metadata: 12-bit range in 16 mm units and 4-bit reflectivity.
    logic [15:0] metadata;
    logic [15:0] range;
    logic signed [47:0] leaning, coning;
    logic signed [35:0] aside;               // Q16 mm out of the ideal plane
    wire signed [34:0] up = COVER_RIGHT ? -y : y;
    // Both stay constant long before PROJECT. Registering them here keeps the
    // position table and the multipliers in separate clock cycles.
    logic signed [17:0] ca_q, sa_q;
    always_ff @(posedge clk) begin
        ca_q <= ca;
        sa_q <= sa;
    end

    function automatic signed [27:0] atan_step(input logic [4:0] n);
        case (n)
            0: atan_step = 18432000;
            1: atan_step = 10881045;
            2: atan_step = 5749245;
            3: atan_step = 2918407;
            4: atan_step = 1464867;
            5: atan_step = 733147;
            6: atan_step = 366663;
            7: atan_step = 183343;
            8: atan_step = 91673;
            9: atan_step = 45837;
            10: atan_step = 22918;
            11: atan_step = 11459;
            12: atan_step = 5730;
            13: atan_step = 2865;
            14: atan_step = 1432;
            15: atan_step = 716;
            16: atan_step = 358;
            17: atan_step = 179;
            default: atan_step = 0;
        endcase
    endfunction

    function automatic signed [21:0] mm(input logic signed [53:0] q);
        mm = (q + 54'sd2147483648 - (q < 0 ? 1 : 0)) >>> 32;
    endfunction
    function automatic logic outside16(input logic signed [21:0] v);
        outside16 = v < -32768 || v > 32767;
    endfunction
    wire signed [21:0] px = mm(wx), py = mm(wy), pz = mm(wz);
    wire signed [34:0] radius = $signed({1'b0,distance}) * 18'sd39797;
    wire signed [34:0] radial = x + RADIAL * 35'sd65536;
    assign idle = state == IDLE;
    assign valid = state == HOLD;

    always_ff @(posedge clk) begin
        if (rst) state <= IDLE;
        else case (state)
            IDLE: if (start) begin
                // Fold into the CORDIC convergence interval.
                x <= (theta > 9000 && theta < 27000) ? -radius : radius;
                y <= 0;
                z <= ($signed({1'b0,theta}) -
                      (theta <= 9000 ? 0 : theta < 27000 ? 18000 : 36000)) <<< 12;
                metadata <= STORE_RANGE ? {distance[15:4], intensity[7:4]} :
                                          {{3{intensity[7:4]}}, 4'd0};
                range <= distance;
                i <= 0;
                state <= ROTATE;
            end
            ROTATE: begin
                if (z >= 0) begin
                    x <= x - (y >>> i);
                    y <= y + (x >>> i);
                    z <= z - atan_step(i);
                end else begin
                    x <= x + (y >>> i);
                    y <= y - (x >>> i);
                    z <= z + atan_step(i);
                end
                i <= i + 1'b1;
                if (i == 17) state <= SKEW;
            end
            SKEW: begin
                leaning <= $signed(16'(LEAN)) * (up >>> 8);
                coning <= $signed(16'(CONE)) * $signed({1'b0,range});
                state <= ASIDE;
            end
            ASIDE: begin
                aside <= 36'(LATERAL * 65536) + 36'(leaning >>> 8) + 36'(coning);
                state <= PROJECT;
            end
            PROJECT: begin
                xc <= radial * ca_q;
                xs <= radial * sa_q;
                es <= aside * sa_q;
                ec <= aside * ca_q;
                wz <= (HEIGHT * 54'sd4294967296) + (54'(up) <<< 16);
                state <= SUM;
            end
            SUM: begin
                wx <= xc - es;
                wy <= xs + ec;
                state <= PACK;
            end
            PACK: begin
                point <= {px[15:0],py[15:0],pz[15:0],metadata};
                clipped <= outside16(px) || outside16(py) || outside16(pz);
                state <= HOLD;
            end
            HOLD: if (consume) state <= IDLE;
            default: state <= IDLE;
        endcase
    end
endmodule
