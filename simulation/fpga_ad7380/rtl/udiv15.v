// Беззнакове ділення з результатом у Q0.15: q = floor(num * 2^15 / den), якщо num < den,
// інакше q = 32767 (насичення). Послідовне (відновлювальне) ділення: 15 тактів.
// Те саме в Python-еталоні: q = 32767 if a >= d else (a << 15) // d
`timescale 1ns/1ps
module udiv15 #(
    parameter W = 26
)(
    input  wire         clk,
    input  wire         rst,
    input  wire         start,
    input  wire [W-1:0] num,
    input  wire [W-1:0] den,
    output reg  [14:0]  q,
    output reg          done
);
    reg [W:0]   rem;
    reg [W-1:0] d;
    reg [3:0]   n;
    reg         busy;
    wire [W:0]  sh = {rem[W-1:0], 1'b0};

    always @(posedge clk) begin
        done <= 1'b0;
        if (rst) begin
            busy <= 1'b0; q <= 0; n <= 0; rem <= 0; d <= 0;
        end else if (start) begin
            if (num >= den) begin
                q <= 15'h7FFF; done <= 1'b1; busy <= 1'b0;
            end else begin
                rem <= {1'b0, num}; d <= den; q <= 0; n <= 0; busy <= 1'b1;
            end
        end else if (busy) begin
            if (sh >= {1'b0, d}) begin
                rem <= sh - {1'b0, d}; q <= {q[13:0], 1'b1};
            end else begin
                rem <= sh;             q <= {q[13:0], 1'b0};
            end
            if (n == 4'd14) begin busy <= 1'b0; done <= 1'b1; end
            n <= n + 1'b1;
        end
    end
endmodule
