// UART-передавач 8N1.
`timescale 1ns/1ps
module uart_tx #(
    parameter CLKS_PER_BIT = 434     // 50 МГц / 115200
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       start,
    input  wire [7:0] data,
    output reg        tx,
    output wire       busy
);
    reg [9:0]  sh;
    reg [3:0]  nbit;
    reg [15:0] cnt;
    reg        act;
    assign busy = act;

    always @(posedge clk) begin
        if (rst) begin
            tx <= 1'b1; act <= 1'b0; cnt <= 0; nbit <= 0; sh <= 10'h3FF;
        end else if (!act) begin
            tx <= 1'b1;
            if (start) begin
                sh <= {1'b1, data, 1'b0};    // стоп, дані (молодший біт першим), старт
                act <= 1'b1; cnt <= 0; nbit <= 0;
            end
        end else begin
            tx <= sh[0];
            if (cnt == CLKS_PER_BIT - 1) begin
                cnt <= 0;
                sh <= {1'b1, sh[9:1]};
                if (nbit == 4'd9) act <= 1'b0;
                else nbit <= nbit + 1'b1;
            end else cnt <= cnt + 1'b1;
        end
    end
endmodule
