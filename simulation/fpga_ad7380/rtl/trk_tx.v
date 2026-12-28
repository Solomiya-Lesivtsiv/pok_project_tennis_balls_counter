// Пакет цілі у форматі firmware/potato2_scan_v2/Core/Inc/trk_link.h (18 байт), по UART на Stellar.
// Stellar приймає його без змін: замість плати VISION на той самий USART6 підключається FPGA.
//
//   0 0xAA  1 0x55  2 seq u16  4 flags  5 conf  6 age_us u32  10 dx i16  12 dy i16  14 size  15 ntgt
//   16 crc u16 = CRC-16/CCITT-FALSE по байтах 2..15
// flags = FINE (0x02, одиниці 0,001 град) | TARGET (0x01, якщо ціль є). Пакет іде на кожен результат,
// навіть без цілі (як у камери).
// age_us: мкс від середини вікна усереднення до початку відправки пакета.
//
// Якщо новий результат прийшов, поки старий пакет ще йде, береться найновіший (n_dropped + 1).
// 18 байт по 10 біт: при 115200 бод пакет іде 1,56 мс (до ~640 пакетів/с), для 5 кГц треба >= 1 Мбод.
`timescale 1ns/1ps
module trk_tx #(
    parameter CLK_HZ = 50_000_000,
    parameter BAUD   = 115200
)(
    input  wire               clk,
    input  wire               rst,
    input  wire               mid_pulse,
    input  wire               res_valid,
    input  wire               target,
    input  wire signed [15:0] dx,
    input  wire signed [15:0] dy,
    output wire               tx,
    output reg  [31:0]        n_sent,
    output reg  [31:0]        n_dropped
);
    localparam CPB    = (CLK_HZ + BAUD / 2) / BAUD;
    localparam US_DIV = CLK_HZ / 1_000_000;

    // ---- мікросекунди ----
    reg [15:0] pre;
    reg [31:0] now_us;
    always @(posedge clk) begin
        if (rst) begin pre <= 0; now_us <= 0; end
        else if (pre == US_DIV - 1) begin pre <= 0; now_us <= now_us + 1; end
        else pre <= pre + 1'b1;
    end

    // ---- UART ----
    reg        ustart;
    reg  [7:0] ubyte;
    wire       ubusy;
    uart_tx #(.CLKS_PER_BIT(CPB)) uart (.clk(clk), .rst(rst), .start(ustart), .data(ubyte),
                                        .tx(tx), .busy(ubusy));

    function [15:0] crc_byte(input [15:0] c, input [7:0] b);
        integer i;
        reg [15:0] x;
        begin
            x = c ^ {b, 8'h00};
            for (i = 0; i < 8; i = i + 1)
                x = x[15] ? ((x << 1) ^ 16'h1021) : (x << 1);
            crc_byte = x;
        end
    endfunction

    reg [31:0]        t_mid_win, p_tmid, age;
    reg               p_have, p_target;
    reg signed [15:0] p_dx, p_dy;
    reg [7:0]         pkt [0:15];
    reg               sending;
    reg [4:0]         idx;
    reg [15:0]        crc, seq;
    reg               take;

    always @(posedge clk) begin
        if (rst) begin
            t_mid_win <= 0; p_have <= 1'b0; sending <= 1'b0; idx <= 0; crc <= 16'hFFFF;
            seq <= 0; ustart <= 1'b0; ubyte <= 0; n_sent <= 0; n_dropped <= 0;
        end else begin
            if (mid_pulse) t_mid_win <= now_us;
            take = 1'b0;

            // ---- відправка ----
            if (ustart) begin
                ustart <= 1'b0;                       // busy підніметься в наступному такті
            end else if (!sending) begin
                if (p_have) begin                     // скласти новий пакет
                    age = now_us - p_tmid;
                    pkt[0]  <= 8'hAA;          pkt[1]  <= 8'h55;
                    pkt[2]  <= seq[7:0];       pkt[3]  <= seq[15:8];
                    pkt[4]  <= p_target ? 8'h03 : 8'h02;
                    pkt[5]  <= p_target ? 8'hFF : 8'h00;
                    pkt[6]  <= age[7:0];       pkt[7]  <= age[15:8];
                    pkt[8]  <= age[23:16];     pkt[9]  <= age[31:24];
                    pkt[10] <= p_dx[7:0];      pkt[11] <= p_dx[15:8];
                    pkt[12] <= p_dy[7:0];      pkt[13] <= p_dy[15:8];
                    pkt[14] <= 8'h00;          pkt[15] <= p_target ? 8'h01 : 8'h00;
                    seq <= seq + 1'b1;
                    p_have <= 1'b0; take = 1'b1;
                    sending <= 1'b1; idx <= 0; crc <= 16'hFFFF;
                end
            end else if (!ubusy) begin
                if (idx < 16) begin
                    ubyte <= pkt[idx];
                    if (idx >= 2) crc <= crc_byte(crc, pkt[idx]);
                end else if (idx == 16) ubyte <= crc[7:0];
                else                    ubyte <= crc[15:8];
                ustart <= 1'b1;
                if (idx == 17) begin sending <= 1'b0; n_sent <= n_sent + 1; end
                idx <= idx + 1'b1;
            end

            // ---- новий результат (після складання пакета: найновіший лишається в черзі) ----
            if (res_valid) begin
                if (p_have && !take) n_dropped <= n_dropped + 1;
                p_have <= 1'b1; p_target <= target; p_dx <= dx; p_dy <= dy; p_tmid <= t_mid_win;
            end
        end
    end
endmodule
