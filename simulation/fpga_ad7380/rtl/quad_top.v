// Верхній рівень FPGA етапу 2 (варіант з AD7380-4 через SPI): AD7380 -> усереднення -> X, Y -> кут -> фільтр -> пакет trk_link -> UART.
`timescale 1ns/1ps
module quad_top #(
    parameter CLK_HZ      = 50_000_000,
    parameter BAUD        = 115200,     // має збігатися з TRK_BAUD у track.h (для 5 кГц: >= 1 Мбод)
    parameter PERIOD_CLKS = 50,         // 1 MSPS
    parameter N_AVG       = 200,        // -> 5 кГц
    parameter POL         = 1,          // THS4551 + AD7380: код росте зі світлом
    parameter S_MIN       = 2000,
    parameter XSAT_Q15    = 31785,
    parameter IIR_SHIFT   = 0,
    parameter SIGN_X      = 1,
    parameter SIGN_Y      = -1,
    parameter LUT_FILE    = "ang_lut.hex"
)(
    input  wire        clk,
    input  wire        rst,
    // AD7380-4, 4-провідний SPI
    output wire        adc_cs_n,
    output wire        adc_sclk,
    input  wire [3:0]  adc_sdo,         // {SDOD, SDOC, SDOB, SDOA}
    // калібрування: коди каналів без цілі {D, C, B, A}
    input  wire [127:0] base,       // {D, C, B, A} по 32 біти: сума N_AVG відліків без цілі
    // до Stellar (USART6 RX)
    output wire        uart_tx,
    output wire        adc_err
);
    wire [63:0]        smp;
    wire               smp_valid, mid_pulse, res_valid, target;
    wire signed [15:0] dx, dy, xq, yq;
    wire signed [25:0] sum;
    wire [31:0]        n_sent, n_dropped;

    ad7380_if #(.PERIOD_CLKS(PERIOD_CLKS)) adc (
        .clk(clk), .rst(rst), .en(1'b1),
        .cs_n(adc_cs_n), .sclk(adc_sclk), .sdo(adc_sdo),
        .data(smp), .valid(smp_valid), .err(adc_err));

    quad_proc #(.N_AVG(N_AVG), .POL(POL), .S_MIN(S_MIN), .XSAT_Q15(XSAT_Q15), .IIR_SHIFT(IIR_SHIFT),
                .SIGN_X(SIGN_X), .SIGN_Y(SIGN_Y), .LUT_FILE(LUT_FILE)) proc (
        .clk(clk), .rst(rst), .smp(smp), .smp_valid(smp_valid), .base(base),
        .mid_pulse(mid_pulse), .res_valid(res_valid), .target(target),
        .dx(dx), .dy(dy), .xq(xq), .yq(yq), .sum(sum));

    trk_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) link (
        .clk(clk), .rst(rst), .mid_pulse(mid_pulse), .res_valid(res_valid), .target(target),
        .dx(dx), .dy(dy), .tx(uart_tx), .n_sent(n_sent), .n_dropped(n_dropped));
endmodule
