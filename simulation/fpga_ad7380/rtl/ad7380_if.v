// Драйвер AD7380-4 (4 канали одночасно, послідовний інтерфейс у 4-провідному режимі: SDOA..SDOD).
//
// Кожні PERIOD_CLKS тактів:
//   1. CS_n -> 0: спадаючий фронт CS запускає перетворення всіх 4 каналів одночасно.
//   2. Чекаємо TCONV_CLKS тактів (перетворення, tCONVERT).
//   3. 16 імпульсів SCLK (SCLK = clk/2 = 25 МГц): АЦП виставляє наступний біт на спаді SCLK,
//      FPGA читає 4 лінії SDOA..SDOD на фронті SCLK, старший біт першим.
//   4. CS_n -> 1, valid = 1, data = {D, C, B, A}.
//
// ПРИПУЩЕННЯ (даташит AD7380-4 тут не завантажився; перевірити перед залізом):
//   - у кадрі читається результат перетворення, запущеного ЦИМ САМИМ спадом CS (без конвеєрної затримки);
//   - tCONVERT <= 190 нс (TCONV_CLKS = 10 тактів = 200 нс);
//   - АЦП уже переведено в 4-провідний режим (якщо за замовчуванням він 1- чи 2-провідний,
//     потрібен один запис регістра по SDI після ввімкнення).
`timescale 1ns/1ps
module ad7380_if #(
    parameter PERIOD_CLKS = 50,     // 50 МГц / 50 = 1 MSPS
    parameter TCONV_CLKS  = 10,     // 200 нс
    parameter NBITS       = 16
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    output reg         cs_n,
    output reg         sclk,
    input  wire [3:0]  sdo,         // {SDOD, SDOC, SDOB, SDOA}
    output reg  [63:0] data,        // {D, C, B, A}, доповняльний код
    output reg         valid,
    output wire        err          // у AD7380 нема BUSY: перевіряти нічого, лишено для сумісності
);
    localparam S_IDLE = 2'd0, S_CONV = 2'd1, S_READ = 2'd2;
    reg [1:0]  st;
    reg [15:0] per;                 // лічильник періоду вибірки
    reg [7:0]  t;                   // лічильник тактів перетворення
    reg [4:0]  nb;                  // прочитано бітів
    reg [15:0] sa, sb, sc, sd;      // зсувні регістри каналів A..D
    assign err = 1'b0;

    always @(posedge clk) begin
        valid <= 1'b0;
        if (rst) begin
            st <= S_IDLE; per <= 0; cs_n <= 1'b1; sclk <= 1'b0; t <= 0; nb <= 0;
        end else begin
            per <= (per == PERIOD_CLKS - 1) ? 16'd0 : per + 1'b1;
            case (st)
            S_IDLE: if (en && per == 0) begin
                cs_n <= 1'b0; t <= 0; st <= S_CONV;            // спад CS: старт перетворення
            end
            S_CONV: begin
                t <= t + 1'b1;
                if (t == TCONV_CLKS - 1) begin nb <= 0; sclk <= 1'b0; st <= S_READ; end
            end
            S_READ: begin
                if (!sclk) begin                               // фронт SCLK: читаємо біт
                    sclk <= 1'b1;
                    sa <= {sa[14:0], sdo[0]}; sb <= {sb[14:0], sdo[1]};
                    sc <= {sc[14:0], sdo[2]}; sd <= {sd[14:0], sdo[3]};
                    nb <= nb + 1'b1;
                end else begin                                 // спад SCLK: АЦП виставляє наступний біт
                    sclk <= 1'b0;
                    if (nb == NBITS) begin
                        cs_n <= 1'b1;
                        data <= {sd, sc, sb, sa};
                        valid <= 1'b1;
                        st <= S_IDLE;
                    end
                end
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
