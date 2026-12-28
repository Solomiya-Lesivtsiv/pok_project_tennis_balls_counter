// Обробка квадранта: усереднення N_AVG відліків -> струми секторів -> X, Y -> кут -> фільтр.
//
// 1. Сума N_AVG відліків кожного каналу (ковзного вікна нема: вікно за вікном, 150 кГц / 30 = 5 кГц).
//    Ділити на N_AVG не треба: X і Y - відношення, масштаб скорочується.
// 2. Струм сектора (в кодах АЦП): i_k = base_k - acc_k.
//    TIA інвертує (Vout = VREF - I*Rf), base_k - СУМА N_AVG відліків каналу без цілі
//    (VREF мінус темновий струм і фон), тобто фон з точністю 1/N_AVG LSB.
//    Раніше base_k був кодом ОДНОГО відліку і множився на N_AVG: округлення до 1 LSB давало
//    до 0,5*N_AVG кодів похибки на канал (до 60 у S), а для далекої цілі (S ~ 300 на 50 м) це 20 %.
//    base_k - вхід модуля: його ставить калібрування (сума вікна без цілі), а не константа.
//    POL = -1: i_k = base_k - acc_k (TIA напряму на АЦП, код падає зі світлом);
//    POL = +1: i_k = acc_k - base_k (через THS4551 на AD7380: Vdiff = 0,866 * I * Rf, код росте зі світлом).
// 3. S = A+B+C+D, X = (B-D)/S, Y = (C-A)/S у Q0.15 (знак окремо), ділення 15 тактів на кожну вісь.
//    Сектори за даташитом: C зверху, B праворуч, A знизу, D ліворуч.
// 4. Кут з калібрувальної таблиці (LUT, 257 точок по |X| від 0 до 1, лінійна інтерполяція),
//    одиниці 0,001 град (як прапорець FINE у trk_link.h). Таблицю робить simulation/fpga_ad7380/gen_vectors.py.
// 5. Ціль є, якщо S >= S_MIN і |X|, |Y| < XSAT_Q15 (за межею S-крива пласка, кут невідомий).
// 6. IIR першого порядку: f += (a - f) >>> IIR_SHIFT (0 = без фільтра). Після втрати цілі
//    перший вимір береться як є.
// 7. Знаки під пакет: dx + праворуч, dy + ВНИЗ, тому SIGN_Y = -1 (Y фотодіода + вгору).
//    Якщо лінза перевертає зображення, змінити SIGN_X / SIGN_Y.
`timescale 1ns/1ps
module quad_proc #(
    parameter N_AVG     = 30,
    parameter POL       = -1,        // знак: див. п. 2
    parameter S_MIN     = 2000,
    parameter XSAT_Q15  = 31785,     // 0,97
    parameter IIR_SHIFT = 0,
    parameter SIGN_X    = 1,
    parameter SIGN_Y    = -1,
    parameter LUT_FILE  = "ang_lut.hex"
)(
    input  wire               clk,
    input  wire               rst,
    input  wire [63:0]        smp,        // {D, C, B, A}, доповняльний код
    input  wire               smp_valid,
    input  wire [127:0]       base,       // {D, C, B, A} по 32 біти: сума N_AVG відліків каналу без цілі
    output reg                mid_pulse,  // середина вікна усереднення (момент "зйомки" для age_us)
    output reg                res_valid,
    output reg                target,
    output reg signed [15:0]  dx,         // 0,001 град
    output reg signed [15:0]  dy,
    output reg signed [15:0]  xq,         // X, Q0.15
    output reg signed [15:0]  yq,
    output reg signed [25:0]  sum
);
    localparam S_IDLE = 3'd0, S_SUM = 3'd1, S_DX = 3'd2, S_WX = 3'd3, S_WY = 3'd4, S_LUT = 3'd5, S_OUT = 3'd6;

    reg signed [15:0] lut [0:256];
    initial $readmemh(LUT_FILE, lut);

    wire signed [15:0] c0 = smp[15:0],  c1 = smp[31:16],  c2 = smp[47:32],  c3 = smp[63:48];
    // сума 30 кодів вміщується в 26 біт зі знаком (|30 * 32768| < 2^25), старші біти слова не потрібні
    wire signed [25:0] nb0 = base[25:0], nb1 = base[57:32], nb2 = base[89:64], nb3 = base[121:96];

    reg signed [25:0] acc0, acc1, acc2, acc3;
    reg signed [25:0] iA, iB, iC, iD, nx, ny, S;
    reg [7:0]  cnt;
    reg [2:0]  st;
    reg [14:0] qx, qy;
    reg signed [15:0] ax, ay, fx, fy;
    reg        have, ok;

    // ділення: одне на дві осі
    reg          div_start;
    reg  [25:0]  div_num;
    wire [14:0]  div_q;
    wire         div_done;
    udiv15 #(.W(26)) div (.clk(clk), .rst(rst), .start(div_start), .num(div_num),
                          .den(S[25:0]), .q(div_q), .done(div_done));

    function [25:0] abs26(input signed [25:0] v);
        abs26 = v[25] ? -v : v;
    endfunction

    // кут за |X| у Q0.15: таблиця + лінійна інтерполяція
    function signed [15:0] lut_interp(input [14:0] q);
        reg [8:0]          i;
        reg [6:0]          f;
        reg signed [16:0]  d;
        reg signed [24:0]  p;
        begin
            i = {1'b0, q[14:7]};
            f = q[6:0];
            d = lut[i + 9'd1] - lut[i];
            p = d * $signed({1'b0, f});
            lut_interp = lut[i] + (p >>> 7);
        end
    endfunction

    reg signed [16:0] ex, ey;
    reg signed [15:0] nfx, nfy;

    always @(posedge clk) begin
        mid_pulse <= 1'b0;
        res_valid <= 1'b0;
        div_start <= 1'b0;
        if (rst) begin
            acc0 <= 0; acc1 <= 0; acc2 <= 0; acc3 <= 0; cnt <= 0; st <= S_IDLE;
            have <= 1'b0; fx <= 0; fy <= 0; target <= 1'b0; dx <= 0; dy <= 0; xq <= 0; yq <= 0; sum <= 0;
        end else begin
            // ---- усереднення ----
            if (smp_valid) begin
                if (cnt == N_AVG / 2) mid_pulse <= 1'b1;
                if (cnt == N_AVG - 1) begin
                    iA <= (POL > 0) ? (acc0 + c0) - nb0 : nb0 - (acc0 + c0);
                    iB <= (POL > 0) ? (acc1 + c1) - nb1 : nb1 - (acc1 + c1);
                    iC <= (POL > 0) ? (acc2 + c2) - nb2 : nb2 - (acc2 + c2);
                    iD <= (POL > 0) ? (acc3 + c3) - nb3 : nb3 - (acc3 + c3);
                    acc0 <= 0; acc1 <= 0; acc2 <= 0; acc3 <= 0; cnt <= 0;
                    st <= S_SUM;
                end else begin
                    acc0 <= acc0 + c0; acc1 <= acc1 + c1; acc2 <= acc2 + c2; acc3 <= acc3 + c3;
                    cnt <= cnt + 1'b1;
                end
            end

            // ---- обчислення ----
            case (st)
            S_SUM: begin
                S  <= iA + iB + iC + iD;
                nx <= iB - iD;
                ny <= iC - iA;
                st <= S_DX;
            end
            S_DX: begin
                if (S <= 0) begin
                    qx <= 15'h7FFF; qy <= 15'h7FFF; st <= S_LUT;   // світла нема
                end else begin
                    div_num <= abs26(nx); div_start <= 1'b1; st <= S_WX;
                end
            end
            S_WX: if (div_done) begin
                qx <= div_q;
                div_num <= abs26(ny); div_start <= 1'b1; st <= S_WY;
            end
            S_WY: if (div_done) begin
                qy <= div_q; st <= S_LUT;
            end
            S_LUT: begin
                ax <= nx[25] ? -lut_interp(qx) : lut_interp(qx);
                ay <= ny[25] ? -lut_interp(qy) : lut_interp(qy);
                ok <= (S >= S_MIN) && (qx < XSAT_Q15) && (qy < XSAT_Q15);
                st <= S_OUT;
            end
            S_OUT: begin
                if (ok) begin
                    if (!have || IIR_SHIFT == 0) begin
                        nfx = ax; nfy = ay;
                    end else begin
                        ex = ax - fx; ey = ay - fy;
                        nfx = fx + (ex >>> IIR_SHIFT);
                        nfy = fy + (ey >>> IIR_SHIFT);
                    end
                    fx <= nfx; fy <= nfy; have <= 1'b1;
                    dx <= SIGN_X * nfx;
                    dy <= SIGN_Y * nfy;
                end else begin
                    have <= 1'b0; dx <= 0; dy <= 0;
                end
                target <= ok;
                xq  <= nx[25] ? -$signed({1'b0, qx}) : $signed({1'b0, qx});
                yq  <= ny[25] ? -$signed({1'b0, qy}) : $signed({1'b0, qy});
                sum <= S;
                res_valid <= 1'b1;
                st <= S_IDLE;
            end
            default: ;
            endcase
        end
    end
endmodule
