// Поведінкова модель AD7380-4 для тестбенча: віддає коди з файлу і перевіряє таймінги.
// Коди: adc_codes.hex, по 4 рядки (A, B, C, D) на перетворення.
// ПРИПУЩЕННЯ (як в ad7380_if.v): спад CS запускає перетворення, через T_CONV_NS на SDOx з'являється
// старший біт цього ж перетворення, далі новий біт на кожному спаді SCLK.
// Перевіряє: SCLK не раніше T_CONV_NS після спаду CS; період вибірки >= T_CYC_MIN_NS (4 MSPS);
// CS у високому стані >= T_CSH_MIN_NS; рівно 16 імпульсів SCLK у кадрі; період SCLK >= 12,5 нс (80 МГц).
`timescale 1ns/1ps
module ad7380_model #(
    parameter NCONV        = 1000,
    parameter FILE         = "adc_codes.hex",
    parameter T_CONV_NS    = 190,
    parameter T_CYC_MIN_NS = 250,
    parameter T_CSH_MIN_NS = 10,
    parameter T_SCLK_MIN_NS = 12.5
)(
    input  wire       cs_n,
    input  wire       sclk,
    output reg  [3:0] sdo,
    output reg        done
);
    reg [15:0] mem [0:4 * NCONV - 1];
    initial $readmemh(FILE, mem);

    realtime t_conv [0:NCONV - 1];
    realtime t_fall = -1.0e9, t_rise_cs = -1.0e9, t_sclk = -1.0e9;
    integer  ci = 0, errors = 0, nclk = 0;
    reg [15:0] sa, sb, sc, sd;

    initial begin sdo = 4'bzzzz; done = 1'b0; end

    always @(negedge cs_n) begin
        if ($realtime - t_fall < T_CYC_MIN_NS) begin
            errors = errors + 1; $display("AD7380: період вибірки %0t < %0d нс", $realtime - t_fall, T_CYC_MIN_NS);
        end
        if ($realtime - t_rise_cs < T_CSH_MIN_NS) begin
            errors = errors + 1; $display("AD7380: CS у високому стані менше %0d нс", T_CSH_MIN_NS);
        end
        t_fall = $realtime;
        nclk = 0;
        sdo = 4'bxxxx;
        if (ci < NCONV) begin
            t_conv[ci] = $realtime;
            sa = mem[4 * ci]; sb = mem[4 * ci + 1]; sc = mem[4 * ci + 2]; sd = mem[4 * ci + 3];
            ci = ci + 1;
        end
        #(T_CONV_NS);
        if (!cs_n) sdo = {sd[15], sc[15], sb[15], sa[15]};
    end

    always @(posedge sclk) if (!cs_n) begin
        if ($realtime - t_fall < T_CONV_NS) begin
            errors = errors + 1; $display("AD7380: SCLK під час перетворення, t=%0t", $realtime);
        end
        if ($realtime - t_sclk < T_SCLK_MIN_NS) begin
            errors = errors + 1; $display("AD7380: SCLK швидше 80 МГц");
        end
        t_sclk = $realtime;
        nclk = nclk + 1;
    end

    always @(negedge sclk) if (!cs_n) begin
        sa = sa << 1; sb = sb << 1; sc = sc << 1; sd = sd << 1;
        sdo = {sd[15], sc[15], sb[15], sa[15]};
    end

    always @(posedge cs_n) begin
        if (t_fall > 0 && nclk != 16) begin
            errors = errors + 1; $display("AD7380: у кадрі %0d імпульсів SCLK замість 16", nclk);
        end
        t_rise_cs = $realtime;
        sdo = 4'bzzzz;
        if (ci == NCONV) done = 1'b1;
    end
endmodule
