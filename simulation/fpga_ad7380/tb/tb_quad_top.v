// Тестбенч FPGA етапу 2: модель AD7380-4 (SPI) віддає коди з Python-моделі, FPGA рахує кут і шле пакети.
// Пише:  fpga_results.txt  - кожен результат (X, Y, кут, сума, затримка від захоплення останнього відліку)
//        uart_bytes.txt    - байти, прийняті з UART (декодер у тестбенчі), з часом початку
// Порівняння з Python-еталоном: simulation/fpga_ad7380/check_results.py.
// Параметри (кількість відліків, пороги, бод) - у build/params.vh, його пише gen_vectors.py.
`timescale 1ns/1ps
`include "params.vh"
module tb_quad_top;
    localparam CLK_NS = 20;                                   // 50 МГц
    localparam CPB    = (50_000_000 + `BAUD / 2) / `BAUD;
    localparam real BIT_NS = CPB * CLK_NS;

    reg clk = 1'b0, rst = 1'b1;
    always #(CLK_NS / 2) clk = ~clk;

    wire        cs_n, sclk, tx, adc_err, adc_done;
    wire [3:0]  sdo;
    reg  [127:0] base = `BASE;

    ad7380_model #(.NCONV(`NCONV), .FILE("adc_codes.hex")) adc (
        .cs_n(cs_n), .sclk(sclk), .sdo(sdo), .done(adc_done));

    quad_top #(.BAUD(`BAUD), .N_AVG(`N_AVG), .S_MIN(`S_MIN), .XSAT_Q15(`XSAT),
               .IIR_SHIFT(`IIR_SHIFT), .LUT_FILE("ang_lut.hex")) dut (
        .clk(clk), .rst(rst),
        .adc_cs_n(cs_n), .adc_sclk(sclk), .adc_sdo(sdo),
        .base(base), .uart_tx(tx), .adc_err(adc_err));

    integer fr, fu, nres = 0, b, uart_err = 0;
    reg [7:0] rx;
    realtime t0, lat;

    initial begin
        fr = $fopen("fpga_results.txt", "w");
        fu = $fopen("uart_bytes.txt", "w");
        if ($test$plusargs("vcd")) begin
            $dumpfile("tb.vcd");
            $dumpvars(0, tb_quad_top);
        end
        #(10 * CLK_NS) rst = 1'b0;
    end

    initial if ($test$plusargs("vcd_short")) begin          // лише перші 40 мкс: кілька кадрів SPI крупно
        $dumpfile("tb_short.vcd");
        $dumpvars(0, tb_quad_top);
        #(40_000) $dumpoff;
    end

    // ---- результати обробки ----
    always @(posedge clk) begin
        if (dut.proc.res_valid) begin
            lat = $realtime - adc.t_conv[(nres + 1) * `N_AVG - 1];
            $fwrite(fr, "%0d %0d %0d %0d %0d %0d %0d %0.1f\n", nres, dut.proc.target,
                    dut.proc.xq, dut.proc.yq, dut.proc.dx, dut.proc.dy, dut.proc.sum, lat);
            nres = nres + 1;
        end
    end

    // ---- приймач UART (як USART6 на Stellar) ----
    always begin
        @(negedge tx);
        t0 = $realtime;
        #(BIT_NS * 1.5);
        for (b = 0; b < 8; b = b + 1) begin
            rx[b] = tx;
            #(BIT_NS);
        end
        if (tx !== 1'b1) begin
            uart_err = uart_err + 1;
            $display("UART: немає стоп-біта, t=%0t", $time);
        end
        $fwrite(fu, "%02x %0.1f\n", rx, t0);
    end

    // ---- кінець ----
    initial begin
        wait (adc_done);
        #(400_000);                                          // дочекатися останнього результату й пакета
        $display("Результатів: %0d, пакетів відправлено: %0d, пропущено (новіший замість старого): %0d",
                 nres, dut.link.n_sent, dut.link.n_dropped);
        $display("Помилок AD7380: %0d, adc_err: %0d, помилок UART: %0d", adc.errors, adc_err, uart_err);
        $fclose(fr);
        $fclose(fu);
        $finish;
    end
endmodule
