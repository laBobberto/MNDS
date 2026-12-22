`timescale 1ns/1ps

// ============================================================================
// tb_full_chain.v
// Сквозная симуляция всей схемы:
//   ПЛИС 1 (top_master) -> DAC121S101 -> Точка 1 -> MCP3201 -> ПЛИС 2 (top_slave_tsr) -> MCP4921 -> Точка 2
//
// Для ускорения симуляции в Icarus Verilog используем уменьшенный масштаб
// таймеров SPI и SAMPLE_DIV (при сохранении всех пропорций протокола).
// ============================================================================
module tb_full_chain;
    reg clk1 = 0;
    reg clk2 = 0;
    reg rst  = 0;
    reg trig_btn = 1'b1;

    // Небольшой сдвиг фаз (имитация двух независимых кварцев 27 МГц)
    always #18.500 clk1 = ~clk1;
    always #18.500 clk2 = ~clk2;

    // Реальное соотношение 27 МГц / 5 кГц = 5400, ускоренный SPI
    localparam integer SIM_HALF_SCLK = 4;
    localparam integer SIM_CS_SETUP  = 4;
    localparam integer SIM_CS_HOLD   = 4;
    localparam integer SIM_SAMPLE_DIV = 5400;

    // Провода ПЛИС 1 -> DAC121S101
    wire m_din, m_sclk, m_sync;
    wire [11:0] pt1_u12;
    wire        pt1_upd;

    top_master #(
        .SYNC_CHANNEL   (1),
        .NORM_SHIFT     (15),
        .SAMPLE_DIV     (SIM_SAMPLE_DIV),
        .WARMUP_STEPS   (1000),
        .HALF_SCLK_CLKS (SIM_HALF_SCLK),
        .CS_SETUP_CLKS  (SIM_CS_SETUP),
        .CS_HOLD_CLKS   (SIM_CS_HOLD)
    ) u_fpga1 (
        .iCLK  (clk1),
        .iRST  (rst),
        .oDIN     (m_din),
        .oSCLK    (m_sclk),
        .oSYNC    (m_sync),
        .iUART_RX (1'b1),
        .oUART_TX (),
        .oSYNC_TICK ()
    );

    model_dac121s101 u_dac1 (
        .iSYNC     (m_sync),
        .iSCLK     (m_sclk),
        .iDIN      (m_din),
        .oVOUT_U12 (pt1_u12),
        .oUPDATED  (pt1_upd)
    );

    // Провода Точка 1 -> MCP3201 -> ПЛИС 2
    wire adc_cs, adc_sclk, adc_dout;
    model_mcp3201 u_adc (
        .iVIN_U12 (pt1_u12),
        .iCS      (adc_cs),
        .iCLK     (adc_sclk),
        .oDOUT    (adc_dout)
    );

    // Провода ПЛИС 2 -> MCP4921 -> Точка 2
    wire s_din, s_sclk, s_sync;
    wire [5:0] leds;
    wire [11:0] pt2_u12;
    wire        pt2_upd;

    top_slave_tsr #(
        .SYNC_CHANNEL   (1),
        .NORM_SHIFT     (15),
        .WIN_SIZE       (400),
        .TSR_ITERS      (120),
        .SAMPLE_DIV     (SIM_SAMPLE_DIV),
        .DEBOUNCE_CLKS  (10),
        .HALF_SCLK_CLKS (SIM_HALF_SCLK),
        .CS_SETUP_CLKS  (SIM_CS_SETUP),
        .CS_HOLD_CLKS   (SIM_CS_HOLD)
    ) u_fpga2 (
        .iCLK      (clk2),
        .iRST      (rst),
        .iTRIG_BTN (trig_btn),
        .iADC_DOUT (adc_dout),
        .oADC_CS   (adc_cs),
        .oADC_SCLK (adc_sclk),
        .oDAC_SYNC (s_sync),
        .oDAC_SCLK (s_sclk),
        .oDAC_DIN  (s_din),
        .iUART_RX  (1'b1),
        .oUART_TX  (),
        .iSYNC_TICK(1'b0),
        .oLED      (leds)
    );

    model_mcp4921 u_dac2 (
        .iCS       (s_sync),
        .iSCK      (s_sclk),
        .iSDI      (s_din),
        .oVOUT_U12 (pt2_u12),
        .oUPDATED  (pt2_upd)
    );

    integer fd;
    integer sample_cnt;
    integer free_run_cnt;
    integer diff;
    integer max_free_diff;
    reg [2:0] prev_phase;

    wire [2:0] phase = u_fpga2.phase;

    initial begin
        fd = $fopen("/tmp/tb_waveforms.csv", "w");
        $fwrite(fd, "sample,phase,pt1_u12,pt2_u12,diff\n");

        rst = 1'b0;
        sample_cnt = 0;
        free_run_cnt = 0;
        max_free_diff = 0;
        prev_phase = 3'd0;

        repeat (10) @(negedge clk1);
        rst = 1'b1;
        // Подождём завершения WARMUP_STEPS=1000 + 1-й передачи ЦАП1 (~12000 тактов), затем нажмём S2
        repeat (13000) @(negedge clk2);
        trig_btn = 1'b0;
        repeat (20) @(negedge clk2);
        trig_btn = 1'b1;
        $display("Simulation started (after Master warmup): waiting for RECORD -> TSR -> CATCHUP -> FREE_RUN...");

        // Мониторинг по каждому обновлению ЦАП 2 или смене фазы
        while (free_run_cnt < 150) begin
            @(posedge clk2);
            if (u_fpga2.u_tsr.state == 4'd4 && u_fpga2.u_tsr.cd_done &&
                u_fpga2.u_tsr.tsr_idx == 10'd398 && (u_fpga2.u_tsr.iter_cnt % 20 == 0)) begin
                $display("  [TSR iter=%0d] sy=%0d (target=%0d)",
                         u_fpga2.u_tsr.iter_cnt, u_fpga2.u_tsr.cd_ny, u_fpga2.u_tsr.u_win_ram.mem[399]);
            end
            if (phase !== prev_phase) begin
                $display("[t=%0t] Phase changed: %0d -> %0d | Master(y=%0d) Slave(y=%0d) pt1=%0d missed=%0d",
                         $time, prev_phase, phase, u_fpga1.my, u_fpga2.u_tsr.sy, pt1_u12, u_fpga2.u_tsr.missed_cnt);
                if (prev_phase == 0 && phase == 1) begin
                    $display("  win_buf[0..4] = %0d, %0d, %0d, %0d, %0d | win_buf[398..399] = %0d, %0d",
                             u_fpga2.u_tsr.u_win_ram.mem[0], u_fpga2.u_tsr.u_win_ram.mem[1],
                             u_fpga2.u_tsr.u_win_ram.mem[2], u_fpga2.u_tsr.u_win_ram.mem[3],
                             u_fpga2.u_tsr.u_win_ram.mem[4],
                             u_fpga2.u_tsr.u_win_ram.mem[398], u_fpga2.u_tsr.u_win_ram.mem[399]);
                end
                prev_phase = phase;
            end

            if (u_fpga2.u_tsr.oDAC_GO) begin
                // Ждём завершения передачи в MCP4921 (через ~100 тактов)
                repeat (100) @(posedge clk2);
                diff = (pt1_u12 > pt2_u12) ? (pt1_u12 - pt2_u12) : (pt2_u12 - pt1_u12);
                $fwrite(fd, "%0d,%0d,%0d,%0d,%0d\n", sample_cnt, phase, pt1_u12, pt2_u12, diff);
                sample_cnt = sample_cnt + 1;

                if (phase == 3'd3) begin
                    free_run_cnt = free_run_cnt + 1;
                    if (free_run_cnt > 2 && diff > max_free_diff)
                        max_free_diff = diff;
                end
            end
        end

        $fclose(fd);
        $display("FREE_RUN check (150 samples after TSR+CATCHUP): max |pt1 - pt2| = %0d LSB (of 4096)", max_free_diff);

        // В автономном FREE_RUN с лёгким дрейфом кварцев 2 независимых ПЛИС ошибка
        // должна оставаться < 100 LSB (< 2.5% шкалы) в течение первых 150 отсчётов
        if (max_free_diff < 100) begin
            $display("PASS: Full chain (FPGA1 -> DAC121S101 -> MCP3201 -> FPGA2 TSR -> MCP4921) converged!");
            $finish(0);
        end else begin
            $display("FAIL: Sync error in FREE_RUN too large (%0d LSB)!", max_free_diff);
            $finish(1);
        end
    end
endmodule
