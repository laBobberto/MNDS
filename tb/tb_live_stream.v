`timescale 1ns/1ps

// ============================================================================
// tb_live_stream.v
// Потоковая симуляция Verilog (Icarus Verilog) всей цепочки ПЛИС 1 -> ЦАП 1 -> АЦП -> ПЛИС 2 -> ЦАП 2
// для интерактивного отображения в GUI sim/tsr_live_gui.py.
// Выводит строки формата: "P=X A=XXX D=XXX E=XXX" (совместимо с UART ПЛИС 2).
// ============================================================================
module tb_live_stream;
    reg clk1 = 0;
    reg clk2 = 0;
    reg rst  = 0;
    reg trig_btn   = 1'b1;
    reg stream_en  = 1'b0;

    always #18.500 clk1 = ~clk1;
    always #18.500 clk2 = ~clk2;

    localparam integer SIM_HALF_SCLK  = 4;
    localparam integer SIM_CS_SETUP   = 4;
    localparam integer SIM_CS_HOLD    = 4;
    localparam integer SIM_SAMPLE_DIV = 5400;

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
        .iCLK     (clk1),
        .iRST     (rst),
        .oDIN     (m_din),
        .oSCLK    (m_sclk),
        .oSYNC      (m_sync),
        .iUART_RX   (1'b1),
        .oUART_TX   (),
        .oSYNC_TICK ()
    );

    model_dac121s101 u_dac1 (
        .iSYNC     (m_sync),
        .iSCLK     (m_sclk),
        .iDIN      (m_din),
        .oVOUT_U12 (pt1_u12),
        .oUPDATED  (pt1_upd)
    );

    wire adc_cs, adc_sclk, adc_dout;
    model_mcp3201 u_adc (
        .iVIN_U12 (pt1_u12),
        .iCS      (adc_cs),
        .iCLK     (adc_sclk),
        .oDOUT    (adc_dout)
    );

    wire s_din, s_sclk, s_sync;
    wire [5:0]  leds;
    wire [11:0] pt2_u12;
    wire        pt2_upd;

    top_slave_tsr #(
        .SYNC_CHANNEL   (1),
        .NORM_SHIFT     (15),
        .WIN_SIZE       (400),
        .TSR_ITERS      (80),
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
        .iUART_RX   (1'b1),
        .oUART_TX   (),
        .iSYNC_TICK (1'b0),
        .oLED       (leds)
    );

    model_mcp4921 u_dac2 (
        .iCS       (s_sync),
        .iSCK      (s_sclk),
        .iSDI      (s_din),
        .oVOUT_U12 (pt2_u12),
        .oUPDATED  (pt2_upd)
    );

    wire [11:0] diff_u12 = (pt1_u12 >= pt2_u12) ? (pt1_u12 - pt2_u12) : (pt2_u12 - pt1_u12);

    integer sample_cnt = 0;
    always @(posedge pt1_upd) begin
        if (stream_en) begin
            sample_cnt <= sample_cnt + 1;
            if ((sample_cnt % 5) == 0) begin
                $display("M=%04X %04X %04X", u_fpga1.mx[27:12], u_fpga1.my[27:12], u_fpga1.mz[27:12]);
                $display("P=%0d C=%0d A=%03X D=%03X E=%03X S=%04X %04X %04X",
                         u_fpga2.phase, u_fpga2.ch_sel, pt1_u12, pt2_u12, diff_u12,
                         u_fpga2.sx_q24[27:12], u_fpga2.sy_q24[27:12], u_fpga2.sz_q24[27:12]);
                $fflush();
            end
        end
    end

    initial begin
        rst = 0;
        trig_btn = 1'b1;
        stream_en = 1'b0;
        #200;
        rst = 1;
        wait (u_fpga1.state != 2'd0);
        repeat (6000) @(negedge clk2);
        trig_btn = 1'b0;
        repeat (20) @(negedge clk2);
        trig_btn = 1'b1;
        stream_en = 1'b1;
        // Симулируем до 6000 отсчётов (~1200 строк телеметрии)
        wait (sample_cnt >= 6000);
        $finish;
    end

endmodule
