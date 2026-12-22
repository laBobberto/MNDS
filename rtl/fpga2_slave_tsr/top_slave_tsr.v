// ============================================================================
// top_slave_tsr.v (ПЛИС 2: Tang Nano 9K)
// Считывает сигнал Точки 1 через MCP3201 (5 кГц), выполняет TSR методом CD
// для Sprott Case B, догоняет реальное время и переходит в автономный режим,
// выводя сигнал Точки 2 через MCP4921.
// ============================================================================
module top_slave_tsr #(
    parameter integer SYNC_CHANNEL   = 1,       // 0=X, 1=Y, 2=Z
    parameter integer NORM_SHIFT     = 15,      // 15 для Y ([-4, +4)), 16 для X/Z
    parameter integer WIN_SIZE       = 400,     // 400 отсчётов (= 2.0 с при 200 Гц)
    parameter integer TSR_ITERS      = 120,     // итераций Forward+Backward
    parameter integer SAMPLE_DIV     = 135000,  // 27 МГц / 135000 = 200 Гц
    parameter integer DEBOUNCE_CLKS  = 540000,  // 20 мс при 27 МГц
    parameter signed [12:0] ADC_OFFSET = 13'sd0,
    parameter integer HALF_SCLK_CLKS = 54,
    parameter integer CS_SETUP_CLKS  = 32,
    parameter integer CS_HOLD_CLKS   = 32
)(
    input  wire       iCLK,       // 27 МГц (пин 52)
    input  wire       iRST,       // active-low (пин 3, кнопка S1)
    input  wire       iTRIG_BTN,  // active-low (пин 4, кнопка S2 — перезапуск TSR)
    input  wire       iADC_DOUT,  // MCP3201 DOUT (пин 26)
    output wire       oADC_CS,    // MCP3201 CS# (пин 27)
    output wire       oADC_SCLK,  // MCP3201 CLK (пин 25)
    output wire       oDAC_SYNC,  // MCP4921 CS# (пин 38)
    output wire       oDAC_SCLK,  // MCP4921 SCK (пин 37)
    output wire       oDAC_DIN,   // MCP4921 SDI (пин 39)
    input  wire       iUART_RX,   // Встроенный USB-UART Tang Nano 9K (пин 18)
    output wire       oUART_TX,   // Встроенный USB-UART Tang Nano 9K (пин 17)
    input  wire       iSYNC_TICK, // Внешний тактовый импульс 500 Гц от ПЛИС 1 (пин 28)
    output wire [5:0] oLED        // active-low светодиоды Tang Nano 9K
);
    // 0. Внутренний Power-On Reset (POR) + внешняя кнопка iRST (пин 3)
    reg [7:0] por_cnt = 8'd0;
    always @(posedge iCLK) begin
        if (por_cnt != 8'hFF)
            por_cnt <= por_cnt + 1'b1;
    end
    wire rst_n = iRST & (por_cnt == 8'hFF);

    // 1. Синхронизация шагов по внешнему импульсу iSYNC_TICK (пин 28) с резервным таймером
    reg [17:0] div_cnt;
    reg        adc_go;
    reg        tick_s0, tick_s1, tick_prev;
    wire       ext_tick = (tick_s1 == 1'b1 && tick_prev == 1'b0);

    always @(posedge iCLK) begin
        if (!rst_n) begin
            div_cnt   <= 17'd0;
            adc_go    <= 1'b0;
            tick_s0   <= 1'b0;
            tick_s1   <= 1'b0;
            tick_prev <= 1'b0;
        end else begin
            tick_s0   <= iSYNC_TICK;
            tick_s1   <= tick_s0;
            tick_prev <= tick_s1;
            adc_go    <= 1'b0;
            if (ext_tick) begin
                div_cnt <= 17'd0;
                adc_go  <= 1'b1;
            end else if (div_cnt >= SAMPLE_DIV + (SAMPLE_DIV >> 1)) begin
                // Резервный тик (если внешний провод отключён)
                div_cnt <= 17'd0;
                adc_go  <= 1'b1;
            end else begin
                div_cnt <= div_cnt + 1'b1;
            end
        end
    end

    // 2. Антидребезг кнопки S2 + команда по UART RX ('s'/'S'/'r'/'R') -> trig_restart
    reg [19:0] db_cnt;
    reg        btn_sync0, btn_sync1, btn_stable, btn_prev;
    wire       btn_trig = (btn_prev == 1'b1 && btn_stable == 1'b0);

    wire [7:0] uart_rx_data;
    wire       uart_rx_valid;
    uart_rx #(.CLKS_PER_BIT(234)) u_uart_rx (
        .iCLK   (iCLK),
        .iRST   (rst_n),
        .iRX    (iUART_RX),
        .oDATA  (uart_rx_data),
        .oVALID (uart_rx_valid)
    );
    wire uart_trig_s = uart_rx_valid && (
        uart_rx_data == "s" || uart_rx_data == "S" ||
        uart_rx_data == "r" || uart_rx_data == "R"
    );
    wire trig_restart = btn_trig || uart_trig_s;

    reg free_sync_en;
    reg auto_tsr;
    reg [1:0] ch_sel;
    reg signed [31:0] k_hold_q24;
    reg rx_expect_k;
    always @(posedge iCLK) begin
        if (!rst_n) begin
            free_sync_en <= 1'b0;
            auto_tsr     <= 1'b0;
            ch_sel       <= SYNC_CHANNEL[1:0];
            k_hold_q24   <= 32'sd251658240; // 15.0 по умолчанию
            rx_expect_k  <= 1'b0;
        end else if (uart_rx_valid) begin
            if (rx_expect_k) begin
                rx_expect_k  <= 1'b0;
                k_hold_q24   <= {2'b00, uart_rx_data, 22'd0}; // K = byte * 0.25 (0.00..63.75)
                free_sync_en <= (uart_rx_data != 8'd0);
            end else if (uart_rx_data == "v" || uart_rx_data == "V") begin
                rx_expect_k <= 1'b1;
            end else if (uart_rx_data == "k" || uart_rx_data == "K" || uart_rx_data == "1")
                free_sync_en <= 1'b1;
            else if (uart_rx_data == "0" || uart_rx_data == "a" || uart_rx_data == "A")
                free_sync_en <= 1'b0;
            else if (uart_rx_data == "e" || uart_rx_data == "E")
                auto_tsr <= 1'b1;
            else if (uart_rx_data == "d" || uart_rx_data == "D")
                auto_tsr <= 1'b0;
            else if (uart_rx_data == "x" || uart_rx_data == "X")
                ch_sel <= 2'd0;
            else if (uart_rx_data == "y" || uart_rx_data == "Y")
                ch_sel <= 2'd1;
            else if (uart_rx_data == "z" || uart_rx_data == "Z")
                ch_sel <= 2'd2;
        end
    end

    always @(posedge iCLK) begin
        if (!rst_n) begin
            btn_sync0  <= 1'b1;
            btn_sync1  <= 1'b1;
            btn_stable <= 1'b1;
            btn_prev   <= 1'b1;
            db_cnt     <= 20'd0;
        end else begin
            btn_sync0 <= iTRIG_BTN;
            btn_sync1 <= btn_sync0;
            btn_prev  <= btn_stable;
            if (btn_sync1 == btn_stable) begin
                db_cnt <= 20'd0;
            end else begin
                if (db_cnt >= DEBOUNCE_CLKS - 1) begin
                    btn_stable <= btn_sync1;
                    db_cnt     <= 20'd0;
                end else begin
                    db_cnt <= db_cnt + 1'b1;
                end
            end
        end
    end

    // 3. Контроллер АЦП MCP3201
    wire [11:0] adc_data;
    wire        adc_done;

    adc_ctrl #(
        .HALF_SCLK_CLKS (HALF_SCLK_CLKS),
        .CS_SETUP_CLKS  (CS_SETUP_CLKS),
        .CS_HOLD_CLKS   (CS_HOLD_CLKS)
    ) u_adc (
        .iCLK  (iCLK),
        .iRST  (rst_n),
        .iGO   (adc_go),
        .iDOUT (iADC_DOUT),
        .oDATA (adc_data),
        .oDONE (adc_done),
        .oBUSY (),
        .oCS   (oADC_CS),
        .oSCLK (oADC_SCLK)
    );

    // 4. Контроллер TSR
    wire [11:0] dac_data;
    wire        dac_go;
    wire [2:0]  phase;
    wire signed [31:0] sx_q24, sy_q24, sz_q24;

    tsr_controller #(
        .SYNC_CHANNEL (SYNC_CHANNEL),
        .NORM_SHIFT   (NORM_SHIFT),
        .WIN_SIZE     (WIN_SIZE),
        .TSR_ITERS    (TSR_ITERS),
        .ADC_OFFSET   (ADC_OFFSET)
    ) u_tsr (
        .iCLK          (iCLK),
        .iRST          (rst_n),
        .iTRIG_RESTART (trig_restart),
        .iFREE_SYNC_EN (free_sync_en),
        .iAUTO_TSR     (auto_tsr),
        .iSYNC_CH      (ch_sel),
        .iK_HOLD_Q24   (k_hold_q24),
        .iADC_VALID    (adc_done),
        .iADC_DATA     (adc_data),
        .oDAC_DATA     (dac_data),
        .oDAC_GO       (dac_go),
        .oPHASE        (phase),
        .oSX           (sx_q24),
        .oSY           (sy_q24),
        .oSZ           (sz_q24)
    );

    // 5. Контроллер ЦАП 2 MCP4921
    dac_ctrl #(
        .FRAME_HEADER   (4'b0011),  // MCP4921
        .HALF_SCLK_CLKS (HALF_SCLK_CLKS),
        .CS_SETUP_CLKS  (CS_SETUP_CLKS),
        .CS_HOLD_CLKS   (CS_HOLD_CLKS)
    ) u_dac (
        .iCLK  (iCLK),
        .iRST  (rst_n),
        .iGO   (dac_go),
        .iDATA (dac_data),
        .oSYNC (oDAC_SYNC),
        .oSCLK (oDAC_SCLK),
        .oDIN  (oDAC_DIN),
        .oBUSY (),
        .oDONE ()
    );

    // 6. Диагностическая индикация на LED[5:0] (active-low: 0 = горит)
    // LED[0]: adc_data == 0 (обрыв/земля на DOUT или нет VCC/REF на АЦП)
    // LED[1]: adc_data == 4095 (DOUT висит в воздухе или IN+ = 3.3V)
    // LED[2]: сигнал АЦП живой и меняется (размах > 4 LSB)
    // LED[3]: adc_data > 2048 (сигнал в верхней половине шкалы)
    // LED[4]: phase == 3 (TSR завершён, режим FREE_RUN)
    // LED[5]: синхронизация достигнута (|adc_data - dac_data| < 64 LSB)
    reg [11:0] prev_adc;
    reg [19:0] chg_hold;
    always @(posedge iCLK) begin
        if (!iRST) begin
            prev_adc <= 12'd0;
            chg_hold <= 20'd0;
        end else begin
            if (adc_done) begin
                prev_adc <= adc_data;
                if ((adc_data > prev_adc + 12'd4) || (prev_adc > adc_data + 12'd4))
                    chg_hold <= 20'd1000000; // держим LED ~37 мс
                else if (chg_hold > 0)
                    chg_hold <= chg_hold - 1'b1;
            end else if (chg_hold > 0) begin
                chg_hold <= chg_hold - 1'b1;
            end
        end
    end

    wire       adc_is_zero = (adc_data == 12'd0);
    wire       adc_is_max  = (adc_data == 12'd4095);
    wire       adc_alive   = (chg_hold > 0);
    wire       adc_pos     = (adc_data > 12'd2048);
    wire       in_freerun  = (phase == 3'd3);
    wire [12:0] abs_diff   = (adc_data >= dac_data) ? ({1'b0, adc_data} - {1'b0, dac_data})
                                                    : ({1'b0, dac_data} - {1'b0, adc_data});
    wire       is_synced   = (abs_diff < 13'd64);

    assign oLED = ~{is_synced, in_freerun, adc_pos, adc_alive, adc_is_max, adc_is_zero};

    // 7. Читаемая ASCII-телеметрия по UART (115200 бод, раз в 10 мс + при смене фазы):
    // Формат: "P=X C=X A=XXX D=XXX E=XXX S=XXXX YYYY ZZZZ\r\n"
    reg [21:0] uart_timer;
    reg [5:0]  uart_byte_idx;
    reg [11:0] lat_adc, lat_dac, lat_err, adc_latched;
    reg [15:0] lat_sx, lat_sy, lat_sz;
    reg [2:0]  lat_phase, prev_phase_uart;
    reg [1:0]  lat_ch;
    reg        uart_send;
    reg [7:0]  uart_tx_data;
    wire       uart_busy;
    reg        uart_active;

    uart_tx #(.CLKS_PER_BIT(234)) u_uart ( // 27_000_000 / 115200 = 234
        .iCLK  (iCLK),
        .iRST  (rst_n),
        .iSEND (uart_send),
        .iDATA (uart_tx_data),
        .oTX   (oUART_TX),
        .oBUSY (uart_busy)
    );

    function [7:0] hex_char;
        input [3:0] nib;
        begin
            hex_char = (nib < 4'd10) ? (8'h30 + nib) : (8'h41 + nib - 4'd10);
        end
    endfunction

    always @(posedge iCLK) begin
        if (!rst_n) begin
            uart_timer      <= 22'd0;
            uart_byte_idx   <= 6'd0;
            uart_send       <= 1'b0;
            uart_active     <= 1'b0;
            uart_tx_data    <= 8'd0;
            lat_adc         <= 12'd0;
            lat_dac         <= 12'd0;
            lat_err         <= 12'd0;
            lat_sx          <= 16'd0;
            lat_sy          <= 16'd0;
            lat_sz          <= 16'd0;
            adc_latched     <= 12'd0;
            lat_phase       <= 3'd0;
            lat_ch          <= 2'd1;
            prev_phase_uart <= 3'd0;
        end else begin
            uart_send <= 1'b0;
            if (adc_done) begin
                adc_latched <= adc_data;
            end
            if ((uart_timer >= 22'd270000 - 1) || ((phase != prev_phase_uart) && !uart_active)) begin // 10 мс или смена фазы
                uart_timer <= 22'd0;
                if (!uart_active) begin
                    lat_adc         <= adc_latched;
                    lat_dac         <= dac_data;
                    lat_err         <= (adc_latched >= dac_data) ? (adc_latched - dac_data) : (dac_data - adc_latched);
                    lat_sx          <= sx_q24[27:12];
                    lat_sy          <= sy_q24[27:12];
                    lat_sz          <= sz_q24[27:12];
                    lat_phase       <= phase;
                    lat_ch          <= ch_sel;
                    prev_phase_uart <= phase;
                    uart_byte_idx   <= 6'd0;
                    uart_active     <= 1'b1;
                end
            end else begin
                uart_timer <= uart_timer + 1'b1;
            end

            if (uart_active && !uart_busy && !uart_send) begin
                uart_send <= 1'b1;
                case (uart_byte_idx)
                    6'd0:  uart_tx_data <= "P";
                    6'd1:  uart_tx_data <= "=";
                    6'd2:  uart_tx_data <= 8'h30 + {5'd0, lat_phase};
                    6'd3:  uart_tx_data <= " ";
                    6'd4:  uart_tx_data <= "C";
                    6'd5:  uart_tx_data <= "=";
                    6'd6:  uart_tx_data <= 8'h30 + {6'd0, lat_ch};
                    6'd7:  uart_tx_data <= " ";
                    6'd8:  uart_tx_data <= "A";
                    6'd9:  uart_tx_data <= "=";
                    6'd10: uart_tx_data <= hex_char(lat_adc[11:8]);
                    6'd11: uart_tx_data <= hex_char(lat_adc[7:4]);
                    6'd12: uart_tx_data <= hex_char(lat_adc[3:0]);
                    6'd13: uart_tx_data <= " ";
                    6'd14: uart_tx_data <= "D";
                    6'd15: uart_tx_data <= "=";
                    6'd16: uart_tx_data <= hex_char(lat_dac[11:8]);
                    6'd17: uart_tx_data <= hex_char(lat_dac[7:4]);
                    6'd18: uart_tx_data <= hex_char(lat_dac[3:0]);
                    6'd19: uart_tx_data <= " ";
                    6'd20: uart_tx_data <= "E";
                    6'd21: uart_tx_data <= "=";
                    6'd22: uart_tx_data <= hex_char(lat_err[11:8]);
                    6'd23: uart_tx_data <= hex_char(lat_err[7:4]);
                    6'd24: uart_tx_data <= hex_char(lat_err[3:0]);
                    6'd25: uart_tx_data <= " ";
                    6'd26: uart_tx_data <= "S";
                    6'd27: uart_tx_data <= "=";
                    6'd28: uart_tx_data <= hex_char(lat_sx[15:12]);
                    6'd29: uart_tx_data <= hex_char(lat_sx[11:8]);
                    6'd30: uart_tx_data <= hex_char(lat_sx[7:4]);
                    6'd31: uart_tx_data <= hex_char(lat_sx[3:0]);
                    6'd32: uart_tx_data <= " ";
                    6'd33: uart_tx_data <= hex_char(lat_sy[15:12]);
                    6'd34: uart_tx_data <= hex_char(lat_sy[11:8]);
                    6'd35: uart_tx_data <= hex_char(lat_sy[7:4]);
                    6'd36: uart_tx_data <= hex_char(lat_sy[3:0]);
                    6'd37: uart_tx_data <= " ";
                    6'd38: uart_tx_data <= hex_char(lat_sz[15:12]);
                    6'd39: uart_tx_data <= hex_char(lat_sz[11:8]);
                    6'd40: uart_tx_data <= hex_char(lat_sz[7:4]);
                    6'd41: uart_tx_data <= hex_char(lat_sz[3:0]);
                    6'd42: uart_tx_data <= 8'h0D;
                    6'd43: uart_tx_data <= 8'h0A;
                    default: uart_tx_data <= 8'h0A;
                endcase
                if (uart_byte_idx == 6'd43) begin
                    uart_active <= 1'b0;
                end else begin
                    uart_byte_idx <= uart_byte_idx + 1'b1;
                end
            end
        end
    end

endmodule
