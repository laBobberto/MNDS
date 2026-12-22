// ============================================================================
// tsr_controller.v
// Конечный автомат быстрой временно-обратимой синхронизации (TSR) для Slave:
//   ST_RECORD   -> запись окна WIN_SIZE отсчётов АЦП, Slave работает автономно
//   ST_TSR_FWD  -> прямой проход CD (0 .. WIN_SIZE-2) с связью K на 27 МГц
//   ST_TSR_BWD  -> обратный проход CD (WIN_SIZE-1 .. 1) с связью -K на 27 МГц
//   ST_CATCHUP  -> догонка missed_cnt пропущенных отсчётов реального времени
//   ST_FREE_RUN -> автономная работа Slave (K = 0) на частоте 5 кГц
// ============================================================================
module tsr_controller #(
    parameter integer SYNC_CHANNEL = 1,       // 0=X, 1=Y, 2=Z
    parameter integer NORM_SHIFT   = 15,      // 15 для Y, 16 для X/Z
    parameter integer WIN_SIZE     = 400,     // 400 отсчётов = 2.0 с при h=0.005
    parameter integer TSR_ITERS    = 120,     // число циклов Forward+Backward
    parameter signed [12:0] ADC_OFFSET = 13'sd0
)(
    input  wire        iCLK,
    input  wire        iRST,         // active-low
    input  wire        iTRIG_RESTART,// 1-тактовый импульс перезапуска (кнопка S2)
    input  wire        iFREE_SYNC_EN,// 0 = автономный бег (K=0), 1 = непрерывная связь (K=15)
    input  wire        iAUTO_TSR,    // 1 = событийный авто-TSR при |A-D| > 80 (50 мс)
    input  wire [1:0]  iSYNC_CH,     // 0=X, 1=Y, 2=Z
    input  wire signed [31:0] iK_HOLD_Q24, // коэффициент связи K в режиме удержания (Q8.24)
    input  wire        iADC_VALID,   // 1-тактовый импульс готовности отсчёта АЦП
    input  wire [11:0] iADC_DATA,    // 12-битный код от MCP3201
    output reg  [11:0] oDAC_DATA,    // 12-битный код на MCP4921 (Точка 2)
    output reg         oDAC_GO,      // импульс запуска ЦАП 2
    output wire [2:0]  oPHASE,       // текущая фаза для светодиодов
    output wire signed [31:0] oSX,   // текущее состояние X (Q8.24)
    output wire signed [31:0] oSY,   // текущее состояние Y (Q8.24)
    output wire signed [31:0] oSZ    // текущее состояние Z (Q8.24)
);
    // Рассинхронизированные начальные условия Slave (-1.5, 1.5, 0.5) в Q8.24
    localparam signed [31:0] SX0_Q24 = -32'sd25165824; // -1.5
    localparam signed [31:0] SY0_Q24 =  32'sd25165824; // +1.5
    localparam signed [31:0] SZ0_Q24 =  32'sd8388608;  // +0.5

    localparam [3:0]
        ST_RECORD      = 4'd0,
        ST_REC_WAIT_CD = 4'd1,
        ST_TSR_FWD_RD  = 4'd2,
        ST_TSR_FWD_GO  = 4'd3,
        ST_TSR_FWD_CD  = 4'd4,
        ST_TSR_BWD_RD  = 4'd5,
        ST_TSR_BWD_GO  = 4'd6,
        ST_TSR_BWD_CD  = 4'd7,
        ST_CATCHUP_GO  = 4'd8,
        ST_CATCHUP_CD  = 4'd9,
        ST_FREE_RUN    = 4'd10,
        ST_FREE_CD     = 4'd11;

    reg [3:0] state;

    // Фаза для LED: 0=RECORD, 1=TSR, 2=CATCHUP, 3=FREE_RUN
    assign oPHASE = (state == ST_RECORD || state == ST_REC_WAIT_CD) ? 3'd0 :
                    (state == ST_TSR_FWD_RD || state == ST_TSR_FWD_GO || state == ST_TSR_FWD_CD ||
                     state == ST_TSR_BWD_RD || state == ST_TSR_BWD_GO || state == ST_TSR_BWD_CD) ? 3'd1 :
                    (state == ST_CATCHUP_GO || state == ST_CATCHUP_CD) ? 3'd2 : 3'd3;

    // Память окна (BSRAM 1024 x 12)
    reg        ram_we;
    reg  [9:0] ram_addr;
    reg  [11:0] ram_wdata;
    wire [11:0] ram_rdata;

    simple_ram #(
        .DATA_WIDTH(12),
        .ADDR_WIDTH(10)
    ) u_win_ram (
        .iCLK   (iCLK),
        .iWE    (ram_we),
        .iADDR  (ram_addr),
        .iWDATA (ram_wdata),
        .oRDATA (ram_rdata)
    );

    // Денормализация значения из памяти окна (или живого АЦП в FREE_RUN) в Q8.24
    // + компенсация ~1.56% разницы опорных напряжений (3.34В ЦАП1 vs 3.39В АЦП): q + (q >>> 6)
    reg  [11:0] live_adc_u12;
    reg  signed [31:0] offset_q24; // адаптивный интегратор смещения (PI)
    wire [11:0] denorm_in = (state == ST_FREE_RUN || state == ST_FREE_CD) ? live_adc_u12 : ram_rdata;
    wire signed [31:0] adc_signed = $signed({20'd0, denorm_in}) - 32'sd2048 - $signed({{19{ADC_OFFSET[12]}}, ADC_OFFSET});
    wire signed [31:0] um_q24_raw = (iSYNC_CH == 2'd1) ? (adc_signed <<< 15) : (adc_signed <<< 16);
    wire signed [31:0] um_q24 = um_q24_raw + offset_q24;

    // Ядро CD Slave
    reg signed [31:0] sx, sy, sz;
    assign oSX = sx;
    assign oSY = sy;
    assign oSZ = sz;
    reg               cd_start, cd_dir, cd_sync_en;
    wire signed [31:0] cd_nx, cd_ny, cd_nz;
    wire               cd_done;

    cd_sprott_b_step #(
        .SYNC_CHANNEL(SYNC_CHANNEL)
    ) u_cd_slave (
        .iCLK     (iCLK),
        .iRST     (iRST),
        .iSTART   (cd_start),
        .iDIR     (cd_dir),
        .iSYNC_EN (cd_sync_en),
        .iHOLD_K     (state == ST_FREE_RUN || state == ST_FREE_CD),
        .iSYNC_CH    (iSYNC_CH),
        .iK_HOLD_Q24 (iK_HOLD_Q24),
        .iX       (sx),
        .iY       (sy),
        .iZ       (sz),
        .iUM      (um_q24),
        .oX       (cd_nx),
        .oY       (cd_ny),
        .oZ       (cd_nz),
        .oDONE    (cd_done),
        .oBUSY    ()
    );

    // Индексы и счётчики
    reg [9:0]  wr_idx;
    reg [9:0]  tsr_idx;
    reg [15:0] iter_cnt;
    reg [15:0] missed_cnt;
    reg [15:0] cu_cnt;
    reg [11:0] last_sample;
    reg [2:0]  retry_cnt;
    reg [5:0]  err_streak;

    wire [11:0] final_u12 = norm_next((iSYNC_CH == 2'd0) ? cd_nx :
                                      (iSYNC_CH == 2'd1) ? cd_ny : cd_nz, iSYNC_CH);
    wire [11:0] final_err = (final_u12 >= last_sample) ? (final_u12 - last_sample)
                                                       : (last_sample - final_u12);

    wire in_tsr_or_cu = (state == ST_TSR_FWD_RD || state == ST_TSR_FWD_GO || state == ST_TSR_FWD_CD ||
                         state == ST_TSR_BWD_RD || state == ST_TSR_BWD_GO || state == ST_TSR_BWD_CD ||
                         state == ST_CATCHUP_GO || state == ST_CATCHUP_CD);

    always @(posedge iCLK) begin
        if (!iRST) begin
            state      <= ST_RECORD;
            sx         <= SX0_Q24;
            sy         <= SY0_Q24;
            sz         <= SZ0_Q24;
            cd_start   <= 1'b0;
            cd_dir     <= 1'b0;
            cd_sync_en <= 1'b0;
            ram_we     <= 1'b0;
            ram_addr   <= 10'd0;
            ram_wdata  <= 12'd0;
            wr_idx     <= 10'd0;
            tsr_idx    <= 10'd0;
            iter_cnt   <= 16'd0;
            missed_cnt <= 16'd0;
            cu_cnt      <= 16'd0;
            last_sample <= 12'd2048;
            retry_cnt   <= 3'd0;
            err_streak  <= 6'd0;
            offset_q24  <= 32'sd0;
            oDAC_GO     <= 1'b0;
            oDAC_DATA  <= 12'd2048;
        end else if (iTRIG_RESTART) begin
            // Сброс Slave в рассинхронизированное состояние и перезапуск окна TSR
            state      <= ST_RECORD;
            sx         <= SX0_Q24;
            sy         <= SY0_Q24;
            sz         <= SZ0_Q24;
            cd_start   <= 1'b0;
            ram_we     <= 1'b0;
            wr_idx     <= 10'd0;
            tsr_idx    <= 10'd0;
            iter_cnt   <= 16'd0;
            missed_cnt <= 16'd0;
            cu_cnt      <= 16'd0;
            last_sample <= 12'd2048;
            retry_cnt   <= 3'd0;
            err_streak  <= 6'd0;
            offset_q24  <= 32'sd0;
            oDAC_GO     <= 1'b0;
        end else begin
            cd_start <= 1'b0;
            ram_we   <= 1'b0;
            oDAC_GO  <= 1'b0;

            // Независимый учёт отсчётов АЦП, приходящих во время вычислений TSR / Catch-Up
            if (in_tsr_or_cu && iADC_VALID) begin
                missed_cnt <= missed_cnt + 1'b1;
            end

            case (state)
                // 1. Запись окна Y_m[0 .. WIN_SIZE-1], Slave свободно генерирует Точку 2
                ST_RECORD: begin
                    if (iADC_VALID) begin
                        ram_we     <= 1'b1;
                        ram_addr   <= wr_idx;
                        ram_wdata  <= iADC_DATA;
                        if (wr_idx == WIN_SIZE - 1)
                            last_sample <= iADC_DATA;
                        cd_dir     <= 1'b0;
                        cd_sync_en <= 1'b0;
                        cd_start   <= 1'b1;
                        state      <= ST_REC_WAIT_CD;
                    end
                end

                ST_REC_WAIT_CD: begin
                    if (cd_done) begin
                        sx <= cd_nx;
                        sy <= cd_ny;
                        sz <= cd_nz;
                        oDAC_DATA <= norm_next((iSYNC_CH == 2'd0) ? cd_nx :
                                               (iSYNC_CH == 2'd1) ? cd_ny : cd_nz, iSYNC_CH);
                        oDAC_GO   <= 1'b1;

                        if (wr_idx == WIN_SIZE - 1) begin
                            wr_idx     <= 10'd0;
                            tsr_idx    <= 10'd0;
                            iter_cnt   <= 16'd0;
                            missed_cnt <= 16'd0;
                            ram_addr   <= 10'd0;
                            state      <= ST_TSR_FWD_RD;
                        end else begin
                            wr_idx <= wr_idx + 1'b1;
                            state  <= ST_RECORD;
                        end
                    end
                end

                // 2. Прямой проход TSR (tsr_idx = 0 .. WIN_SIZE-2)
                ST_TSR_FWD_RD: begin
                    // BSRAM защёлкивает oRDATA <= mem[ram_addr] на этом фронте
                    state <= ST_TSR_FWD_GO;
                end

                ST_TSR_FWD_GO: begin
                    cd_dir     <= 1'b0;
                    cd_sync_en <= 1'b1;
                    cd_start   <= 1'b1;
                    state      <= ST_TSR_FWD_CD;
                end

                ST_TSR_FWD_CD: begin
                    if (cd_done) begin
                        sx <= cd_nx;
                        sy <= cd_ny;
                        sz <= cd_nz;
                        if (tsr_idx == WIN_SIZE - 2) begin
                            if (iter_cnt >= TSR_ITERS) begin
                                // Финальный Forward завершён — проверяем сходимость по последнему отсчёту окна
                                if ((final_err <= 12'd4) || (retry_cnt >= 3'd5)) begin
                                    cu_cnt <= 16'd0;
                                    state  <= ST_CATCHUP_GO;
                                end else begin
                                    // Окно попало на неблагоприятный участок аттрактора — повторяем запись нового окна
                                    retry_cnt <= retry_cnt + 1'b1;
                                    wr_idx    <= 10'd0;
                                    state     <= ST_RECORD;
                                end
                            end else begin
                                tsr_idx  <= WIN_SIZE - 1;
                                ram_addr <= WIN_SIZE - 1;
                                state    <= ST_TSR_BWD_RD;
                            end
                        end else begin
                            tsr_idx  <= tsr_idx + 1'b1;
                            ram_addr <= tsr_idx + 1'b1;
                            state    <= ST_TSR_FWD_RD;
                        end
                    end
                end

                // 3. Обратный проход TSR (tsr_idx = WIN_SIZE-1 .. 1)
                ST_TSR_BWD_RD: begin
                    // BSRAM защёлкивает oRDATA <= mem[ram_addr] на этом фронте
                    state <= ST_TSR_BWD_GO;
                end

                ST_TSR_BWD_GO: begin
                    cd_dir     <= 1'b1;
                    cd_sync_en <= 1'b1;
                    cd_start   <= 1'b1;
                    state      <= ST_TSR_BWD_CD;
                end

                ST_TSR_BWD_CD: begin
                    if (cd_done) begin
                        sx <= cd_nx;
                        sy <= cd_ny;
                        sz <= cd_nz;
                        if (tsr_idx == 10'd1) begin
                            iter_cnt <= iter_cnt + 1'b1;
                            tsr_idx  <= 10'd0;
                            ram_addr <= 10'd0;
                            state    <= ST_TSR_FWD_RD;
                        end else begin
                            tsr_idx  <= tsr_idx - 1'b1;
                            ram_addr <= tsr_idx - 1'b1;
                            state    <= ST_TSR_BWD_RD;
                        end
                    end
                end

                // 4. Догонка реального времени (missed_cnt шагов на 27 МГц)
                ST_CATCHUP_GO: begin
                    if (cu_cnt < missed_cnt) begin
                        cd_dir     <= 1'b0;
                        cd_sync_en <= 1'b0;
                        cd_start   <= 1'b1;
                        state      <= ST_CATCHUP_CD;
                    end else if (!iADC_VALID) begin
                        // Все пропущенные тики догнаны! Выводим текущее состояние и переходим в FREE_RUN
                        oDAC_DATA <= norm_next((iSYNC_CH == 2'd0) ? sx :
                                               (iSYNC_CH == 2'd1) ? sy : sz, iSYNC_CH);
                        oDAC_GO   <= 1'b1;
                        state     <= ST_FREE_RUN;
                    end
                end

                ST_CATCHUP_CD: begin
                    if (cd_done) begin
                        sx     <= cd_nx;
                        sy     <= cd_ny;
                        sz     <= cd_nz;
                        cu_cnt <= cu_cnt + 1'b1;
                        state  <= ST_CATCHUP_GO;
                    end
                end

                // 5. Режим после TSR: автономный (K = 0) или непрерывная связь (K = 2.5)
                ST_FREE_RUN: begin
                    if (iADC_VALID) begin
                        live_adc_u12 <= iADC_DATA;
                        cd_dir       <= 1'b0;
                        cd_sync_en   <= iFREE_SYNC_EN;
                        cd_start     <= 1'b1;
                        state        <= ST_FREE_CD;
                    end
                end

                ST_FREE_CD: begin
                    if (cd_done) begin
                        sx <= cd_nx;
                        sy <= cd_ny;
                        sz <= cd_nz;
                        oDAC_DATA <= final_u12;
                        oDAC_GO   <= 1'b1;
                        if (iFREE_SYNC_EN) begin
                            // Медленный PI-интегратор смещения активен только при замкнутой связи
                            offset_q24 <= offset_q24 + ((um_q24_raw - cd_ny) >>> 8);
                        end
                        if (iAUTO_TSR && !iFREE_SYNC_EN) begin
                            if (((final_u12 >= live_adc_u12) ? (final_u12 - live_adc_u12) : (live_adc_u12 - final_u12)) > 12'd80) begin
                                if (err_streak >= 6'd25) begin
                                    err_streak <= 6'd0;
                                    wr_idx     <= 10'd0;
                                    retry_cnt  <= 3'd0;
                                    state      <= ST_RECORD;
                                end else begin
                                    err_streak <= err_streak + 1'b1;
                                    state      <= ST_FREE_RUN;
                                end
                            end else begin
                                err_streak <= 6'd0;
                                state      <= ST_FREE_RUN;
                            end
                        end else begin
                            err_streak <= 6'd0;
                            state      <= ST_FREE_RUN;
                        end
                    end
                end

                default: state <= ST_RECORD;
            endcase
        end
    end

    function [11:0] norm_next;
        input signed [31:0] val;
        input        [1:0]  ch;
        reg signed [31:0] sh;
        begin
            sh = (ch == 2'd1) ? (val >>> 15) : (val >>> 16);
            if (sh < -32'sd2048)
                norm_next = 12'd0;
            else if (sh > 32'sd2047)
                norm_next = 12'd4095;
            else
                norm_next = sh[11:0] + 12'd2048;
        end
    endfunction

endmodule
