// ============================================================================
// top_master.v (ПЛИС 1: Tang Nano 9K)
// Генерирует хаотический сигнал Sprott Case B методом CD (h = 0.005)
// в формате Q8.24 с частотой f_s = 5 кГц (1 шаг CD = 1 отсчёт ЦАП1 DAC121S101).
// ============================================================================
module top_master #(
    parameter integer SYNC_CHANNEL   = 1,       // 0=X, 1=Y, 2=Z
    parameter integer NORM_SHIFT     = 15,      // 15 для Y ([-4, +4)), 16 для X/Z ([-8, +8))
    parameter integer SAMPLE_DIV     = 135000,  // 27 МГц / 135000 = 200 Гц (400 отсчётов = 2.0 с)
    parameter integer WARMUP_STEPS   = 1000,    // прогрев на аттрактор после сброса
    parameter integer HALF_SCLK_CLKS = 54,
    parameter integer CS_SETUP_CLKS  = 32,
    parameter integer CS_HOLD_CLKS   = 32
)(
    input  wire iCLK,   // 27 МГц (пин 52)
    input  wire iRST,   // active-low (пин 3, кнопка S1)
    output wire oDIN,   // DAC121S101 DIN
    output wire oSCLK,  // DAC121S101 SCLK
    output wire oSYNC,      // DAC121S101 SYNC#
    input  wire iUART_RX,   // Встроенный USB-UART Tang Nano 9K (пин 18)
    output wire oUART_TX,   // Встроенный USB-UART Tang Nano 9K (пин 17)
    output reg  oSYNC_TICK  // Импульс синхронизации шага 200 Гц (пин 28 -> ПЛИС 2)
);
    // Начальные условия (0.1, 0.1, 0.1) в Q8.24: 0.1 * 16777216 = 1677722
    localparam signed [31:0] X0_Q24 = 32'sd1677722;
    localparam signed [31:0] Y0_Q24 = 32'sd1677722;
    localparam signed [31:0] Z0_Q24 = 32'sd1677722;

    localparam [1:0]
        ST_WARMUP      = 2'd0,
        ST_WAIT_TICK   = 2'd1,
        ST_STEP_CD     = 2'd2;

    reg [1:0]  state;
    reg [15:0] warmup_cnt;
    reg [17:0] div_cnt;

    reg signed [31:0] mx, my, mz;
    reg               cd_start;
    wire signed [31:0] cd_nx, cd_ny, cd_nz;
    wire               cd_done;

    // Внутренний Power-On Reset (POR) + внешняя кнопка iRST
    reg [7:0] por_cnt = 8'd0;
    always @(posedge iCLK) begin
        if (por_cnt != 8'hFF)
            por_cnt <= por_cnt + 1'b1;
    end
    wire rst_n = iRST & (por_cnt == 8'hFF);

    // Выбор канала по UART ('x'/'y'/'z', по умолчанию Y=1)
    reg [1:0] ch_sel;
    wire [7:0] rx_data;
    wire       rx_valid;
    uart_rx #(.CLKS_PER_BIT(234)) u_uart_rx_m (
        .iCLK(iCLK), .iRST(rst_n), .iRX(iUART_RX), .oDATA(rx_data), .oVALID(rx_valid)
    );
    always @(posedge iCLK) begin
        if (!rst_n) begin
            ch_sel <= SYNC_CHANNEL[1:0];
        end else if (rx_valid) begin
            if (rx_data == "x" || rx_data == "X") ch_sel <= 2'd0;
            else if (rx_data == "y" || rx_data == "Y") ch_sel <= 2'd1;
            else if (rx_data == "z" || rx_data == "Z") ch_sel <= 2'd2;
        end
    end

    cd_sprott_b_step #(
        .SYNC_CHANNEL(SYNC_CHANNEL)
    ) u_cd_master (
        .iCLK     (iCLK),
        .iRST     (rst_n),
        .iSTART   (cd_start),
        .iDIR     (1'b0),
        .iSYNC_EN (1'b0),
        .iHOLD_K     (1'b0),
        .iSYNC_CH    (ch_sel),
        .iK_HOLD_Q24 (32'sd251658240),
        .iX       (mx),
        .iY       (my),
        .iZ       (mz),
        .iUM      (32'sd0),
        .oX       (cd_nx),
        .oY       (cd_ny),
        .oZ       (cd_nz),
        .oDONE    (cd_done),
        .oBUSY    ()
    );

    wire signed [31:0] out_coord = (SYNC_CHANNEL == 0) ? mx :
                                   (SYNC_CHANNEL == 1) ? my : mz;

    wire [11:0] dac_u12;
    norm_q8_24 #(
        .NORM_SHIFT(NORM_SHIFT)
    ) u_norm (
        .iDATA_Q24 (out_coord),
        .oU12      (dac_u12)
    );

    reg        dac_go;
    reg [11:0] dac_data;
    wire       dac_busy;
    wire       dac_done;

    dac_ctrl #(
        .FRAME_HEADER   (4'b0000),  // DAC121S101
        .HALF_SCLK_CLKS (HALF_SCLK_CLKS),
        .CS_SETUP_CLKS  (CS_SETUP_CLKS),
        .CS_HOLD_CLKS   (CS_HOLD_CLKS)
    ) u_dac (
        .iCLK  (iCLK),
        .iRST  (rst_n),
        .iGO   (dac_go),
        .iDATA (dac_data),
        .oSYNC (oSYNC),
        .oSCLK (oSCLK),
        .oDIN  (oDIN),
        .oBUSY (dac_busy),
        .oDONE (dac_done)
    );

    // Генератор импульса oSYNC_TICK (~3.7 мкс) сразу после обновления ЦАП 1
    reg [6:0] tick_pw;
    always @(posedge iCLK) begin
        if (!rst_n) begin
            tick_pw    <= 7'd0;
            oSYNC_TICK <= 1'b0;
        end else if (dac_done) begin
            tick_pw    <= 7'd100;
            oSYNC_TICK <= 1'b1;
        end else if (tick_pw > 7'd0) begin
            tick_pw    <= tick_pw - 1'b1;
            oSYNC_TICK <= (tick_pw > 7'd1);
        end else begin
            oSYNC_TICK <= 1'b0;
        end
    end

    always @(posedge iCLK) begin
        if (!rst_n) begin
            state      <= ST_WARMUP;
            warmup_cnt <= 16'd0;
            div_cnt    <= 16'd0;
            mx         <= X0_Q24;
            my         <= Y0_Q24;
            mz         <= Z0_Q24;
            cd_start   <= 1'b0;
            dac_go     <= 1'b0;
            dac_data   <= 12'd2048;
        end else begin
            cd_start <= 1'b0;
            dac_go   <= 1'b0;

            case (state)
                ST_WARMUP: begin
                    if (WARMUP_STEPS == 0) begin
                        state <= ST_WAIT_TICK;
                    end else if (warmup_cnt == 0 && !cd_done) begin
                        cd_start   <= 1'b1;
                        warmup_cnt <= 16'd1;
                    end else if (cd_done) begin
                        mx <= cd_nx;
                        my <= cd_ny;
                        mz <= cd_nz;
                        if (warmup_cnt >= WARMUP_STEPS) begin
                            div_cnt  <= 16'd0;
                            dac_data <= (ch_sel == 2'd0) ? norm_next(cd_nx, 2'd0) :
                                        (ch_sel == 2'd1) ? norm_next(cd_ny, 2'd1) : norm_next(cd_nz, 2'd2);
                            dac_go   <= 1'b1;
                            state    <= ST_WAIT_TICK;
                        end else begin
                            warmup_cnt <= warmup_cnt + 1'b1;
                            cd_start   <= 1'b1;
                        end
                    end
                end

                ST_WAIT_TICK: begin
                    if (div_cnt >= SAMPLE_DIV - 1) begin
                        div_cnt  <= 16'd0;
                        cd_start <= 1'b1;
                        state    <= ST_STEP_CD;
                    end else begin
                        div_cnt <= div_cnt + 1'b1;
                    end
                end

                ST_STEP_CD: begin
                    // Считаем div_cnt и во время 10 тактов CD, чтобы период был ровно SAMPLE_DIV
                    div_cnt <= div_cnt + 1'b1;
                    if (cd_done) begin
                        mx       <= cd_nx;
                        my       <= cd_ny;
                        mz       <= cd_nz;
                        dac_data <= (ch_sel == 2'd0) ? norm_next(cd_nx, 2'd0) :
                                    (ch_sel == 2'd1) ? norm_next(cd_ny, 2'd1) : norm_next(cd_nz, 2'd2);
                        dac_go   <= 1'b1;
                        state    <= ST_WAIT_TICK;
                    end
                end

                default: state <= ST_WARMUP;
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

    // ASCII-телеметрия Master в UART (115200 бод, раз в 10 мс): "M=XXXX YYYY ZZZZ\r\n"
    reg [21:0] uart_timer;
    reg [4:0]  uart_idx;
    reg [15:0] lat_mx, lat_my, lat_mz;
    reg        uart_send, uart_active;
    reg [7:0]  uart_byte;
    wire       uart_busy;

    uart_tx #(.CLKS_PER_BIT(234)) u_uart_m (
        .iCLK(iCLK), .iRST(rst_n), .iSEND(uart_send), .iDATA(uart_byte),
        .oTX(oUART_TX), .oBUSY(uart_busy)
    );

    function [7:0] hex_char;
        input [3:0] nib;
        begin
            hex_char = (nib < 4'd10) ? (8'h30 + nib) : (8'h41 + nib - 4'd10);
        end
    endfunction

    always @(posedge iCLK) begin
        if (!rst_n) begin
            uart_timer  <= 22'd0;
            uart_idx    <= 5'd0;
            lat_mx      <= 16'd0;
            lat_my      <= 16'd0;
            lat_mz      <= 16'd0;
            uart_send   <= 1'b0;
            uart_active <= 1'b0;
            uart_byte   <= 8'd0;
        end else begin
            uart_send <= 1'b0;
            if (uart_timer >= 22'd270000 - 1) begin
                uart_timer <= 22'd0;
                if (!uart_active) begin
                    lat_mx      <= mx[27:12];
                    lat_my      <= my[27:12];
                    lat_mz      <= mz[27:12];
                    uart_idx    <= 5'd0;
                    uart_active <= 1'b1;
                end
            end else begin
                uart_timer <= uart_timer + 1'b1;
            end

            if (uart_active && !uart_busy && !uart_send) begin
                uart_send <= 1'b1;
                case (uart_idx)
                    5'd0:  uart_byte <= "M";
                    5'd1:  uart_byte <= "=";
                    5'd2:  uart_byte <= hex_char(lat_mx[15:12]);
                    5'd3:  uart_byte <= hex_char(lat_mx[11:8]);
                    5'd4:  uart_byte <= hex_char(lat_mx[7:4]);
                    5'd5:  uart_byte <= hex_char(lat_mx[3:0]);
                    5'd6:  uart_byte <= " ";
                    5'd7:  uart_byte <= hex_char(lat_my[15:12]);
                    5'd8:  uart_byte <= hex_char(lat_my[11:8]);
                    5'd9:  uart_byte <= hex_char(lat_my[7:4]);
                    5'd10: uart_byte <= hex_char(lat_my[3:0]);
                    5'd11: uart_byte <= " ";
                    5'd12: uart_byte <= hex_char(lat_mz[15:12]);
                    5'd13: uart_byte <= hex_char(lat_mz[11:8]);
                    5'd14: uart_byte <= hex_char(lat_mz[7:4]);
                    5'd15: uart_byte <= hex_char(lat_mz[3:0]);
                    5'd16: uart_byte <= 8'h0D;
                    5'd17: uart_byte <= 8'h0A;
                    default: uart_byte <= 8'h0A;
                endcase
                if (uart_idx == 5'd17) uart_active <= 1'b0;
                else uart_idx <= uart_idx + 1'b1;
            end
        end
    end

endmodule
