// ============================================================================
// cd_sprott_b_step.v
// 10-тактовое ядро метода CD (Composition Diagonal, h = 0.005, tau = 0.0025)
// для хаотической системы Sprott Case B в формате фиксированной точки Q8.24.
// Поддерживает прямой (iDIR=0) и обратный (iDIR=1) ход, а также
// диффузную связь по каналу X (0), Y (1) или Z (2).
// ============================================================================
module cd_sprott_b_step #(
    parameter integer SYNC_CHANNEL = 1,            // 0=X, 1=Y, 2=Z
    parameter signed [31:0] ONE_Q24     = 32'sd16777216, // 1.0
    parameter signed [31:0] TAU_Q24     = 32'sd41943,    // 0.0025
    parameter signed [31:0] INV_FWD_Q24 = 32'sd16735378, // 1 / (1 + 0.0025)
    parameter signed [31:0] INV_BWD_Q24 = 32'sd16819264, // 1 / (1 - 0.0025)
    parameter signed [31:0] K_Q24       = 32'sd41943040, // 2.5 (для TSR)
    parameter signed [31:0] K_HOLD_Q24  = 32'sd251658240 // 15.0 (для удержания)
)(
    input  wire               iCLK,
    input  wire               iRST,      // active-low
    input  wire               iSTART,    // импульс запуска шага
    input  wire               iDIR,      // 0 = Forward (+tau), 1 = Backward (-tau)
    input  wire               iSYNC_EN,  // 1 = учитывать связь K*(u_m - u_s), 0 = автономно
    input  wire               iHOLD_K,   // 0 = K_Q24 (2.5), 1 = iK_HOLD_Q24
    input  wire        [1:0]  iSYNC_CH,  // 0=X, 1=Y, 2=Z
    input  wire signed [31:0] iK_HOLD_Q24, // настраиваемый K в Q8.24 для удержания
    input  wire signed [31:0] iX,
    input  wire signed [31:0] iY,
    input  wire signed [31:0] iZ,
    input  wire signed [31:0] iUM,       // сигнал Master в формате Q8.24
    output reg  signed [31:0] oX,
    output reg  signed [31:0] oY,
    output reg  signed [31:0] oZ,
    output reg                oDONE,
    output wire               oBUSY
);

    localparam [3:0]
        ST_IDLE = 4'd0,
        ST_C    = 4'd1,
        ST_YZ0  = 4'd2,
        ST_XH   = 4'd3,
        ST_YH   = 4'd4,
        ST_XYH  = 4'd5,
        ST_ZN   = 4'd6,
        ST_YN1  = 4'd7,
        ST_YN2  = 4'd8,
        ST_YZN  = 4'd9,
        ST_XN   = 4'd10;

    reg [3:0] state;

    // Защёлкнутые входные параметры
    reg               r_dir;
    reg               r_sync_en;
    reg               r_hold_k;
    reg        [1:0]  r_ch;
    reg signed [31:0] r_k_hold;
    reg signed [31:0] r_x, r_y, r_z;
    reg signed [31:0] r_err;

    // Промежуточные регистры шага CD
    reg signed [31:0] r_c;
    reg signed [31:0] r_dx0, r_dy0, r_dz;
    reg signed [31:0] r_xh, r_yh, r_zn;
    reg signed [31:0] r_ynum, r_yn;
    reg signed [31:0] r_dx1;

    // Разделяемый знаковый умножитель 32x32 -> 64 (сдвиг >>> 24)
    reg  signed [31:0] mul_a, mul_b;
    wire signed [63:0] mul_full = $signed(mul_a) * $signed(mul_b);
    wire signed [31:0] mul_q24  = mul_full[55:24]; // эквивалентно mul_full >>> 24 без переполнения

    wire signed [31:0] tau_s = r_dir ? -TAU_Q24 : TAU_Q24;
    wire signed [31:0] inv_s = r_dir ? INV_BWD_Q24 : INV_FWD_Q24;

    wire signed [31:0] cx = (r_ch == 2'd0) ? r_c : 32'sd0;
    wire signed [31:0] cy = (r_ch == 2'd1) ? r_c : 32'sd0;
    wire signed [31:0] cz = (r_ch == 2'd2) ? r_c : 32'sd0;

    wire signed [31:0] us_sel = (iSYNC_CH == 2'd0) ? iX :
                                (iSYNC_CH == 2'd1) ? iY : iZ;

    assign oBUSY = (state != ST_IDLE);

    // Комбинационный мультиплексор операндов умножителя
    always @(*) begin
        mul_a = 32'sd0;
        mul_b = 32'sd0;
        case (state)
            ST_C: begin
                mul_a = r_hold_k ? r_k_hold : K_Q24;
                mul_b = r_err;
            end
            ST_YZ0: begin
                mul_a = r_y;
                mul_b = r_z;
            end
            ST_XH: begin
                mul_a = tau_s;
                mul_b = r_dx0;
            end
            ST_YH: begin
                mul_a = tau_s;
                mul_b = r_dy0;
            end
            ST_XYH: begin
                mul_a = r_xh;
                mul_b = r_yh;
            end
            ST_ZN: begin
                mul_a = tau_s;
                mul_b = r_dz;
            end
            ST_YN1: begin
                mul_a = tau_s;
                mul_b = r_xh + cy;
            end
            ST_YN2: begin
                mul_a = r_ynum;
                mul_b = inv_s;
            end
            ST_YZN: begin
                mul_a = r_yn;
                mul_b = r_zn;
            end
            ST_XN: begin
                mul_a = tau_s;
                mul_b = r_dx1;
            end
            default: begin
                mul_a = 32'sd0;
                mul_b = 32'sd0;
            end
        endcase
    end

    always @(posedge iCLK) begin
        if (!iRST) begin
            state     <= ST_IDLE;
            oDONE     <= 1'b0;
            oX        <= 32'sd0;
            oY        <= 32'sd0;
            oZ        <= 32'sd0;
            r_dir     <= 1'b0;
            r_sync_en <= 1'b0;
            r_hold_k  <= 1'b0;
            r_ch      <= 2'd1;
            r_k_hold  <= K_HOLD_Q24;
            r_x       <= 32'sd0;
            r_y       <= 32'sd0;
            r_z       <= 32'sd0;
            r_err     <= 32'sd0;
            r_c       <= 32'sd0;
            r_dx0     <= 32'sd0;
            r_dy0     <= 32'sd0;
            r_dz      <= 32'sd0;
            r_xh      <= 32'sd0;
            r_yh      <= 32'sd0;
            r_zn      <= 32'sd0;
            r_ynum    <= 32'sd0;
            r_yn      <= 32'sd0;
            r_dx1     <= 32'sd0;
        end else begin
            oDONE <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (iSTART) begin
                        r_dir     <= iDIR;
                        r_sync_en <= iSYNC_EN;
                        r_hold_k  <= iHOLD_K;
                        r_ch      <= iSYNC_CH;
                        r_k_hold  <= iK_HOLD_Q24;
                        r_x       <= iX;
                        r_y       <= iY;
                        r_z       <= iZ;
                        r_err     <= iUM - us_sel;
                        state     <= ST_C;
                    end
                end

                ST_C: begin
                    if (!r_sync_en)
                        r_c <= 32'sd0;
                    else
                        r_c <= r_dir ? -mul_q24 : mul_q24;
                    state <= ST_YZ0;
                end

                ST_YZ0: begin
                    r_dx0 <= mul_q24 + cx;
                    state <= ST_XH;
                end

                ST_XH: begin
                    r_xh  <= r_x + mul_q24;
                    r_dy0 <= (r_x + mul_q24) - r_y + cy;
                    state <= ST_YH;
                end

                ST_YH: begin
                    r_yh  <= r_y + mul_q24;
                    state <= ST_XYH;
                end

                ST_XYH: begin
                    r_dz  <= ONE_Q24 - mul_q24 + cz;
                    state <= ST_ZN;
                end

                ST_ZN: begin
                    // z_{n+1} = z_n + 2 * tau * dz = z_n + (tau*dz) + (tau*dz)
                    r_zn  <= r_z + mul_q24 + mul_q24;
                    state <= ST_YN1;
                end

                ST_YN1: begin
                    r_ynum <= r_yh + mul_q24;
                    state  <= ST_YN2;
                end

                ST_YN2: begin
                    r_yn  <= mul_q24;
                    state <= ST_YZN;
                end

                ST_YZN: begin
                    r_dx1 <= mul_q24 + cx;
                    state <= ST_XN;
                end

                ST_XN: begin
                    oX    <= r_xh + mul_q24;
                    oY    <= r_yn;
                    oZ    <= r_zn;
                    oDONE <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
