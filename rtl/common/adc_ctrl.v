// ============================================================================
// adc_ctrl.v
// SPI-контроллер для 12-битного АЦП MCP3201 (из kursach_skhemota.docx).
// Принимает 16 тактов (T_sample + null bit + B11..B0 + ...), выдаёт shift_reg[12:1].
// ============================================================================
module adc_ctrl #(
    parameter integer HALF_SCLK_CLKS = 54,
    parameter integer CS_SETUP_CLKS  = 32,
    parameter integer CS_HOLD_CLKS   = 32
)(
    input  wire        iCLK,
    input  wire        iRST,      // active-low
    input  wire        iGO,
    input  wire        iDOUT,
    output reg  [11:0] oDATA,
    output reg         oDONE,
    output reg         oBUSY,
    output reg         oCS,
    output reg         oSCLK
);
    localparam integer TOTAL_BITS = 16;
    localparam [2:0]
        ST_IDLE     = 3'd0,
        ST_CS_SETUP = 3'd1,
        ST_HIGH     = 3'd2,
        ST_LOW      = 3'd3,
        ST_CS_HOLD  = 3'd4;

    reg [2:0]  state;
    reg [15:0] wait_cnt;
    reg [4:0]  bit_cnt;
    reg [15:0] shift_reg;

    always @(posedge iCLK) begin
        if (!iRST) begin
            state     <= ST_IDLE;
            wait_cnt  <= 16'd0;
            bit_cnt   <= 5'd0;
            shift_reg <= 16'd0;
            oDATA     <= 12'd0;
            oDONE     <= 1'b0;
            oBUSY     <= 1'b0;
            oCS       <= 1'b1;
            oSCLK     <= 1'b0;
        end else begin
            oDONE <= 1'b0;
            case (state)
                ST_IDLE: begin
                    oBUSY     <= 1'b0;
                    oCS       <= 1'b1;
                    oSCLK     <= 1'b0;
                    wait_cnt  <= 16'd0;
                    bit_cnt   <= 5'd0;
                    shift_reg <= 16'd0;
                    if (iGO) begin
                        oBUSY    <= 1'b1;
                        oCS      <= 1'b0;
                        wait_cnt <= CS_SETUP_CLKS - 1;
                        state    <= ST_CS_SETUP;
                    end
                end

                ST_CS_SETUP: begin
                    oBUSY <= 1'b1;
                    oCS   <= 1'b0;
                    oSCLK <= 1'b0;
                    if (wait_cnt == 0) begin
                        oSCLK     <= 1'b1;
                        shift_reg <= {shift_reg[14:0], iDOUT};
                        bit_cnt   <= 5'd1;
                        wait_cnt  <= HALF_SCLK_CLKS - 1;
                        state     <= ST_HIGH;
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                ST_HIGH: begin
                    oBUSY <= 1'b1;
                    oCS   <= 1'b0;
                    oSCLK <= 1'b1;
                    if (wait_cnt == 0) begin
                        oSCLK <= 1'b0;
                        if (bit_cnt == TOTAL_BITS) begin
                            wait_cnt <= CS_HOLD_CLKS - 1;
                            state    <= ST_CS_HOLD;
                        end else begin
                            wait_cnt <= HALF_SCLK_CLKS - 1;
                            state    <= ST_LOW;
                        end
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                ST_LOW: begin
                    oBUSY <= 1'b1;
                    oCS   <= 1'b0;
                    oSCLK <= 1'b0;
                    if (wait_cnt == 0) begin
                        oSCLK     <= 1'b1;
                        shift_reg <= {shift_reg[14:0], iDOUT};
                        bit_cnt   <= bit_cnt + 1'b1;
                        wait_cnt  <= HALF_SCLK_CLKS - 1;
                        state     <= ST_HIGH;
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                ST_CS_HOLD: begin
                    oBUSY <= 1'b1;
                    oCS   <= 1'b0;
                    oSCLK <= 1'b0;
                    if (wait_cnt == 0) begin
                        oDATA <= shift_reg[12:1];
                        oDONE <= 1'b1;
                        oBUSY <= 1'b0;
                        oCS   <= 1'b1;
                        state <= ST_IDLE;
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
