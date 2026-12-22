// ============================================================================
// uart_rx.v
// Простой приёмник UART 8N1 (по умолчанию 115200 бод при 27 МГц).
// ============================================================================
module uart_rx #(
    parameter integer CLKS_PER_BIT = 234
)(
    input  wire       iCLK,
    input  wire       iRST,   // active-low
    input  wire       iRX,
    output reg  [7:0] oDATA,
    output reg        oVALID
);
    localparam [1:0]
        ST_IDLE  = 2'd0,
        ST_START = 2'd1,
        ST_DATA  = 2'd2,
        ST_STOP  = 2'd3;

    reg [1:0] state;
    reg [8:0] clk_cnt;
    reg [2:0] bit_idx;
    reg [7:0] rx_shift;
    reg       rx_s0, rx_s1;

    always @(posedge iCLK) begin
        if (!iRST) begin
            rx_s0    <= 1'b1;
            rx_s1    <= 1'b1;
            state    <= ST_IDLE;
            clk_cnt  <= 9'd0;
            bit_idx  <= 3'd0;
            rx_shift <= 8'd0;
            oDATA    <= 8'd0;
            oVALID   <= 1'b0;
        end else begin
            rx_s0  <= iRX;
            rx_s1  <= rx_s0;
            oVALID <= 1'b0;

            case (state)
                ST_IDLE: begin
                    clk_cnt <= 9'd0;
                    bit_idx <= 3'd0;
                    if (!rx_s1) begin
                        state <= ST_START;
                    end
                end

                ST_START: begin
                    if (clk_cnt == (CLKS_PER_BIT / 2) - 1) begin
                        if (!rx_s1) begin
                            clk_cnt <= 9'd0;
                            state   <= ST_DATA;
                        end else begin
                            state <= ST_IDLE; // ложный старт
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                ST_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt           <= 9'd0;
                        rx_shift[bit_idx] <= rx_s1;
                        if (bit_idx == 3'd7) begin
                            state <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 1'b1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                ST_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        if (rx_s1) begin
                            oDATA  <= rx_shift;
                            oVALID <= 1'b1;
                        end
                        state <= ST_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end
            endcase
        end
    end

endmodule
