// ============================================================================
// uart_tx.v
// Передатчик UART 8N1 (по умолчанию 115200 бод при 27 МГц: 27e6 / 115200 = 234).
// ============================================================================
module uart_tx #(
    parameter integer CLKS_PER_BIT = 234
)(
    input  wire       iCLK,
    input  wire       iRST,   // active-low
    input  wire       iSEND,
    input  wire [7:0] iDATA,
    output reg        oTX,
    output wire       oBUSY
);
    localparam [1:0]
        ST_IDLE  = 2'd0,
        ST_START = 2'd1,
        ST_DATA  = 2'd2,
        ST_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  tx_byte;

    assign oBUSY = (state != ST_IDLE);

    always @(posedge iCLK) begin
        if (!iRST) begin
            state   <= ST_IDLE;
            clk_cnt <= 16'd0;
            bit_idx <= 3'd0;
            tx_byte <= 8'd0;
            oTX     <= 1'b1;
        end else begin
            case (state)
                ST_IDLE: begin
                    oTX <= 1'b1;
                    if (iSEND) begin
                        tx_byte <= iDATA;
                        clk_cnt <= 16'd0;
                        oTX     <= 1'b0; // start bit
                        state   <= ST_START;
                    end
                end

                ST_START: begin
                    oTX <= 1'b0;
                    if (clk_cnt >= CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        bit_idx <= 3'd0;
                        oTX     <= tx_byte[0];
                        state   <= ST_DATA;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                ST_DATA: begin
                    oTX <= tx_byte[bit_idx];
                    if (clk_cnt >= CLKS_PER_BIT - 1) begin
                        clk_cnt <= 16'd0;
                        if (bit_idx == 3'd7) begin
                            oTX   <= 1'b1; // stop bit
                            state <= ST_STOP;
                        end else begin
                            bit_idx <= bit_idx + 1'b1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                ST_STOP: begin
                    oTX <= 1'b1;
                    if (clk_cnt >= CLKS_PER_BIT - 1) begin
                        state <= ST_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
