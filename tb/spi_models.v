`timescale 1ns/1ps

// ============================================================================
// spi_models.v
// Поведенческие модели микросхем:
//   1. DAC121S101 (16-бит кадр: {4'b0000, D[11:0]}, захват по спаду SCLK)
//   2. MCP3201    (16-бит кадр: {2'bxx, null(0), D[11:0], ...}, выдача по спаду CLK)
//   3. MCP4921    (16-бит кадр: {4'b0011, D[11:0]}, обновление по фронту CS#)
// ============================================================================

module model_dac121s101 (
    input  wire        iSYNC,
    input  wire        iSCLK,
    input  wire        iDIN,
    output reg  [11:0] oVOUT_U12,
    output reg         oUPDATED
);
    reg [15:0] shift_reg;
    integer    bit_cnt;

    initial begin
        oVOUT_U12 = 12'd2048;
        oUPDATED  = 1'b0;
        shift_reg = 16'd0;
        bit_cnt   = 0;
    end

    always @(negedge iSYNC) begin
        bit_cnt   = 0;
        shift_reg = 16'd0;
    end

    always @(negedge iSCLK) begin
        if (!iSYNC) begin
            shift_reg = {shift_reg[14:0], iDIN};
            bit_cnt   = bit_cnt + 1;
            if (bit_cnt == 16) begin
                oVOUT_U12 <= shift_reg[11:0];
                oUPDATED  <= ~oUPDATED;
            end
        end
    end
endmodule


module model_mcp3201 (
    input  wire [11:0] iVIN_U12,
    input  wire        iCS,
    input  wire        iCLK,
    output reg         oDOUT
);
    reg [15:0] tx_frame;
    integer    bit_idx;

    initial begin
        oDOUT    = 1'bz;
        tx_frame = 16'd0;
        bit_idx  = 15;
    end

    always @(negedge iCS) begin
        // Захват входного напряжения при спаде CS#:
        // Формат MCP3201, совпадающий с adc_ctrl.v (oDATA <= shift_reg[12:1]):
        //   бит 15 (1-й фронт CLK) = X (T_sample)
        //   бит 14 (2-й фронт CLK) = X
        //   бит 13 (3-й фронт CLK) = 0 (Null bit)
        //   биты 12..1 (4..15-й фронты CLK) = B11..B0
        //   бит 0  (16-й фронт CLK) = B1 (после B0)
        tx_frame = {2'b00, 1'b0, iVIN_U12, 1'b0};
        bit_idx  = 15;
        oDOUT    = tx_frame[15];
    end

    always @(posedge iCS) begin
        oDOUT = 1'bz;
    end

    always @(negedge iCLK) begin
        if (!iCS) begin
            if (bit_idx > 0)
                bit_idx = bit_idx - 1;
            oDOUT <= tx_frame[bit_idx];
        end
    end
endmodule


module model_mcp4921 (
    input  wire        iCS,
    input  wire        iSCK,
    input  wire        iSDI,
    output reg  [11:0] oVOUT_U12,
    output reg         oUPDATED
);
    reg [15:0] shift_reg;
    integer    bit_cnt;

    initial begin
        oVOUT_U12 = 12'd2048;
        oUPDATED  = 1'b0;
        shift_reg = 16'd0;
        bit_cnt   = 0;
    end

    always @(negedge iCS) begin
        bit_cnt   = 0;
        shift_reg = 16'd0;
    end

    always @(posedge iSCK) begin
        if (!iCS) begin
            shift_reg = {shift_reg[14:0], iSDI};
            bit_cnt   = bit_cnt + 1;
        end
    end

    always @(posedge iCS) begin
        if (bit_cnt == 16 && shift_reg[15:12] == 4'b0011) begin
            oVOUT_U12 <= shift_reg[11:0];
            oUPDATED  <= ~oUPDATED;
        end
    end
endmodule
