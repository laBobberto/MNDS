// ============================================================================
// norm_q8_24.v
// Преобразование знакового Q8.24 в беззнаковый 12-битный код ЦАП [0..4095].
// При NORM_SHIFT = 15: диапазон [-4.0, +4.0) <-> [0, 4095] (оптимально для Y).
// При NORM_SHIFT = 16: диапазон [-8.0, +8.0) <-> [0, 4095] (для X, Z).
// ============================================================================
module norm_q8_24 #(
    parameter integer NORM_SHIFT = 15
)(
    input  wire signed [31:0] iDATA_Q24,
    output reg         [11:0] oU12
);
    reg signed [31:0] shifted;

    always @(*) begin
        shifted = iDATA_Q24 >>> NORM_SHIFT;
        if (shifted < -32'sd2048)
            oU12 = 12'd0;
        else if (shifted > 32'sd2047)
            oU12 = 12'd4095;
        else
            oU12 = shifted[11:0] + 12'd2048;
    end
endmodule
