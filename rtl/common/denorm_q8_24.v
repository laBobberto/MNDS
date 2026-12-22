// ============================================================================
// denorm_q8_24.v
// Обратное преобразование 12-битного кода АЦП [0..4095] в знаковый Q8.24.
// ============================================================================
module denorm_q8_24 #(
    parameter integer NORM_SHIFT = 15,
    parameter signed [12:0] ADC_OFFSET = 13'sd0
)(
    input  wire        [11:0] iU12,
    output wire signed [31:0] oDATA_Q24
);
    wire signed [12:0] centered = $signed({1'b0, iU12}) - 13'sd2048 - ADC_OFFSET;
    wire signed [31:0] ext      = {{19{centered[12]}}, centered};

    assign oDATA_Q24 = ext <<< NORM_SHIFT;
endmodule
