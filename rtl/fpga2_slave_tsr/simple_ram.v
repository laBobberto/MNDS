// ============================================================================
// simple_ram.v
// Синхронная однопортовая память (синтезируется в BSRAM на Tang Nano 9K).
// ============================================================================
module simple_ram #(
    parameter integer DATA_WIDTH = 12,
    parameter integer ADDR_WIDTH = 10  // 1024 слова
)(
    input  wire                  iCLK,
    input  wire                  iWE,
    input  wire [ADDR_WIDTH-1:0] iADDR,
    input  wire [DATA_WIDTH-1:0] iWDATA,
    output reg  [DATA_WIDTH-1:0] oRDATA
);
    reg [DATA_WIDTH-1:0] mem [0:(1<<ADDR_WIDTH)-1];

    always @(posedge iCLK) begin
        if (iWE)
            mem[iADDR] <= iWDATA;
        oRDATA <= mem[iADDR];
    end
endmodule
