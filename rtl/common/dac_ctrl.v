// ============================================================================
// dac_ctrl.v
// SPI-контроллер для 12-битных ЦАП:
//   DAC121S101: FRAME_HEADER = 4'b0000 (normal operation)
//   MCP4921:    FRAME_HEADER = 4'b0011 (write, unbuffered Vref, gain 1x, active)
// Тайминги проверены в железе (kursach_skhemota.docx): SCLK ~ 250 кГц при 27 МГц.
// ============================================================================
module dac_ctrl #(
    parameter [3:0]    FRAME_HEADER   = 4'b0000,
    parameter integer  HALF_SCLK_CLKS = 54,
    parameter integer  CS_SETUP_CLKS  = 32,
    parameter integer  CS_HOLD_CLKS   = 32
)(
    input  wire        iCLK,
    input  wire        iRST,      // active-low
    input  wire        iGO,
    input  wire [11:0] iDATA,
    output reg         oSYNC,
    output reg         oSCLK,
    output reg         oDIN,
    output wire        oBUSY,
    output reg         oDONE
);
    localparam [2:0]
        ST_IDLE     = 3'd0,
        ST_CS_SETUP = 3'd1,
        ST_LOW      = 3'd2,
        ST_HIGH     = 3'd3,
        ST_CS_HOLD  = 3'd4;

    reg [2:0]  state;
    reg [7:0]  wait_cnt;
    reg [4:0]  bit_idx;
    reg [15:0] frame;

    assign oBUSY = (state != ST_IDLE);

    always @(posedge iCLK) begin
        if (!iRST) begin
            state    <= ST_IDLE;
            wait_cnt <= 8'd0;
            bit_idx  <= 5'd0;
            frame    <= 16'd0;
            oSYNC    <= 1'b1;
            oSCLK    <= 1'b0;
            oDIN     <= 1'b0;
            oDONE    <= 1'b0;
        end else begin
            oDONE <= 1'b0;
            case (state)
                ST_IDLE: begin
                    oSYNC    <= 1'b1;
                    oSCLK    <= 1'b0;
                    oDIN     <= 1'b0;
                    wait_cnt <= 8'd0;
                    bit_idx  <= 5'd15;
                    if (iGO) begin
                        frame    <= {FRAME_HEADER, iDATA};
                        oSYNC    <= 1'b0;
                        oSCLK    <= 1'b0;
                        oDIN     <= 1'b0;
                        wait_cnt <= CS_SETUP_CLKS - 1;
                        state    <= ST_CS_SETUP;
                    end
                end

                ST_CS_SETUP: begin
                    oSYNC <= 1'b0;
                    oSCLK <= 1'b0;
                    oDIN  <= frame[15];
                    if (wait_cnt == 0) begin
                        wait_cnt <= HALF_SCLK_CLKS - 1;
                        state    <= ST_HIGH;
                        oSCLK    <= 1'b1;
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                ST_HIGH: begin
                    oSYNC <= 1'b0;
                    oDIN  <= frame[bit_idx];
                    if (wait_cnt == 0) begin
                        oSCLK <= 1'b0;
                        if (bit_idx == 0) begin
                            wait_cnt <= CS_HOLD_CLKS - 1;
                            state    <= ST_CS_HOLD;
                        end else begin
                            bit_idx  <= bit_idx - 1'b1;
                            wait_cnt <= HALF_SCLK_CLKS - 1;
                            state    <= ST_LOW;
                        end
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                ST_LOW: begin
                    oSYNC <= 1'b0;
                    oSCLK <= 1'b0;
                    oDIN  <= frame[bit_idx];
                    if (wait_cnt == 0) begin
                        wait_cnt <= HALF_SCLK_CLKS - 1;
                        state    <= ST_HIGH;
                        oSCLK    <= 1'b1;
                    end else begin
                        wait_cnt <= wait_cnt - 1'b1;
                    end
                end

                ST_CS_HOLD: begin
                    oSYNC <= 1'b0;
                    oSCLK <= 1'b0;
                    oDIN  <= 1'b0;
                    if (wait_cnt == 0) begin
                        oSYNC <= 1'b1;
                        oDONE <= 1'b1;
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
