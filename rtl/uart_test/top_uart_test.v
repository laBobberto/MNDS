// ============================================================================
// top_uart_test.v (Tang Nano 9K)
// Минимальный тест вывода сообщений в встроенный USB-UART (пин 17, 115200 8N1).
// Раз в 0.5 с отправляет строку: "Tang Nano 9K UART OK #XXXX\r\n"
// и переключает светодиод LED[0].
// ============================================================================
module top_uart_test #(
    parameter integer CLK_HZ       = 27000000,
    parameter integer BAUD         = 115200,
    parameter integer PERIOD_CLKS  = 13500000  // 0.5 с при 27 МГц
)(
    input  wire       iCLK,      // 27 МГц (пин 52)
    input  wire       iRST,      // active-low (пин 3, кнопка S1)
    output wire       oUART_TX,  // Встроенный USB-UART Tang Nano 9K (пин 17)
    output wire [5:0] oLED       // active-low светодиоды Tang Nano 9K
);
    localparam integer CLKS_PER_BIT = CLK_HZ / BAUD;
    localparam integer MSG_LEN      = 28; // "Tang Nano 9K UART OK #XXXX\r\n"

    reg [24:0] timer_cnt = 25'd0;
    reg [15:0] msg_cnt   = 16'd0;
    reg [4:0]  byte_idx  = 5'd0;
    reg        tx_active = 1'b0;
    reg        tx_send   = 1'b0;
    reg [7:0]  tx_data   = 8'd0;
    reg        led_hb    = 1'b0;
    wire       tx_busy;

    uart_tx #(
        .CLKS_PER_BIT(CLKS_PER_BIT)
    ) u_uart (
        .iCLK  (iCLK),
        .iRST  (iRST),
        .iSEND (tx_send),
        .iDATA (tx_data),
        .oTX   (oUART_TX),
        .oBUSY (tx_busy)
    );

    function [7:0] hex_char;
        input [3:0] nib;
        begin
            hex_char = (nib < 4'd10) ? (8'h30 + nib) : (8'h41 + nib - 4'd10);
        end
    endfunction

    always @(posedge iCLK) begin
        if (!iRST) begin
            timer_cnt <= 25'd0;
            msg_cnt   <= 16'd0;
            byte_idx  <= 5'd0;
            tx_active <= 1'b0;
            tx_send   <= 1'b0;
            tx_data   <= 8'd0;
            led_hb    <= 1'b0;
        end else begin
            tx_send <= 1'b0;

            if (timer_cnt >= PERIOD_CLKS - 1) begin
                timer_cnt <= 25'd0;
                if (!tx_active) begin
                    tx_active <= 1'b1;
                    byte_idx  <= 5'd0;
                    led_hb    <= ~led_hb;
                end
            end else begin
                timer_cnt <= timer_cnt + 1'b1;
            end

            if (tx_active && !tx_busy && !tx_send) begin
                tx_send <= 1'b1;
                case (byte_idx)
                    5'd0:  tx_data <= "T";
                    5'd1:  tx_data <= "a";
                    5'd2:  tx_data <= "n";
                    5'd3:  tx_data <= "g";
                    5'd4:  tx_data <= " ";
                    5'd5:  tx_data <= "N";
                    5'd6:  tx_data <= "a";
                    5'd7:  tx_data <= "n";
                    5'd8:  tx_data <= "o";
                    5'd9:  tx_data <= " ";
                    5'd10: tx_data <= "9";
                    5'd11: tx_data <= "K";
                    5'd12: tx_data <= " ";
                    5'd13: tx_data <= "U";
                    5'd14: tx_data <= "A";
                    5'd15: tx_data <= "R";
                    5'd16: tx_data <= "T";
                    5'd17: tx_data <= " ";
                    5'd18: tx_data <= "O";
                    5'd19: tx_data <= "K";
                    5'd20: tx_data <= " ";
                    5'd21: tx_data <= "#";
                    5'd22: tx_data <= hex_char(msg_cnt[15:12]);
                    5'd23: tx_data <= hex_char(msg_cnt[11:8]);
                    5'd24: tx_data <= hex_char(msg_cnt[7:4]);
                    5'd25: tx_data <= hex_char(msg_cnt[3:0]);
                    5'd26: tx_data <= 8'h0D; // \r
                    5'd27: tx_data <= 8'h0A; // \n
                    default: tx_data <= 8'h0A;
                endcase

                if (byte_idx == MSG_LEN - 1) begin
                    tx_active <= 1'b0;
                    msg_cnt   <= msg_cnt + 1'b1;
                end else begin
                    byte_idx <= byte_idx + 1'b1;
                end
            end
        end
    end

    // active-low: 0 = горит
    assign oLED = ~{5'b00000, led_hb};
endmodule
