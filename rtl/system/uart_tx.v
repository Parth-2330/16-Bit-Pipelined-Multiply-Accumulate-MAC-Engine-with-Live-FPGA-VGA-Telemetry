// ============================================================================
// Module: uart_tx
// Description: UART Transmitter, 8N1 format (8 data bits, no parity, 1 stop bit)
//              Default: 115200 baud with a 100 MHz system clock
// Usage:       Put the byte on tx_data and pulse tx_start for ONE clock cycle
//              while tx_busy is LOW. The byte is latched internally, so
//              tx_data does not need to be held afterwards.
// Target: Nexys A7-100T (xc7a100tcsg324-1)
// ============================================================================
module uart_tx #(
    parameter CLKS_PER_BIT = 868          // 100,000,000 / 115,200 = 868
)(
    input  wire       clk,                // 100 MHz system clock
    input  wire       rst,                // Active-high reset
    input  wire       tx_start,           // 1-cycle pulse: begin sending tx_data
    input  wire [7:0] tx_data,            // Byte to send
    output reg        tx,                 // Serial line going to the PC
    output wire       tx_busy,            // HIGH while a byte is being sent
    output reg        tx_done             // 1-cycle pulse when the byte is finished
);

    localparam S_IDLE  = 2'd0;            // Line HIGH, waiting for tx_start
    localparam S_START = 2'd1;            // Sending the start bit (0)
    localparam S_DATA  = 2'd2;            // Sending the 8 data bits, LSB first
    localparam S_STOP  = 2'd3;            // Sending the stop bit (1)

    reg [1:0]                        state;
    reg [$clog2(CLKS_PER_BIT)-1:0]   clk_cnt;    // Counts clocks within a bit
    reg [2:0]                        bit_idx;    // Which data bit (0 to 7)
    reg [7:0]                        shift_reg;  // Latched copy of tx_data

    assign tx_busy = (state != S_IDLE);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state     <= S_IDLE;
            clk_cnt   <= 0;
            bit_idx   <= 3'd0;
            shift_reg <= 8'd0;
            tx        <= 1'b1;            // UART line idles HIGH
            tx_done   <= 1'b0;
        end else begin
            tx_done <= 1'b0;              // Default: done is only a 1-cycle pulse

            case (state)
                // ------------------------------------------------------------
                S_IDLE: begin
                    tx      <= 1'b1;
                    clk_cnt <= 0;
                    bit_idx <= 3'd0;
                    if (tx_start) begin
                        shift_reg <= tx_data;         // Latch the byte now
                        state     <= S_START;
                    end
                end

                // ------------------------------------------------------------
                S_START: begin
                    tx <= 1'b0;                       // Start bit
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 0;
                        state   <= S_DATA;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                // ------------------------------------------------------------
                S_DATA: begin
                    tx <= shift_reg[bit_idx];         // LSB goes out first
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 0;
                        if (bit_idx == 3'd7) begin
                            bit_idx <= 3'd0;
                            state   <= S_STOP;
                        end else begin
                            bit_idx <= bit_idx + 1'b1;
                        end
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                // ------------------------------------------------------------
                S_STOP: begin
                    tx <= 1'b1;                       // Stop bit
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 0;
                        tx_done <= 1'b1;              // Tell the rest of the system
                        state   <= S_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
