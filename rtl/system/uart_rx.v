// ============================================================================
// Module: uart_rx
// Description: UART Receiver, 8N1 format (8 data bits, no parity, 1 stop bit)
//              Default: 115200 baud with a 100 MHz system clock
// Target: Nexys A7-100T (xc7a100tcsg324-1)
// ============================================================================
module uart_rx #(
    parameter CLKS_PER_BIT = 868          // 100,000,000 / 115,200 = 868
)(
    input  wire       clk,                // 100 MHz system clock
    input  wire       rst,                // Active-high reset
    input  wire       rx,                 // Serial line coming from the PC
    output reg  [7:0] rx_data,            // Received byte
    output reg        rx_valid            // 1-cycle pulse: rx_data is ready
);

    // ------------------------------------------------------------------------
    // 1. Two flip-flop synchronizer
    //    'rx' comes from outside the FPGA and is not aligned to our clock.
    //    Passing it through two flip-flops prevents metastability.
    // ------------------------------------------------------------------------
    reg rx_sync1, rx_sync2;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            rx_sync1 <= 1'b1;             // UART line idles HIGH
            rx_sync2 <= 1'b1;
        end else begin
            rx_sync1 <= rx;
            rx_sync2 <= rx_sync1;
        end
    end

    // ------------------------------------------------------------------------
    // 2. Receiver state machine
    // ------------------------------------------------------------------------
    localparam S_IDLE  = 2'd0;            // Waiting for a start bit
    localparam S_START = 2'd1;            // Checking the middle of start bit
    localparam S_DATA  = 2'd2;            // Sampling the 8 data bits
    localparam S_STOP  = 2'd3;            // Checking the stop bit

    reg [1:0]                        state;
    reg [$clog2(CLKS_PER_BIT)-1:0]   clk_cnt;    // Counts clocks within a bit
    reg [2:0]                        bit_idx;    // Which data bit (0 to 7)
    reg [7:0]                        shift_reg;  // Collects incoming bits

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state     <= S_IDLE;
            clk_cnt   <= 0;
            bit_idx   <= 3'd0;
            shift_reg <= 8'd0;
            rx_data   <= 8'd0;
            rx_valid  <= 1'b0;
        end else begin
            rx_valid <= 1'b0;             // Default: valid is only a 1-cycle pulse

            case (state)
                // ------------------------------------------------------------
                S_IDLE: begin
                    clk_cnt <= 0;
                    bit_idx <= 3'd0;
                    if (rx_sync2 == 1'b0)         // Line dropped LOW: start bit
                        state <= S_START;
                end

                // ------------------------------------------------------------
                // Wait half a bit period to reach the MIDDLE of the start bit
                S_START: begin
                    if (clk_cnt == (CLKS_PER_BIT - 1) / 2) begin
                        clk_cnt <= 0;
                        if (rx_sync2 == 1'b0)     // Still LOW: genuine start bit
                            state <= S_DATA;
                        else                      // Went HIGH: it was a glitch
                            state <= S_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                // ------------------------------------------------------------
                // Wait one full bit period, then sample (lands mid-bit each time)
                S_DATA: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt            <= 0;
                        shift_reg[bit_idx] <= rx_sync2;   // LSB arrives first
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
                // Sample the middle of the stop bit; it must be HIGH
                S_STOP: begin
                    if (clk_cnt == CLKS_PER_BIT - 1) begin
                        clk_cnt <= 0;
                        if (rx_sync2 == 1'b1) begin   // Valid frame
                            rx_data  <= shift_reg;
                            rx_valid <= 1'b1;
                        end                           // Else: framing error, drop byte
                        state <= S_IDLE;
                    end else begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
