// ============================================================================
// Module: uart_echo
// Description: Sends back every byte it receives (RX -> TX).
//   Step 3: used in simulation as a loopback test of uart_rx + uart_tx.
//   Later:  the same module is the first test on the real board
//           (PC sends a byte, FPGA returns it, Python compares).
//
// USE_HOLD = 1 : a 1-byte holding register stores a byte that arrives while
//                the transmitter is still busy, then sends it when free.
// USE_HOLD = 0 : receiver is wired straight to the transmitter. Bytes that
//                arrive while the transmitter is busy are lost.
// ============================================================================
module uart_echo #(
    parameter CLKS_PER_BIT = 868,
    parameter USE_HOLD     = 1
)(
    input  wire clk,
    input  wire rst,
    input  wire rx,          // from the PC
    output wire tx           // to the PC
);

    wire [7:0] rx_data;
    wire       rx_valid;
    wire [7:0] tx_data;
    wire       tx_start;
    wire       tx_busy;
    wire       tx_done;

    uart_rx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_rx (
        .clk(clk), .rst(rst), .rx(rx),
        .rx_data(rx_data), .rx_valid(rx_valid)
    );

    uart_tx #(.CLKS_PER_BIT(CLKS_PER_BIT)) u_tx (
        .clk(clk), .rst(rst),
        .tx_start(tx_start), .tx_data(tx_data),
        .tx(tx), .tx_busy(tx_busy), .tx_done(tx_done)
    );

    generate
        if (USE_HOLD) begin : g_hold
            reg [7:0] hold_data;
            reg       hold_valid;
            reg       start_r;

            always @(posedge clk or posedge rst) begin
                if (rst) begin
                    hold_data  <= 8'd0;
                    hold_valid <= 1'b0;
                    start_r    <= 1'b0;
                end else begin
                    start_r <= 1'b0;                       // 1-cycle pulse
                    // A waiting byte is sent as soon as the transmitter is free
                    if (hold_valid && !tx_busy && !start_r) begin
                        start_r    <= 1'b1;
                        hold_valid <= 1'b0;
                    end
                    // A newly received byte goes into the holding register
                    if (rx_valid) begin
                        hold_data  <= rx_data;
                        hold_valid <= 1'b1;
                    end
                end
            end

            assign tx_start = start_r;
            assign tx_data  = hold_data;
        end else begin : g_direct
            assign tx_start = rx_valid;
            assign tx_data  = rx_data;
        end
    endgenerate

endmodule
