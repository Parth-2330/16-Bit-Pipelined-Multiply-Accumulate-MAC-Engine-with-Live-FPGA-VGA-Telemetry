// ============================================================================
// Module: result_tx  (Step 5: result sender)
// Description: Sends the 9-byte reply to the PC through uart_tx.
//
// Reply format (FPGA -> PC), most significant byte first:
//   bytes 0-3 : mult_product[31:0]   (32-bit signed, last product)
//   bytes 4-8 : acc_out[39:0]        (40-bit signed accumulator)
//
// How it works:
//   1. When 'start' pulses, product and accumulator are copied into a snapshot
//      register, so the reply stays consistent even if the MAC values change
//      while the bytes are still being sent.
//   2. For each byte it waits until uart_tx is free, pulses tx_start with the
//      byte, then waits for tx_done before sending the next one.
// ============================================================================
module result_tx (
    input  wire        clk,
    input  wire        rst,

    // From mac_ctrl / the MAC
    input  wire        start,             // 1-cycle pulse: values are valid now
    input  wire [31:0] product,
    input  wire [39:0] acc,

    // To / from uart_tx
    output reg         tx_start,
    output reg  [7:0]  tx_data,
    input  wire        tx_busy,
    input  wire        tx_done,

    output wire        busy               // HIGH while a reply is being sent
);

    localparam [1:0] S_IDLE = 2'd0;       // waiting for start
    localparam [1:0] S_LOAD = 2'd1;       // hand the next byte to uart_tx
    localparam [1:0] S_WAIT = 2'd2;       // wait until that byte is fully sent

    reg [1:0]  state;
    reg [71:0] snap;                      // {product, acc}
    reg [3:0]  idx;                       // byte number 0..8

    assign busy = (state != S_IDLE);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state    <= S_IDLE;
            snap     <= 72'd0;
            idx      <= 4'd0;
            tx_start <= 1'b0;
            tx_data  <= 8'd0;
        end else begin
            tx_start <= 1'b0;             // default: 1-cycle pulse

            case (state)
                S_IDLE: begin
                    if (start) begin      // start while busy is ignored
                        snap  <= {product, acc};
                        idx   <= 4'd0;
                        state <= S_LOAD;
                    end
                end

                S_LOAD: begin
                    if (!tx_busy) begin
                        tx_data  <= snap[71 - 8*idx -: 8];   // byte idx, MSB first
                        tx_start <= 1'b1;
                        state    <= S_WAIT;
                    end
                end

                S_WAIT: begin
                    if (tx_done) begin
                        if (idx == 4'd8) begin
                            state <= S_IDLE;                 // all 9 bytes sent
                        end else begin
                            idx   <= idx + 1'b1;
                            state <= S_LOAD;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
