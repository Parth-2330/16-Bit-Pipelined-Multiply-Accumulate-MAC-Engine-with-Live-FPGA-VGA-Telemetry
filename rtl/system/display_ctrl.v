// ============================================================================
// Module: display_ctrl  (Step 6b: what the board shows)
// Description: Chooses what appears on the 8-digit display and LEDs.
//
//   Display shows the result of the LAST COMMAND (lower 32 bits, hex):
//     MUL            -> the product
//     MAC, READ      -> the accumulator
//     CLEAR          -> the accumulator (00000000)
//
//   All 16 LEDs light when the displayed ACCUMULATOR does not fit in 32 bits.
//   (The accumulator is signed 40-bit. It fits in a signed 32-bit number only if
//    bits [39:31] are all equal: all 0s for positive, all 1s for negative.)
//   A product always fits in 32 bits, so showing a product never lights the LEDs.
//
//   NOTE: the LEDs mean "the display cannot show the whole value". The 40-bit
//   accumulator itself is still correct, and Python shows the full value.
// ============================================================================
module display_ctrl (
    input  wire        clk,
    input  wire        rst,

    // From pkt_rx / mac_ctrl
    input  wire        pkt_valid,
    input  wire [7:0]  pkt_cmd,
    input  wire        busy,              // mac_ctrl busy (packets are ignored)
    input  wire        reply_start,       // 1-cycle pulse: product and acc are valid

    input  wire [31:0] product,
    input  wire [39:0] acc,

    output reg  [31:0] disp_value,        // to seg7_driver
    output reg         disp_ovf,
    output wire [15:0] led
);

    localparam [7:0] CMD_MUL = 8'h03;

    reg [7:0] cmd_r;                      // command currently being executed

    wire acc_fits = (&acc[39:31]) | ~(|acc[39:31]);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            cmd_r      <= 8'd0;
            disp_value <= 32'd0;
            disp_ovf   <= 1'b0;
        end else begin
            if (pkt_valid && !busy)       // same rule mac_ctrl uses to accept a packet
                cmd_r <= pkt_cmd;

            if (reply_start) begin
                if (cmd_r == CMD_MUL) begin
                    disp_value <= product;
                    disp_ovf   <= 1'b0;
                end else begin
                    disp_value <= acc[31:0];
                    disp_ovf   <= ~acc_fits;
                end
            end
        end
    end

    assign led = {16{disp_ovf}};

endmodule
