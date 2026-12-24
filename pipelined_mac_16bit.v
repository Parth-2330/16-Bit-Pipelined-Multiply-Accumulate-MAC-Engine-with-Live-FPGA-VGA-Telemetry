
// ============================================================================
// Module: pipelined_mac_16bit
// Description: Complete 16-bit Signed Pipelined MAC Unit (Phase 1 + Phase 2)
//              Includes Radix-4 Multiplier + 40-Bit Overflow-Protected Accumulator
// Target: Xilinx Artix-7 FPGA (xc7a35tcsg324-1)
// ============================================================================

module pipelined_mac_16bit (
    input  wire        clk,          // System Clock (100 MHz target constraint)
    input  wire        rst,          // Master Reset (Active-High)
    input  wire        mac_en,       // Multiplier Enable (Operand Isolation)
    input  wire        accum_en,     // Accumulator Enable
    input  wire        clr_acc,      // Clear Accumulator Register (Active-High)
    input  wire signed [15:0] a,     // 16-bit Signed Multiplicand
    input  wire signed [15:0] b,     // 16-bit Signed Multiplier
    output reg  signed [39:0] acc_out // 40-bit Guarded Accumulator Output
);

    // ========================================================================
    // 1. PHASE 1 MULTIPLIER CORE INSTANTIATION (3-Cycle Latency)
    // ========================================================================
    wire signed [31:0] mult_product;

    booth_multiplier_16bit u_multiplier (
        .clk(clk),
        .rst(rst),
        .mac_en(mac_en),
        .a(a),
        .b(b),
        .product(mult_product)
    );

    // ========================================================================
    // 2. SIGN EXTENSION TO 40 BITS (8 Guard Bits)
    // ========================================================================
    // Extend 32-bit product to 40-bit signed format to prevent overflow
    wire signed [39:0] mult_product_ext;
    assign mult_product_ext = {{8{mult_product[31]}}, mult_product};

    // ========================================================================
    // 3. PIPELINE STAGE 4: ACCUMULATOR REGISTER & ADDER
    // ========================================================================
    wire signed [39:0] next_acc_val;
    assign next_acc_val = acc_out + mult_product_ext;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            acc_out <= 40'sd0;
        end else if (clr_acc) begin
            acc_out <= 40'sd0;
        end else if (accum_en) begin
            acc_out <= next_acc_val;
        end
    end

endmodule