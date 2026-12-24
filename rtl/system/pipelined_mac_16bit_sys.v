// ============================================================================
// Module: pipelined_mac_16bit_sys
// Description: System-project copy of pipelined_mac_16bit.
//   The ONLY difference from the paper version is that the 32-bit multiplier
//   product is brought out as an output port (mult_product), because the UART
//   reply needs it. The arithmetic and registers are unchanged, so the paper
//   project (and its reported numbers) stays untouched.
// ============================================================================
module pipelined_mac_16bit_sys (
    input  wire        clk,
    input  wire        rst,
    input  wire        mac_en,
    input  wire        accum_en,
    input  wire        clr_acc,
    input  wire signed [15:0] a,
    input  wire signed [15:0] b,
    output wire signed [31:0] mult_product,   // added port (was an internal wire)
    output reg  signed [39:0] acc_out
);

    booth_multiplier_16bit u_multiplier (
        .clk(clk),
        .rst(rst),
        .mac_en(mac_en),
        .a(a),
        .b(b),
        .product(mult_product)
    );

    wire signed [39:0] mult_product_ext;
    assign mult_product_ext = {{8{mult_product[31]}}, mult_product};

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
