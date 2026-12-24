

// ============================================================================
// Major Project: 16-Bit High-Speed Pipelined MAC Architecture with Power Optimization
// File: booth_multiplier_16bit.v (Single File Implementation)
// ============================================================================
// ============================================================================
// Helper Module A: 1-Bit Full Adder / 3:2 Compressor Slice
// ============================================================================
module fa_slice (
    input  wire a,
    input  wire b,
    input  wire cin,
    output wire sum,
    output wire cout
);
    assign sum  = a ^ b ^ cin;
    assign cout = (a & b) | (b & cin) | (a & cin);
endmodule

// ============================================================================
// Helper Module B: 32-Bit Vector 3:2 Carry-Save Compressor Block
// ============================================================================
module csa_32bit (
    input  wire [31:0] in0,
    input  wire [31:0] in1,
    input  wire [31:0] in2,
    output wire [31:0] sum,
    output wire [31:0] carry
);
    wire [31:0] cout_raw;

    genvar i;
    generate
        for (i = 0; i < 32; i = i + 1) begin : gen_csa_slices
            fa_slice u_fa (
                .a   (in0[i]),
                .b   (in1[i]),
                .cin (in2[i]),
                .sum (sum[i]),
                .cout(cout_raw[i])
            );
        end
    endgenerate

    // Carry outputs shift left by 1 for the next adder/compressor stage
    assign carry = {cout_raw[30:0], 1'b0};
endmodule
// Module 1: Booth Encoder Slice (Triplets to Control Signals)
module booth_encoder (
    input  wire [2:0] triplet, // {b_{2i+1}, b_{2i}, b_{2i-1}}
    output reg        single,  // 1x A
    output reg        double,  // 2x A
    output reg        neg,     // Invert (1's complement)
    output reg        zero     // Zero output
);
    always @(*) begin
        case (triplet)
            3'b000: begin single = 0; double = 0; neg = 0; zero = 1; end
            3'b001: begin single = 1; double = 0; neg = 0; zero = 0; end // +1A
            3'b010: begin single = 1; double = 0; neg = 0; zero = 0; end // +1A
            3'b011: begin single = 0; double = 1; neg = 0; zero = 0; end // +2A
            3'b100: begin single = 0; double = 1; neg = 1; zero = 0; end // -2A
            3'b101: begin single = 1; double = 0; neg = 1; zero = 0; end // -1A
            3'b110: begin single = 1; double = 0; neg = 1; zero = 0; end // -1A
            3'b111: begin single = 0; double = 0; neg = 0; zero = 1; end
            default: begin single = 0; double = 0; neg = 0; zero = 1; end
        endcase
    end
endmodule


// Module 2: Partial Product Generator Slice
module pp_generator (
    input  wire [15:0] a_in,
    input  wire        single,
    input  wire        double,
    input  wire        neg,
    input  wire        zero,
    output wire [16:0] pp_out
);
    reg [16:0] temp;

    always @(*) begin
        if (zero) begin
            temp = 17'd0;
        end else if (single) begin
            temp = {a_in[15], a_in};      // Sign extend 1x A
        end else if (double) begin
            temp = {a_in, 1'b0};          // Left shift by 1 for 2x A
        end else begin
            temp = 17'd0;
        end
    end

    // 1's complement if negative; +1 handled during addition
    assign pp_out = (neg == 1'b1) ? ~temp : temp;
endmodule


// Module 3: Top-Level 16-Bit Multiplier Unit
module booth_multiplier_16bit (
    input  wire        clk,
    input  wire        rst,
    input  wire        mac_en,       // Power Optimization: Input & Clock Enable
    input  wire [15:0] a,            // Multiplicand
    input  wire [15:0] b,            // Multiplier
    output reg  [31:0] product       // Final 32-bit Product
);

    // ------------------------------------------------------------------------
    // Step 1: Input Isolation for Dynamic Power Reduction
    // ------------------------------------------------------------------------
    wire [15:0] a_wire;
    wire [15:0] b_wire;
    assign a_wire = a & {16{mac_en}};
    assign b_wire = b & {16{mac_en}};

    wire [16:0] b_extended;
    assign b_extended = {b_wire, 1'b0}; // b[-1] = 0

    // ------------------------------------------------------------------------
    // Step 2: Instantiate 8 Encoders and 8 Generators Explicitly
    // ------------------------------------------------------------------------
    wire [7:0] single;
    wire [7:0] double;
    wire [7:0] neg;
    wire [7:0] zero;

    wire [16:0] pp0, pp1, pp2, pp3, pp4, pp5, pp6, pp7;

    // Encoders
    booth_encoder enc0 (.triplet(b_extended[2:0]),   .single(single[0]), .double(double[0]), .neg(neg[0]), .zero(zero[0]));
    booth_encoder enc1 (.triplet(b_extended[4:2]),   .single(single[1]), .double(double[1]), .neg(neg[1]), .zero(zero[1]));
    booth_encoder enc2 (.triplet(b_extended[6:4]),   .single(single[2]), .double(double[2]), .neg(neg[2]), .zero(zero[2]));
    booth_encoder enc3 (.triplet(b_extended[8:6]),   .single(single[3]), .double(double[3]), .neg(neg[3]), .zero(zero[3]));
    booth_encoder enc4 (.triplet(b_extended[10:8]),  .single(single[4]), .double(double[4]), .neg(neg[4]), .zero(zero[4]));
    booth_encoder enc5 (.triplet(b_extended[12:10]), .single(single[5]), .double(double[5]), .neg(neg[5]), .zero(zero[5]));
    booth_encoder enc6 (.triplet(b_extended[14:12]), .single(single[6]), .double(double[6]), .neg(neg[6]), .zero(zero[6]));
    booth_encoder enc7 (.triplet(b_extended[16:14]), .single(single[7]), .double(double[7]), .neg(neg[7]), .zero(zero[7]));

    // Generators
    pp_generator gen0 (.a_in(a_wire), .single(single[0]), .double(double[0]), .neg(neg[0]), .zero(zero[0]), .pp_out(pp0));
    pp_generator gen1 (.a_in(a_wire), .single(single[1]), .double(double[1]), .neg(neg[1]), .zero(zero[1]), .pp_out(pp1));
    pp_generator gen2 (.a_in(a_wire), .single(single[2]), .double(double[2]), .neg(neg[2]), .zero(zero[2]), .pp_out(pp2));
    pp_generator gen3 (.a_in(a_wire), .single(single[3]), .double(double[3]), .neg(neg[3]), .zero(zero[3]), .pp_out(pp3));
    pp_generator gen4 (.a_in(a_wire), .single(single[4]), .double(double[4]), .neg(neg[4]), .zero(zero[4]), .pp_out(pp4));
    pp_generator gen5 (.a_in(a_wire), .single(single[5]), .double(double[5]), .neg(neg[5]), .zero(zero[5]), .pp_out(pp5));
    pp_generator gen6 (.a_in(a_wire), .single(single[6]), .double(double[6]), .neg(neg[6]), .zero(zero[6]), .pp_out(pp6));
    pp_generator gen7 (.a_in(a_wire), .single(single[7]), .double(double[7]), .neg(neg[7]), .zero(zero[7]), .pp_out(pp7));

 // ------------------------------------------------------------------------
    // Step 2b: Sign extension and 2's Complement Correction embedded per row
    // ------------------------------------------------------------------------
    wire [31:0] row0 = {{15{pp0[16]}}, pp0} + neg[0];
    wire [31:0] row1 = ({{13{pp1[16]}}, pp1} + neg[1]) << 2;
    wire [31:0] row2 = ({{11{pp2[16]}}, pp2} + neg[2]) << 4;
    wire [31:0] row3 = ({{9{pp3[16]}},  pp3} + neg[3]) << 6;
    wire [31:0] row4 = ({{7{pp4[16]}},  pp4} + neg[4]) << 8;
    wire [31:0] row5 = ({{5{pp5[16]}},  pp5} + neg[5]) << 10;
    wire [31:0] row6 = ({{3{pp6[16]}},  pp6} + neg[6]) << 12;
    wire [31:0] row7 = ({{1{pp7[16]}},  pp7} + neg[7]) << 14;

    // ------------------------------------------------------------------------
    // Step 3: Pipeline Stage 1 Registers (Hold partial products)
    // ------------------------------------------------------------------------
    reg [31:0] r0_reg, r1_reg, r2_reg, r3_reg;
    reg [31:0] r4_reg, r5_reg, r6_reg, r7_reg;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            r0_reg <= 32'd0; r1_reg <= 32'd0; r2_reg <= 32'd0; r3_reg <= 32'd0;
            r4_reg <= 32'd0; r5_reg <= 32'd0; r6_reg <= 32'd0; r7_reg <= 32'd0;
        end else if (mac_en) begin
            r0_reg <= row0; r1_reg <= row1; r2_reg <= row2; r3_reg <= row3;
            r4_reg <= row4; r5_reg <= row5; r6_reg <= row6; r7_reg <= row7;
        end
    end

    // ------------------------------------------------------------------------
    // Step 4: Pipeline Stage 2 - 4-Level 3:2 Carry-Save Compressor Tree
    // ------------------------------------------------------------------------
    // Level 1: Reduce 8 rows -> 6 vectors
    wire [31:0] s1a, c1a;
    wire [31:0] s1b, c1b;
    csa_32bit csa_lvl1_0 (.in0(r0_reg), .in1(r1_reg), .in2(r2_reg), .sum(s1a), .carry(c1a));
    csa_32bit csa_lvl1_1 (.in0(r3_reg), .in1(r4_reg), .in2(r5_reg), .sum(s1b), .carry(c1b));

    // Level 2: Reduce 6 vectors -> 4 vectors
    wire [31:0] s2a, c2a;
    wire [31:0] s2b, c2b;
    csa_32bit csa_lvl2_0 (.in0(s1a),    .in1(c1a),    .in2(s1b),    .sum(s2a), .carry(c2a));
    csa_32bit csa_lvl2_1 (.in0(c1b),    .in1(r6_reg), .in2(r7_reg), .sum(s2b), .carry(c2b));

    // Level 3: Reduce 4 vectors -> 3 vectors
    wire [31:0] s3, c3;
    csa_32bit csa_lvl3_0 (.in0(s2a),    .in1(c2a),    .in2(s2b),    .sum(s3),  .carry(c3));

    // Level 4: Reduce 3 vectors -> 2 vectors (Sum & Carry)
    wire [31:0] sum_final, carry_final;
    csa_32bit csa_lvl4_0 (.in0(s3),     .in1(c3),     .in2(c2b),    .sum(sum_final), .carry(carry_final));

    // Pipeline Stage 2 Registers (Hold Sum & Carry Vectors)
    reg [31:0] sum_reg;
    reg [31:0] carry_reg;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            sum_reg   <= 32'd0;
            carry_reg <= 32'd0;
        end else if (mac_en) begin
            sum_reg   <= sum_final;
            carry_reg <= carry_final;
        end
    end

    // ------------------------------------------------------------------------
    // Step 5: Final Vector-Merge Adder (CPA) -> 32-Bit Output Register
    // ------------------------------------------------------------------------
    wire [31:0] final_product_wire = sum_reg + carry_reg;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            product <= 32'd0;
        end else if (mac_en) begin
            product <= final_product_wire;
        end
    end

endmodule