// ============================================================================
// Module: seg7_driver  (Step 6a: 8-digit seven-segment scanner)
// Description: Shows a 32-bit value as 8 hex digits on the Nexys A7 display.
//   The 8 digits share the same 7 segment wires, so they are lit ONE AT A TIME,
//   quickly enough (about 1 kHz per digit) that the eye sees all 8 at once.
//   Nexys A7: segments and anodes are ACTIVE-LOW (0 = lit / selected).
//   seg = {CG, CF, CE, CD, CC, CB, CA}     an[0] = rightmost digit
// ============================================================================
module seg7_driver #(
    parameter TICK_CYCLES = 100_000      // clocks per digit: 100 MHz / 100,000 = 1 kHz
)(
    input  wire        clk,
    input  wire        rst,
    input  wire [31:0] value,            // 8 hex digits, digit 7 = value[31:28]
    output reg  [6:0]  seg,              // active-low
    output wire        dp,               // decimal point, active-low (kept off)
    output reg  [7:0]  an                // active-low digit select
);

    reg [$clog2(TICK_CYCLES)-1:0] tick_cnt;
    reg [2:0]                     sel;   // digit being shown (0 = rightmost)

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            tick_cnt <= 0;
            sel      <= 3'd0;
        end else if (tick_cnt == TICK_CYCLES - 1) begin
            tick_cnt <= 0;
            sel      <= sel + 1'b1;
        end else begin
            tick_cnt <= tick_cnt + 1'b1;
        end
    end

    wire [3:0] nib = value[4*sel +: 4];

    // Hex digit -> segments {g,f,e,d,c,b,a}, active-low
    reg [6:0] decode;
    always @(*) begin
        case (nib)
            4'h0: decode = 7'b1000000;
            4'h1: decode = 7'b1111001;
            4'h2: decode = 7'b0100100;
            4'h3: decode = 7'b0110000;
            4'h4: decode = 7'b0011001;
            4'h5: decode = 7'b0010010;
            4'h6: decode = 7'b0000010;
            4'h7: decode = 7'b1111000;
            4'h8: decode = 7'b0000000;
            4'h9: decode = 7'b0010000;
            4'hA: decode = 7'b0001000;
            4'hB: decode = 7'b0000011;
            4'hC: decode = 7'b1000110;
            4'hD: decode = 7'b0100001;
            4'hE: decode = 7'b0000110;
            4'hF: decode = 7'b0001110;
            default: decode = 7'b1111111;
        endcase
    end

    // Digit select and segments are registered together, so they always change
    // at the same instant (prevents faint "ghost" images on neighbouring digits)
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            an  <= 8'hFF;
            seg <= 7'h7F;
        end else begin
            an  <= ~(8'b0000_0001 << sel);
            seg <= decode;
        end
    end

    assign dp = 1'b1;                    // decimal point off

endmodule
